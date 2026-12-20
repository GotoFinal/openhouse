// Room map shared by every tracked device in a session.
//
// The stock driver lets each device bootstrap and track base stations on its own,
// and throws that work away whenever the device resets. Here the base station
// poses live in one map that all devices read and refine:
//   * a device that (re)acquires on any located base gets a world pose at once;
//   * located bases are handed to a device's filter as known alternate bases;
//   * converged alternate-base estimates from every device refine the map;
//   * the map survives device resets and is persisted between sessions.
//
// World frame: Y up (gravity), origin at the origin base. Several rooms can be
// stored; the active one is chosen by the bases that are visible.
#pragma once

#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "lh/optical.hpp"

namespace lh::runtime {

struct RoomBase {
  uint32_t serial = 0;
  Eigen::Isometry3d worldFromBase = Eigen::Isometry3d::Identity();
  double positionVariance = 0;  // m^2, trace
  double rotationVariance = 0;  // rad^2, trace
  int observations = 0;           // keyframes of evidence behind the pose (room solver)
  int storedObservations = 0;     // as loaded: earlier sessions' evidence, kept through Suspect
  bool origin = false;
  std::optional<int> resetCount;  // OOTX sys_unlock_count when located
  int inconsistent = 0;           // consecutive observations disagreeing with the map (Observe)
  int farSolves = 0;              // consecutive room solves far off the map (ApplySolved)
  int tiltedSolves = 0;           // consecutive room solves not taken for tilting it off its accelerometer (ApplySolved)
  bool solved = false;            // pose owned by the room solver (no filter blending)
  bool relearn = false;           // bumped this session: the next confident solve is taken whole
  bool placedThisSession = false; // by the light: the room has it there, whatever its accelerometer says
  uint32_t epoch = 0;             // bumps each time the base is re-placed (moved, knocked): devices resync
  int levelSamples = 0;           // origin: moving devices' tilt estimates averaged into the room's level (RefineOriginTilt)
  bool guest = false;             // another room's station that lights this room too: placed here, claimed there
  bool provisional = false;       // a guest by views that don't place it for good: for the devices to track by, until others do
};

struct Room {
  std::string id;
  std::string source;             // "lh" or "steamvr"
  std::map<uint32_t, RoomBase> bases;
  double updated = 0;             // unix seconds, for choosing between rooms
  // Device model scales (lighthouse_scale.json, as the stock driver applies them) the room was
  // learned with: 0 = before openhouse applied them. kModelScale bumps when they change.
  static constexpr int kModelScale = 1;
  int modelScale = kModelScale;  // new rooms and SteamVR's (the stock driver applies them)
};

// Tilt in the stock representation: base-frame "up" = exp([pitch, 0, roll]) * +Y.
std::array<double, 2> TiltFromUp(const Eigen::Vector3d& upInBase);
Eigen::Vector3d UpFromTilt(double pitch, double roll);
// World-from-global levelling rotation for a universe tilt (0x353ab0).
Eigen::Matrix3d Leveling(double pitch, double roll, int method);

class RoomMap {
 public:
  // Tests: a clock they move (nullptr: the system clock). A function, not a public variable:
  // the Windows tests link lh.dll, and a variable defined in this header is a second copy in
  // the test executable, one Now() never reads.
  static void SetClockForTest(double (*clock)());
  static constexpr int kMinLocateKeyframes = 12;  // keyframes before the solver first places a base
  // Persistence (own format). Missing file = empty map, not an error.
  bool Load(const std::string& path, std::string* error = nullptr);
  bool Save(const std::string& path, std::string* error = nullptr) const;
  // Adds rooms from a SteamVR lighthousedb.json (rooted base poses only) and the
  // base calibrations it contains. Existing rooms with the same id are kept.
  bool ImportSteamDatabase(const std::string& json, std::string* error = nullptr);

  // A base became visible (OOTX). May switch/create the active room.
  void OnBaseSeen(const BaseConfig& config, const BaseDynamicState& dynamic);
  // A base's sweep reached a device (DeviceTracker). May switch the active room: walking from one room
  // into another, the second is chosen once the first's light is gone, not once its OOTX is. While any
  // device in use (DeviceTracker::InUse) has light, the room goes by those devices only.
  void OnBaseLight(uint32_t serial, const std::string& device = {}, bool inUse = false);
  // Base calibrations remembered from earlier sessions / SteamVR.
  const std::map<uint32_t, std::pair<BaseConfig, BaseDynamicState>>& KnownConfigs() const { return configs_; }
  // OOTX frames (data bits) per base, for fast identification.
  void SetOotxFrame(uint32_t serial, const std::vector<uint8_t>& frame);
  const std::map<uint32_t, std::vector<uint8_t>>& OotxFrames() const { return frames_; }

  // Keep stored poses while excluding stations whose optical channel is ambiguous.
  void SetConflictedBases(std::set<uint32_t> bases);
  bool Conflicted(uint32_t serial) const { return conflictedBases_.contains(serial); }
  const RoomBase* Base(uint32_t serial) const;
  // The device has had this base's light in the last kLitNowFor: its pose against the base isn't one carried on.
  bool LitNow(const std::string& device, uint32_t serial) const;
  static constexpr double kLitNowFor = 0.5;
  // Another room than the active one, and not of the SamePlace, claims it: it stays that room's.
  bool ClaimedElsewhere(uint32_t serial) const;
  // The active room's place for serial is a provisional one: dropped.
  bool DropProvisional(uint32_t serial);
  // The active room claims one of the two and another room the other.
  bool OfTwoRooms(uint32_t one, uint32_t other) const;
  // Placed but not trusted (relearning, or 1 cm+ uncertain) for kStuckFor running (host time, SetClock):
  // only a room solve places it again. Mixing light, keyframes are taken for it then (DeviceTracker).
  bool Stuck(uint32_t serial);
  void SetClock(double now) { clock_ = now; clockSet_ = true; }
  std::vector<RoomBase> Bases() const;
  bool Empty() const;
  // Locked: placed well (100+ keyframes, this session or saved), and not bumped. Only a
  // bump unlocks it: its accelerometer, or room solves that keep placing it elsewhere
  // (Session::LightMovedLockedBase). A single device's filter never moves it.
  static bool Locked(const RoomBase& base);
  const Room* Active() const { return active_ < 0 ? nullptr : &rooms_[size_t(active_)]; }
  // Each base station's Bluetooth device (openhouse-basestations linked it): its name ("HTC BS 92DC40",
  // "LHB-1D2C3B4A") and the adapter's id for it. Kept across rooms: a station's identity, not its place.
  struct Bluetooth { std::string name, id; };
  const std::map<uint32_t, Bluetooth>& BluetoothLinks() const { return bluetooth_; }
  // false: unchanged. Saved with the map (dirty), without counting as a change of the room.
  bool SetBluetooth(uint32_t serial, const std::string& name, const std::string& id) {
    auto& b = bluetooth_[serial];
    if (b.name == name && b.id == id) return false;
    b = {name, id};
    dirty_ = true;
    return true;
  }
  // The latest room's stations (the active one, else the one updated last): what's turned on at start,
  // before any of them is lit. Each with whether it's a 2.0 station (false: 1.0 or not known).
  std::vector<std::pair<uint32_t, bool>> LatestRoomBases() const {
    const Room* room = active_ >= 0 ? &rooms_[size_t(active_)] : nullptr;
    for (const auto& r : rooms_) if (!room || r.updated > room->updated) room = active_ >= 0 ? room : &r;
    std::vector<std::pair<uint32_t, bool>> out;
    if (!room) return out;
    for (const auto& [serial, b] : room->bases) {
      const auto c = configs_.find(serial);
      out.push_back({serial, c != configs_.end() && c->second.first.model >= 2});
    }
    return out;
  }
  // Every room's stations (SteamVR's imported ones too): a 1.0 station's full ID, which turning it on over Bluetooth
  // needs, for one the latest room doesn't have (a room relearned without it, while it was off).
  std::vector<uint32_t> AllRoomBases() const {
    std::set<uint32_t> out;
    for (const auto& r : rooms_)
      for (const auto& [serial, b] : r.bases) out.insert(serial);
    return {out.begin(), out.end()};
  }
  uint64_t Revision() const { return revision_; }
  bool Dirty() const { return dirty_; }
  void ClearDirty() { dirty_ = false; }

  // Starts an empty active room at `serial`, levelled by the base tilt.
  bool EstablishOrigin(uint32_t serial, const std::array<double, 2>& tilt, double tiltVariance);
  // A device measured altFromPrimary (alt base pose relative to primary).
  void Observe(const std::string& device, uint32_t primary, uint32_t alt, const Eigen::Isometry3d& altFromPrimary,
               double positionVariance, double rotationVariance, double time);
  // Room solver result for a base (never the origin). The solver sees a sliding window
  // of keyframes, so its answers wander by about their own spread; the room keeps a
  // running estimate instead: a solve adds the information of its `fresh` keyframes
  // (new since the last solve; < 0: all of them) and moves the base by that share. A solve far
  // outside both uncertainties three times running is a moved base: taken whole.
  void ApplySolved(uint32_t serial, const Eigen::Isometry3d& worldFromBase, double positionVariance,
                   double rotationVariance, int keyframes, double rms, int fresh = -1, int devices = 2,
                   double span = 1e9, int linkedDevices = 0, int linkedSeconds = 0);
  // A better tilt for the origin base (e.g. after a device calibrated on it):
  // re-levels the whole room once the variance is clearly lower.
  // Moves bases toward their latest room-solver poses, rate-limited (session time).
  void Advance(double time);
  bool RefineOriginTilt(uint32_t serial, const std::array<double, 2>& tilt, double tiltVariance, double time = 0,
                        bool moving = true, const std::string& device = {});
  uint32_t Origin() const;
  // A base was knocked (its accelerometer turned, or the solves say so): its pose is
  // relearned from fresh keyframes. The origin is relearned against another placed
  // base (OriginGauge), so the room, and what devices report in it, stay put.
  // keyframesHold: it moved before this session's first keyframe.
  void Bump(uint32_t serial, const std::string& why, bool keyframesHold = false);
  // A placed base that is still being learned and that the light disagrees with: kept placed
  // with its keyframes, freed for the solver to refine (unlocked), not relearned from scratch.
  void Refine(uint32_t serial, const std::string& why);
  bool OriginRelearning() const { return originRelearn_; }
  uint64_t Bumps() const { return bumps_; }  // Movement and channel conflicts invalidate in-flight solves.
  uint32_t OriginGauge() const;  // the base held fixed meanwhile; 0 if none
  void ApplyOriginSolved(const Eigen::Isometry3d& worldFromOrigin, double positionVariance, int keyframes);
  uint64_t OriginEpoch() const { return originEpoch_; }  // bumps when the origin was re-placed
  // The room's level has stopped changing (no new level for a minute) and is applied: nothing gliding in.
  bool LevelSettled() const;
  // An origin's level from a base accelerometer or from SteamVR's database: devices will refine it.
  std::map<uint32_t, double> untrustedSince_;  // Stuck
  double clock_ = 0;
  bool clockSet_ = false;
  // Host time once the session gives it (a replay's capture time), else Now(): what the room choice goes by.
  double HostNow() const { return clockSet_ ? clock_ : Now(); }
  // EstablishOrigin: on 1.0, the B/master is a steadier origin than the C/slave timed off it, so a
  // slave's origin is deferred briefly to let the master take it. Keyed to the room id so it restarts
  // for each new room; after this long with no master origin, the slave is accepted anyway.
  std::string masterWaitRoom_;
  double masterWaitStart_ = 0;
  static constexpr double kMasterOriginWait = 0.5;  // s: the master bootstraps within a few ms when both are seen
  static constexpr double kImportedLevelVariance = 1.5e-4;
  static constexpr int kSettledSamples = 30;   // device tilt estimates (one per 2 s) before the level counts as settled
  // The other bases of a room imported from SteamVR: a starting guess (3 cm, 1 deg), refined by the light.
  static constexpr double kImportedPositionVariance = 3 * 0.03 * 0.03;
  static constexpr double kImportedRotationVariance = 3 * 0.0175 * 0.0175;
  // A solve for a base far outside what the room and the solve allow (a moved base).
  bool FarOff(uint32_t serial, const Eigen::Isometry3d& worldFromBase, double positionVariance,
              double rotationVariance) const;
  // Bases whose pose was thrown away (moved); keyframes using them are stale.
  std::vector<uint32_t> TakeRelearned() { std::vector<uint32_t> out; out.swap(relearned_); return out; }
  // Drops all base poses of the active room.
  void ResetActive();
  // Drops every room and all session learning (as a fresh start without a file); base
  // calibrations and OOTX frames are kept. The next OnBaseSeen starts a new room.
  void ForgetAll();
  // Drops the room in use and every room with two of its bases (the same place learned before), and all
  // session learning; the other rooms stay. False when no room is in use.
  bool ForgetRoomInUse();

  std::vector<std::string> TakeLogs();
  // Diagnostics: a frozen room is never learned from or refined.
  void SetFrozen(bool frozen) { frozen_ = frozen; }

 private:
  Room* ActiveRoom() { return active_ < 0 ? nullptr : &rooms_[size_t(active_)]; }
  void ForgetSession();
  void Log(std::string text) { logs_.push_back(std::move(text)); }
  // The origin seen: the others are suspect if it was power cycled since the room was stored.
  void CheckOriginReset(Room& room, RoomBase& origin, const BaseDynamicState& dynamic);
  // Its accelerometer more than kStaleRad off its pose in the room; in degrees, < 0 if not.
  double TurnedDegrees(const Room& room, uint32_t serial) const;
  // How far a pose leaves the station's accelerometer off the world's up, in radians; none without a reading.
  std::optional<double> TiltOffAccelerometer(uint32_t serial, const Eigen::Isometry3d& worldFromBase) const;
  bool Settling(const Room& room, const RoomBase& base) const;
  // Its origin turned: the room is kept, unused. Unless it turned since the room map was saved and the room
  // has a base to relearn it against (Gauge).
  bool Stale(const Room& room) const;
  // Its accelerometer turned while nothing ran, and this room's pose for it is still the one from before:
  // the base stays the room's, to be relearned when the room is in use.
  bool TurnedSinceSaved(const RoomBase& base) const;
  void RelearnTurned();
  // The best placed base of the room that an origin can be relearned against; 0 if none.
  uint32_t Gauge(const Room& room) const;
  void CreateRoom(const std::string& why);
  // Another room or a new one: the level and glides under way were the previous room's.
  void ResetLevel();
  static void Suspect(RoomBase& base);
  void Loosen(RoomBase& base);
  void CheckAccel(uint32_t serial, const BaseDynamicState& dynamic, const Eigen::Vector3d* saved = nullptr);
  void Changed() { ++revision_; dirty_ = true; if (auto* r = ActiveRoom()) r->updated = Now(); }
  static double Now();

  std::vector<Room> rooms_;
  int active_ = -1;
  std::map<uint32_t, std::pair<BaseConfig, BaseDynamicState>> configs_;
  std::map<uint32_t, std::vector<uint8_t>> frames_;
  std::map<uint32_t, int> seenResetCount_;  // this session
  std::map<uint32_t, double> lastSeen_;     // when each base's calibration last came (HostNow())
  std::map<uint32_t, double> lastLight_;    // when each base's sweep last reached a device (HostNow())
  std::map<uint32_t, double> lightChoiceAt_;  // when each base's light last chose the room (HostNow())
  struct DeviceLight {
    bool inUse = false;
    std::map<uint32_t, double> lastLight;  // HostNow()
  };
  std::map<std::string, DeviceLight> deviceLight_;
  // Has it where it is now: placed this session, Settling, or the room isn't Stale and the base isn't turned in it.
  // A frozen map places every base it has.
  bool Places(const Room& room, uint32_t serial) const;
  // Places it, and not as a guest.
  bool Owns(const Room& room, uint32_t serial) const;
  // Owns it, or has it as a guest no other room owns any more. Devices track with a guest and the solver refines
  // it; the room is chosen, kept apart and joined by the stations it claims.
  bool Claims(const Room& room, uint32_t serial) const;
  // Claims every station the active room claims: the same place, stored another time (imported from SteamVR, or
  // learned before). Switched to only by devices in use that have lost the active room's light, and its claims
  // keep nothing out of the active room. Also a Superseded room, whichever room is active.
  bool SamePlace(const Room& other) const;
  // The same of any room in place of the active one.
  bool SamePlace(const Room& room, const Room& other) const;
  // Imported from SteamVR, and a room learned here claims one of its stations: never switched to, the rooms
  // learned here are used instead, for its other stations too. A universe of two rooms has one level, and
  // levelled in one of them it tilts the other.
  bool Superseded(const Room& imported) const;
  int VisibleIn(const Room& room, double now) const;
  // A device in use has light from some base: the room goes by such devices' votes, not by VisibleIn.
  bool Voting(double now) const;
  // Devices in use with light from more bases only room places than bases only against (if given) places. A
  // station both rooms place counts for neither; one only the other room has yet (seeing into both) is outnumbered.
  int Votes(const Room& room, const Room* against, double now) const;
  // Voted for, or (no device voting) visible.
  bool Present(const Room& room, double now) const;
  // Switches to a room claiming serial: with devices voting, one more of them vote for than for the active
  // room; else the most visible one, once the active room isn't visible. To a SamePlace room only when away.
  bool SwitchRoomFor(uint32_t serial, double now, bool away = false);
  // SwitchRoomFor; else, once the active room shows nothing, devices in use switch to a SamePlace room claiming
  // serial, or a new room is started for a station no room claims: at once when it can't be one of the active
  // room's place, otherwise when the devices are Away from that room.
  void ChooseRoomFor(uint32_t serial, double now);
  // serial has lit a device in use since its awaySince_ (HostNow()), and room's stations none of them, for kAwayFor.
  bool Away(const Room& room, uint32_t serial, double now);
  // A view of station `here` of the active room and `there` of another (worldFromBase: there, seen from the active
  // room) gives the turn and shift between the two, each keeping the level its own devices gave it. Once kJoinViews
  // views running of the two stations, of more than one device, put the room within kJoinWithin (or kJoinViewsOfOne
  // of one device, within half of that): a room claiming one station is moved into the other, the newer of the two
  // into the older (the older into the newer when more estimates gave the newer one its level). Of rooms of several
  // stations each takes the other's station of the view as a guest, if it MayBeGuest: turned a little by a view
  // through a doorway, a room has its far stations moved a lot. They are one place, and joined as the views have
  // them (SeenAsOnePlace), when the stations seen so are not one of each only.
  bool JoinRoomOf(const std::string& device, uint32_t here, uint32_t there, const Eigen::Isometry3d& worldFromBase, double positionVariance,
                  double rotationVariance);
  static constexpr size_t kJoinViews = 3;
  // A filter can be sure of a station it has creeping 5 cm a second: three such views running were 1.2 m off. With
  // no second device to say the same, a headset used alone needs its views to have stopped moving. A guest by
  // one device's views is provisional, however many, and so is one placed while either room's level is still
  // being learned: devices that station alone lights track by it, the room solver places the station itself, it
  // isn't stored, and light that contradicts it drops it.
  static constexpr size_t kJoinViewsOfOne = 20;
  static constexpr double kProvisionalAgainAfter = 60;
  std::map<uint32_t, double> provisionalDroppedAt_;
  static constexpr double kJoinWithin = 0.1;
  struct JoinView {
    Eigen::Isometry3d level;   // older room from newer, turned about the vertical and shifted
    Eigen::Isometry3d asSeen;  // tilted too, as the view has it
    std::string device;
  };
  using JoinViews = std::map<std::pair<uint32_t, uint32_t>, std::deque<JoinView>>;  // (older room's, newer room's station)
  std::map<std::pair<std::string, std::string>, JoinViews> joinViews_;              // (older, newer room)
  // The one of the last `count` views that has each of moved's stations within `within` of where the others do.
  const JoinView* Agreed(const std::deque<JoinView>& views, size_t count, double within, Eigen::Isometry3d JoinView::*kind, const Room& moved) const;
  // Two stations of each room, of those only one of the two owns, each seen with both of the other's, and the four
  // views within kJoinWithin: older from newer then. A doorway shows one station of the next room with this
  // room's, or one of this room's with the next room's; rooms that light one space show every pair.
  std::optional<Eigen::Isometry3d> SeenAsOnePlace(const Room& older, const Room& newer, const JoinViews& views) const;
  // Another room claims serial, and claims a station more that room doesn't place: with every station it claims
  // placed in room too, that room would never be chosen again.
  bool MayBeGuest(const Room& room, uint32_t serial) const;
  void AddGuest(Room& room, uint32_t serial, const Eigen::Isometry3d& worldFromBase, double positionVariance, double rotationVariance,
                int keyframes, const std::string& from);
  // A place the room solver finds through a doorway for a station far inside the next room tilts it; for one that
  // lights this room it doesn't.
  bool LevelWithItsAccelerometer(uint32_t serial, const Eigen::Isometry3d& worldFromBase) const;
  static constexpr int kGuestKeyframes = 20;
  static constexpr int kGuestSeconds = 4;
  std::map<uint32_t, double> awaySince_;
  std::set<uint32_t> conflictedBases_;
  std::map<std::string, double> lastObservation_;
  std::map<uint32_t, Bluetooth> bluetooth_;
  uint64_t revision_ = 0;
  bool dirty_ = false;
  std::vector<std::string> logs_;
  std::vector<uint32_t> relearned_;
  bool frozen_ = false;
  std::optional<Eigen::Matrix3d> levelTarget_;  // where RefineOriginTilt is turning the room
  double levelTargetAt_ = std::numeric_limits<double>::quiet_NaN();  // when it was last set
  double levelSampleAt_ = std::numeric_limits<double>::quiet_NaN();  // when an estimate was last averaged in
  double inUseLevelAt_ = std::numeric_limits<double>::quiet_NaN();   // when a moving device last offered one
  static constexpr double kInUseLevelFor = 120;
  std::optional<Eigen::Vector3d> levelUp_;  // the averaged up, in the origin's base frame
  struct LevelOffer {
    Eigen::Vector3d up;
    double at;
  };
  std::map<std::string, LevelOffer> levelOffers_;  // each device's latest usable estimate of the origin's up
  double levelTime_ = std::numeric_limits<double>::quiet_NaN(), advanceTime_ = std::numeric_limits<double>::quiet_NaN();
  std::map<uint32_t, Eigen::Isometry3d> solvedTarget_;
  bool levelled_ = false;  // the session's first level is applied at once
  struct AccelTrack {
    Eigen::Vector3d ref = Eigen::Vector3d::Zero();
    bool has = false;
    bool fromSaved = false;  // ref is still an earlier session's gravity (looser threshold)
    int strikes = 0;
  };
  std::map<uint32_t, AccelTrack> accel_;  // this session
  // The gravity a base had when its pose was learned, kept in the saved room until this session re-places
  // the base or reads it close to that level. Saving a moved base's new reading with its old pose would
  // hide the move from every later session.
  std::map<uint32_t, std::array<float, 3>> keptGravity_;
  std::map<uint32_t, Eigen::Vector3d> savedUp_;  // each base's gravity in the loaded room map
  std::map<uint32_t, double> turnedSinceSaved_;  // degrees its first live gravity was off that
  bool originRelearn_ = false;
  uint64_t bumps_ = 0;
  uint64_t originEpoch_ = 0;
};

}  // namespace lh::runtime

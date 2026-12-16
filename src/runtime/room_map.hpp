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
  bool solved = false;            // pose owned by the room solver (no filter blending)
  bool relearn = false;           // bumped this session: the next confident solve is taken whole
  bool placedThisSession = false; // by the light: the room has it there, whatever its accelerometer says
  uint32_t epoch = 0;             // bumps each time the base is re-placed (moved, knocked): devices resync
  int levelSamples = 0;           // origin: device tilt estimates averaged into the room's level (RefineOriginTilt)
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
                        bool inUse = true);
  // A calibrated, calm device's tilt for its primary base, at the device's time `time`. Only measured: every
  // kTiltReportEvery the log tells how far each placed base's tilt in the active room is from the devices'.
  void OnBaseTilt(uint32_t serial, const std::string& device, const std::array<double, 2>& tilt, double time);
  struct TiltCheck {
    uint32_t serial = 0;
    double offDegrees = 0;   // the devices' up against the room's, at this base
    double bentDegrees = 0;  // the same, less the room's average over its checked bases
    double devicesApartDegrees = 0;  // the most two devices' averages differ by
    int samples = 0, devices = 0;
  };
  // The active room's placed bases with kMinTiltSamples or more.
  std::vector<TiltCheck> TiltChecks() const;
  // Two placed bases of the active room that one device has kMinTiltSamples for each: the tilt between them by the
  // devices against the room's, a device's own accelerometer error cancelling out.
  struct TiltBend {
    uint32_t a = 0, b = 0;
    double degrees = 0;
    int devices = 0;
  };
  std::vector<TiltBend> TiltBends() const;
  uint32_t Origin() const;
  // A base was knocked (its accelerometer turned, or the solves say so): its pose is
  // relearned from fresh keyframes. The origin is relearned against another placed
  // base (OriginGauge), so the room, and what devices report in it, stay put.
  void Bump(uint32_t serial, const std::string& why);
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

  std::vector<std::string> TakeLogs();
  // Diagnostics: a frozen room is never learned from or refined.
  void SetFrozen(bool frozen) { frozen_ = frozen; }

 private:
  Room* ActiveRoom() { return active_ < 0 ? nullptr : &rooms_[size_t(active_)]; }
  void Log(std::string text) { logs_.push_back(std::move(text)); }
  // The origin seen: the others are suspect if it was power cycled since the room was stored.
  void CheckOriginReset(Room& room, RoomBase& origin, const BaseDynamicState& dynamic);
  // Its accelerometer more than kStaleRad off its pose in the room; in degrees, < 0 if not.
  double TurnedDegrees(const Room& room, uint32_t serial) const;
  bool Settling(const Room& room, const RoomBase& base) const;
  // Its origin turned: the room is kept, unused.
  bool Stale(const Room& room) const;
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
  double lightChoiceAt_ = -1;
  struct DeviceLight {
    bool inUse = false;
    std::map<uint32_t, double> lastLight;  // HostNow()
  };
  std::map<std::string, DeviceLight> deviceLight_;
  struct TiltSamples {
    std::map<std::string, std::pair<Eigen::Vector3d, int>> byDevice;  // sum of up in the base's frame, count
    std::map<std::string, double> sampledAt;  // device time
  };
  std::map<std::pair<std::string, uint32_t>, TiltSamples> tiltSamples_;  // (room id, base)
  double tiltReportAt_ = std::numeric_limits<double>::quiet_NaN();
  static constexpr double kTiltReportEvery = 30;
  static constexpr int kMinTiltSamples = 10;
  // Has it where it is now: placed this session, Settling, or the room isn't Stale and the base isn't turned in it.
  // A frozen map claims every base it has.
  bool Claims(const Room& room, uint32_t serial) const;
  // Another room than the active one claims it: it stays that room's.
  bool ClaimedElsewhere(uint32_t serial) const;
  int VisibleIn(const Room& room, double now) const;
  // A device in use has light from some base: the room goes by such devices' votes, not by VisibleIn.
  bool Voting(double now) const;
  // Devices in use with light from more bases only room claims than bases only against (if given) claims. A
  // station both rooms have counts for neither; one only the other room has yet (seeing into both) is outnumbered.
  int Votes(const Room& room, const Room* against, double now) const;
  // Voted for, or (no device voting) visible.
  bool Present(const Room& room, double now) const;
  // Switches to a room claiming serial: with devices voting, one more of them vote for than for the active
  // room; else the most visible one, once the active room isn't visible.
  bool SwitchRoomFor(uint32_t serial, double now);
  // SwitchRoomFor, else a new room when serial is a station no room claims and the active room shows nothing.
  void ChooseRoomFor(uint32_t serial, double now);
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
  double inUseLevelAt_ = std::numeric_limits<double>::quiet_NaN();   // when a device in use last offered one
  static constexpr double kInUseLevelFor = 120;
  std::optional<Eigen::Vector3d> levelUp_;  // the averaged up, in the origin's base frame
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
  bool originRelearn_ = false;
  uint64_t bumps_ = 0;
  uint64_t originEpoch_ = 0;
};

}  // namespace lh::runtime

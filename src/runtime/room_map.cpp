#include "room_map.hpp"
#include "lh/angles.hpp"
#include "platform/platform.hpp"

#include <cstdlib>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <ranges>

namespace lh::runtime {
namespace {
using nlohmann::json;

std::string Hex(uint32_t serial) {
  char text[16];
  std::snprintf(text, sizeof text, "%08X", serial);
  return text;
}

json PoseJson(const Eigen::Isometry3d& t) {
  const Eigen::Quaterniond q(t.rotation());
  return {{"position", {t.translation().x(), t.translation().y(), t.translation().z()}},
          {"orientation", {q.w(), q.x(), q.y(), q.z()}}};
}

Eigen::Isometry3d PoseFromJson(const json& j) {
  const auto p = j.at("position").get<std::array<double, 3>>();
  const auto o = j.at("orientation").get<std::array<double, 4>>();
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = Eigen::Quaterniond(o[0], o[1], o[2], o[3]).normalized().toRotationMatrix();
  t.translation() = Eigen::Vector3d(p[0], p[1], p[2]);
  if (!t.matrix().allFinite()) throw std::runtime_error("non-finite pose");
  return t;
}

json ConfigJson(const BaseConfig& c, const BaseDynamicState& d) {
  json j = {{"serial", c.serial}, {"calibration", c.cal}, {"hardwareVersion", c.hardwareVersion},
            {"ootxVersion", c.ootxVersion}, {"gravity", d.accelDir}, {"resetCount", d.sysUnlockCount}, {"mode", d.mode}};
  // A 2.0 station's channel: its light is named at start, before its identity comes in again.
  if (d.sobChannel >= 0) j["sobChannel"] = d.sobChannel;
  return j;
}

double Angle(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) {
  return Eigen::AngleAxisd(a.transpose() * b).angle();
}
}  // namespace

Eigen::Vector3d UpFromTilt(double pitch, double roll) {
  const Eigen::Vector3d v(pitch, 0, roll);
  const double angle = v.norm();
  if (angle < 1e-12) return Eigen::Vector3d::UnitY();
  return Eigen::AngleAxisd(angle, v / angle) * Eigen::Vector3d::UnitY();
}

std::array<double, 2> TiltFromUp(const Eigen::Vector3d& up) {
  const Eigen::AngleAxisd aa(Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitY(), up.normalized()));
  const Eigen::Vector3d v = aa.axis() * aa.angle();
  return {v.x(), v.z()};
}

Eigen::Matrix3d Leveling(double pitch, double roll, int method) {
  const Eigen::Vector3d u = UpFromTilt(pitch, roll);
  if (method == 1) return Eigen::Quaterniond::FromTwoVectors(u, Eigen::Vector3d::UnitY()).toRotationMatrix();
  if (method != 0) return Eigen::Matrix3d::Identity();
  // Method 0: world Y = up, world Z = global Z projected off the up axis.
  Eigen::Vector3d z = Eigen::Vector3d::UnitZ() - u.z() * u;
  if (z.norm() < 1e-9) z = Eigen::Vector3d::UnitX() - u.x() * u;
  z.normalize();
  const Eigen::Vector3d x = u.cross(z).normalized();
  Eigen::Matrix3d rows;
  rows.row(0) = x; rows.row(1) = u; rows.row(2) = z;
  return rows;
}

namespace {
// A base's calibration comes with its OOTX, every few seconds while it is in view.
constexpr double kVisibleFor = 20.0;
// A base in view sweeps a device 50 times a second; gaps under a second or two are occlusion. Walking into
// another room, its bases weren't used until the first room's OOTX was kVisibleFor old: 18 s untracked.
constexpr double kLightVisibleFor = 2.0, kLightChoiceEvery = 0.25;
// A station of the room's own place, not placed yet, is seen alone for as long as a head stays turned to it.
constexpr double kAwayFor = 3.0;
// A base's accelerometer against its pose in a room. Below this it's not better than the stored level: Valve's
// accelerometers are off by a few degrees (live: 2.6 deg, undone by the devices' own gravity a second later, a
// 17 cm jump of every device). Gross turns only.
constexpr double kStaleRad = 8.0 * kRadiansPerDegree;
constexpr double kGuestTilt = 2.0 * kRadiansPerDegree;
double (*clockForTest)() = nullptr;
}  // namespace

void RoomMap::SetClockForTest(double (*clock)()) { clockForTest = clock; }

double RoomMap::Now() {
  if (clockForTest) return clockForTest();
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

bool RoomMap::Load(const std::string& path, std::string* error) {
  try {
    std::ifstream in(platform::FsPath(path));
    if (!in) { if (error) error->clear(); return true; }
    const json j = json::parse(in);
    std::vector<Room> rooms;
    for (const auto& r : j.at("rooms")) {
      Room room;
      room.id = r.at("id").get<std::string>();
      room.source = r.value("source", "lh");
      room.updated = r.value("updated", 0.0);
      for (const auto& b : r.at("bases")) {
        RoomBase base;
        base.serial = b.at("serial").get<uint32_t>();
        base.worldFromBase = PoseFromJson(b.at("pose"));
        base.positionVariance = b.value("positionVariance", 1e-4);
        base.rotationVariance = b.value("rotationVariance", 1e-4);
        base.observations = b.value("observations", 0);
        base.storedObservations = base.observations;
        base.origin = b.value("origin", false);
        base.guest = b.value("guest", false);
        // (a room saved before levels were averaged: one levelled by the devices counts as settled)
        base.levelSamples = b.value("levelSamples", base.origin && base.rotationVariance < 1e-4 ? kSettledSamples : 0);
        // A base the room solver placed from many keyframes in an earlier session:
        // the next session's first solves (a keyframe or two) refine it gently instead
        // of replacing it at once.
        base.solved = !base.origin && base.observations >= 30;
        if (b.contains("resetCount")) base.resetCount = b.at("resetCount").get<int>();
        room.bases[base.serial] = base;
      }
      // Learned with other device model scales (1.0.2 and before applied none: a Vive headset
      // 0.4 % small): its bases are off by up to a centimetre or so, and locked there. They're
      // kept, with the weight of a short session and 1 cm of uncertainty, unlocked: the room
      // solver places them again from this session's keyframes, gliding, in the same room
      // (same universe, same Room Setup), instead of fighting every device's light.
      room.modelScale = r.value("modelScale", 0);
      if (room.modelScale != Room::kModelScale) {
        // Still learned (BaseStationState: 40 keyframes under 20 mm), so it keeps showing
        // and tracking as one; only no longer locked. 30 keyframes at 17 mm made every such
        // base "learning" again: searching in SteamVR and missing from Room Setup until relearned.
        constexpr int kEvidence = 40;  // BaseStationState::kLearnedObservations
        for (auto& [serial, base] : room.bases) {
          if (base.origin) continue;
          base.observations = std::min(base.observations, kEvidence);
          base.storedObservations = base.observations;
          base.positionVariance = std::max(base.positionVariance, 0.01 * 0.01);
          base.rotationVariance = std::max(base.rotationVariance, 0.003 * 0.003);
        }
        if (room.modelScale == 0 && !room.bases.empty())
          Log("Room " + room.id + " was learned without the devices' model scales; refining its bases again");
        room.modelScale = Room::kModelScale;
      }
      rooms.push_back(std::move(room));
    }
    std::map<uint32_t, std::pair<BaseConfig, BaseDynamicState>> configs;
    std::map<uint32_t, std::vector<uint8_t>> frames;  // kept only if the whole file loads
    if (j.contains("baseStations")) {
      for (const auto& c : j.at("baseStations")) {
        BaseConfig config;
        BaseDynamicState dynamic;
        config.valid = true;
        config.serial = c.at("serial").get<uint32_t>();
        config.cal = c.at("calibration").get<std::vector<double>>();
        config.hardwareVersion = c.value("hardwareVersion", uint8_t(0));
        config.ootxVersion = c.value("ootxVersion", uint8_t(0));
        config.model = ModelForHardware(config.hardwareVersion);
        if (c.contains("gravity")) dynamic.accelDir = c.at("gravity").get<std::array<float, 3>>();
        dynamic.sysUnlockCount = c.value("resetCount", uint8_t(0));
        dynamic.mode = c.value("mode", 0);
        dynamic.sobChannel = c.value("sobChannel", -1);
        if (config.cal.size() == 14) configs[config.serial] = {config, dynamic};
        if (c.contains("ootxFrame")) {
          std::vector<uint8_t> frame;
          for (char ch : c.at("ootxFrame").get<std::string>()) frame.push_back(ch == '1' ? 1 : ch == '0' ? 0 : 0xff);
          frames[config.serial] = frame;
        }
      }
    }
    std::map<uint32_t, Bluetooth> bluetooth;
    if (j.contains("bluetooth") && j.at("bluetooth").is_array())
      for (const auto& b : j.at("bluetooth"))
        if (b.is_object() && b.contains("serial")) bluetooth[b.at("serial").get<uint32_t>()] = {b.value("name", std::string()), b.value("id", std::string())};
    rooms_ = std::move(rooms);
    bluetooth_ = std::move(bluetooth);
    for (auto& [serial, c] : configs) {
      configs_[serial] = c;
      const auto& g = c.second.accelDir;
      if (const Eigen::Vector3d up(g[0], g[1], g[2]); up.norm() > 0.5) savedUp_[serial] = up.normalized();
    }
    for (auto& [serial, f] : frames) frames_[serial] = std::move(f);
    active_ = -1;
    if (error) error->clear();
    return true;
  } catch (const std::exception& e) {
    // Moved aside, or the next save replaced it with an empty map and every stored
    // room was lost. Its rooms can still be taken back from that copy by hand.
    const std::string kept = path + ".bad-" + std::to_string(std::time(nullptr));
    std::error_code ec;
    std::filesystem::rename(path, kept, ec);
    if (error)
      *error = std::string("room map ") + path + ": " + e.what() +
               (ec ? std::string(" (could not move it aside: ") + ec.message() + ")" : "; kept as " + kept + ", starting a new map");
    return false;
  }
}

bool RoomMap::Save(const std::string& path, std::string* error) const {
  try {
    json rooms = json::array();
    for (const auto& room : rooms_) {
      json bases = json::array();
      for (const auto& [serial, b] : room.bases) {
        if (b.provisional) continue;
        json jb = {{"serial", serial}, {"pose", PoseJson(b.worldFromBase)},
                   {"positionVariance", b.positionVariance}, {"rotationVariance", b.rotationVariance},
                   {"observations", b.observations}, {"origin", b.origin}};
        if (b.origin) jb["levelSamples"] = b.levelSamples;
        if (b.guest) jb["guest"] = true;
        if (b.resetCount) jb["resetCount"] = *b.resetCount;
        bases.push_back(jb);
      }
      rooms.push_back({{"id", room.id}, {"source", room.source}, {"updated", room.updated}, {"modelScale", room.modelScale}, {"bases", bases}});
    }
    json configs = json::array();
    for (const auto& [serial, c] : configs_) {
      json jc = ConfigJson(c.first, c.second);
      if (const auto kept = keptGravity_.find(serial); kept != keptGravity_.end()) jc["gravity"] = kept->second;
      const auto frame = frames_.find(serial);
      if (frame != frames_.end()) {
        std::string bits;
        for (uint8_t b : frame->second) bits.push_back(b == 1 ? '1' : b == 0 ? '0' : '.');
        jc["ootxFrame"] = bits;
      }
      configs.push_back(jc);
    }
    json bluetooth = json::array();
    for (const auto& [serial, b] : bluetooth_) bluetooth.push_back({{"serial", serial}, {"name", b.name}, {"id", b.id}});
    const json j = {{"version", 1}, {"rooms", rooms}, {"baseStations", configs}, {"bluetooth", bluetooth}};
    const std::filesystem::path target(path);
    if (target.has_parent_path()) std::filesystem::create_directories(target.parent_path());
    const std::string temp = path + ".tmp";
    {
      std::ofstream out(platform::FsPath(temp));
      out << j.dump(2) << "\n";
      out.close();  // a write error can show only when the buffer goes out
      if (!out) throw std::runtime_error("write failed");
    }
    platform::ReplaceFile(temp, target);
    if (error) error->clear();
    return true;
  } catch (const std::exception& e) {
    if (error) *error = std::string("saving room map ") + path + ": " + e.what();
    return false;
  }
}

bool RoomMap::ImportSteamDatabase(const std::string& text, std::string* error) {
  try {
    const json j = json::parse(text);
    std::vector<Room> imported;
    if (j.contains("known_universes")) {
      for (const auto& u : j.at("known_universes")) {
        // Our own rooms, written there for SteamVR (src/openvr/steam_rooms.hpp): our map has them.
        if (u.value("openhouse", false)) continue;
        Room room;
        room.source = "steamvr";
        room.id = "steamvr-" + (u.at("id").is_string() ? u.at("id").get<std::string>()
                                                         : std::to_string(u.at("id").get<uint64_t>()));
        if (u.contains("lastChaperoneCommit")) {
          const auto& c = u.at("lastChaperoneCommit");
          room.updated = c.is_string() ? std::stod(c.get<std::string>()) : c.get<double>();
        }
        const auto& tilt = u.at("tilt");
        const Eigen::Matrix3d level =
            Leveling(tilt.at("pitch").get<double>(), tilt.at("roll").get<double>(), u.value("tilt_to_pose_method", 0));
        for (const auto& b : u.at("base_stations")) {
          const auto& target = b.at("target_pose");
          if (target.value("target_serial_number", 0u) != 0) continue;  // not rooted
          const auto p = target.at("pose").get<std::array<double, 7>>();  // qx qy qz qw x y z
          Eigen::Isometry3d baseFromGlobal = Eigen::Isometry3d::Identity();
          baseFromGlobal.linear() = Eigen::Quaterniond(p[3], p[0], p[1], p[2]).normalized().toRotationMatrix();
          baseFromGlobal.translation() = Eigen::Vector3d(p[4], p[5], p[6]);
          Eigen::Isometry3d worldFromGlobal = Eigen::Isometry3d::Identity();
          worldFromGlobal.linear() = level;
          RoomBase base;
          base.serial = b.at("base_serial_number").get<uint32_t>();
          base.worldFromBase = worldFromGlobal * baseFromGlobal.inverse();
          const double variance = target.value("variance", 0.0);
          base.origin = variance == 0.0 && p[4] == 0 && p[5] == 0 && p[6] == 0;
          // The other bases' poses: SteamVR's, maybe from long ago (bases moved since, a room from
          // another tool), with SteamVR's own variance of about a millimetre. Trusted that much, a
          // stale one was fought instead of corrected: the devices refused its light and made no
          // keyframes to correct it with. A starting guess instead, refined by the light like a
          // base being learned (and the room isn't settled until it is).
          base.positionVariance = base.origin ? std::max(variance, 1e-6) : std::max(variance, kImportedPositionVariance);
          base.rotationVariance = base.origin ? std::max(variance, 1e-6) : std::max(variance, kImportedRotationVariance);
          // SteamVR's heading, origin and floor are kept; its level (the stock driver's, from Valve's
          // accelerometers, maybe years ago) is no better than a base's own accelerometer, so the
          // devices level the room as they do a new one (RefineOriginTilt) before it's settled.
          if (base.origin) base.rotationVariance = kImportedLevelVariance;
          base.observations = 1;
          room.bases[base.serial] = base;
        }
        if (!room.bases.empty()) imported.push_back(std::move(room));
      }
    }
    std::map<uint32_t, std::pair<BaseConfig, BaseDynamicState>> configs;
    if (j.contains("base_stations")) {
      for (const auto& b : j.at("base_stations")) {
        const auto& c = b.at("config");
        BaseConfig config;
        BaseDynamicState dynamic;
        config.valid = true;
        config.serial = c.at("serialNumber").get<uint32_t>();
        config.cal = c.at("baseCalibration").get<std::vector<double>>();
        config.hardwareVersion = c.value("modelId", uint8_t(0));
        config.ootxVersion = c.value("ootxVersion", uint8_t(0));
        config.model = ModelForHardware(config.hardwareVersion);
        if (b.contains("dynamic_states") && !b.at("dynamic_states").empty()) {
          const auto& state = b.at("dynamic_states").back().at("dynamic_state");
          if (state.contains("gravity_vector")) dynamic.accelDir = state.at("gravity_vector").get<std::array<float, 3>>();
          dynamic.sysUnlockCount = state.value("reset_count", uint8_t(0));
          dynamic.mode = state.value("basestation_mode", 0);
          if (state.contains("sobChannel")) dynamic.sobChannel = state.at("sobChannel").get<int>();  // 0-based (OOTX agrees)
        }
        if (config.cal.size() == 14) configs[config.serial] = {config, dynamic};
      }
    }
    for (auto& room : imported) {
      bool exists = false;
      for (const auto& r : rooms_) exists |= r.id == room.id;
      if (!exists) {
        Log("Imported room " + room.id + " (" + std::to_string(room.bases.size()) + " bases) from SteamVR");
        rooms_.push_back(std::move(room));
      }
    }
    for (auto& [serial, c] : configs) configs_.emplace(serial, c);
    if (error) error->clear();
    return true;
  } catch (const std::exception& e) {
    if (error) *error = std::string("lighthousedb: ") + e.what();
    return false;
  }
}

// A base (or the origin) power cycled since the room was stored: its pose is kept, with
// the weight of a few seconds of keyframes and at least 1 cm of uncertainty.
bool RoomMap::Locked(const RoomBase& b) {
  // Placed well, not only often: a base locked while still uncertain was never refined
  // again, so it never counted as learned (BaseStationState: 20 mm once locked) and the
  // room never settled (2026-11-08: D7B1AD76 locked at 50 mm, alignment tools waited
  // forever). Until it's within that, the solver keeps refining it.
  constexpr double kLockVariance = 0.02 * 0.02;  // BaseStationState::kLearnedLockedSigma squared
  return !b.origin && !b.relearn && std::max(b.observations, b.storedObservations) >= 100 &&
         b.positionVariance <= kLockVariance;
}

void RoomMap::Suspect(RoomBase& b) {
  if (Locked(b)) return;  // asleep and woken (new reset count) is not moved: its accelerometer tells
  constexpr int kSuspectEvidence = 30;
  b.observations = std::min(b.observations, kSuspectEvidence);
  b.positionVariance = std::max(b.positionVariance, 3 * 0.01 * 0.01);
  b.rotationVariance = std::max(b.rotationVariance, 3 * 0.003 * 0.003);
}

// A base that may have moved a little: Suspect's loosening, locked or not, so the room solver can move it.
// One that didn't move is solved back where it was and locks again with fresh keyframes.
void RoomMap::Loosen(RoomBase& b) {
  constexpr int kLoosenedEvidence = 30;
  b.observations = std::min(b.observations, kLoosenedEvidence);
  b.storedObservations = std::min(b.storedObservations, kLoosenedEvidence);
  b.positionVariance = std::max(b.positionVariance, 3 * 0.01 * 0.01);
  b.rotationVariance = std::max(b.rotationVariance, 3 * 0.003 * 0.003);
  Changed();
}

void RoomMap::OnBaseSeen(const BaseConfig& config, const BaseDynamicState& dynamic) {
  const uint32_t serial = config.serial;
  if (Conflicted(serial)) return;
  const auto previousConfig = configs_.find(serial);
  if (previousConfig == configs_.end() || previousConfig->second.first.cal != config.cal ||
      (dynamic.sobChannel >= 0 && previousConfig->second.second.sobChannel != dynamic.sobChannel))
    dirty_ = true;
  const bool firstSighting = !seenResetCount_.count(serial);
  if (firstSighting && previousConfig != configs_.end()) {
    const auto& g = previousConfig->second.second.accelDir;
    if (Eigen::Vector3d(g[0], g[1], g[2]).norm() > 0.5 && !keptGravity_.count(serial)) keptGravity_[serial] = g;
  }
  // The first sighting can be the one recalled from the room map, which carries the saved gravity itself.
  const auto track = accel_.find(serial);
  const auto savedUp = savedUp_.find(serial);
  const bool firstLive = !dynamic.cached && (track == accel_.end() || !track->second.has);
  const Eigen::Vector3d* saved = firstLive && savedUp != savedUp_.end() ? &savedUp->second : nullptr;
  const int lastChannel = previousConfig != configs_.end() ? previousConfig->second.second.sobChannel : -1;
  configs_[serial] = {config, dynamic};
  if (dynamic.sobChannel < 0) configs_[serial].second.sobChannel = lastChannel;  // seen without one: keep the last
  const int resetCount = dynamic.sysUnlockCount;
  seenResetCount_[serial] = resetCount;
  CheckAccel(serial, dynamic, saved);

  const double now = HostNow();
  lastSeen_[serial] = now;
  if (firstSighting && !frozen_) {
    for (const Room& room : rooms_) {
      const double turned = TurnedDegrees(room, serial);
      if (turned < 0) continue;
      const RoomBase& base = room.bases.at(serial);
      if (base.origin ? !Stale(room) : TurnedSinceSaved(base)) continue;
      char text[240];
      if (base.origin)
        std::snprintf(text, sizeof text, "Room %s is stale: origin %08X turned %.1f deg since it was saved; not using it",
                      room.id.c_str(), serial, turned);
      else
        std::snprintf(text, sizeof text, "Room %s has base %08X %.1f deg off its accelerometer: not using it there",
                      room.id.c_str(), serial, turned);
      Log(text);
    }
  }
  // Choose the room when a base first shows up, and whenever one the active room doesn't claim
  // is seen: walking from one room into another, the second room's bases are already known
  // this session, and with first sightings alone the first room was kept for good.
  if (!firstSighting && (active_ < 0 || Claims(rooms_[size_t(active_)], serial))) return;
  ChooseRoomFor(serial, now);
  if (auto* room = ActiveRoom()) {
    auto found = room->bases.find(serial);
    if (found != room->bases.end() && found->second.origin && !frozen_) CheckOriginReset(*room, found->second, dynamic);
  }
  // The reset count (OOTX sys_unlock_count) counts rotor locks since power-up: it
  // changes on every power cycle or wake from standby, moved or not. Nothing is
  // thrown away for it; the stored pose keeps little weight, so the room solver
  // follows a nudge within the session, and a real move (ApplySolved) is retaken.
  if (auto* room = ActiveRoom()) {
    auto found = room->bases.find(serial);
    if (found != room->bases.end() && found->second.resetCount && *found->second.resetCount != resetCount &&
        !found->second.origin) {
      Suspect(found->second);
      found->second.resetCount = resetCount;
      Changed();
    }
  }
}

void RoomMap::OnBaseLight(uint32_t serial, const std::string& device, bool inUse) {
  const double now = HostNow();
  lastLight_[serial] = now;
  if (!device.empty()) {
    auto& light = deviceLight_[device];
    light.inUse = inUse;
    light.lastLight[serial] = now;
  }
  if (active_ < 0 || Conflicted(serial) || Claims(rooms_[size_t(active_)], serial)) return;
  if (!inUse && Voting(now)) return;
  double& choiceAt = lightChoiceAt_.try_emplace(serial, -1).first->second;
  if (now - choiceAt < kLightChoiceEvery) return;
  choiceAt = now;
  ChooseRoomFor(serial, now);
}

// Its own accelerometer against its pose in the room. A stored room (imported from SteamVR, or saved by an
// earlier session) keeps the tilt each base had then; one turned since (remounted, stood upright on a desk, ...)
// has a stale place there. A SteamVR universe can be off for some of its stations only: a user's held two
// rooms, one room's stations 20 deg off their accelerometers and the other's within 3.5.
double RoomMap::TurnedDegrees(const Room& room, uint32_t serial) const {
  const auto base = room.bases.find(serial);
  if (base == room.bases.end()) return -1;
  const auto off = TiltOffAccelerometer(serial, base->second.worldFromBase);
  return off && *off > kStaleRad ? *off * kDegreesPerRadian : -1;
}

std::optional<double> RoomMap::TiltOffAccelerometer(uint32_t serial, const Eigen::Isometry3d& worldFromBase) const {
  const auto config = configs_.find(serial);
  if (config == configs_.end()) return std::nullopt;
  const auto& g = config->second.second.accelDir;
  const Eigen::Vector3d up(g[0], g[1], g[2]);
  if (up.norm() < 0.5) return std::nullopt;
  return std::acos(std::clamp((worldFromBase.rotation() * up.normalized()).y(), -1.0, 1.0));
}

// Being relearned or knocked in the active room: its stored pose is on its way out, and it stays the room's.
bool RoomMap::Settling(const Room& room, const RoomBase& base) const {
  if (&room != Active()) return false;
  const auto accel = accel_.find(base.serial);
  return base.relearn || (base.origin && originRelearn_) || (accel != accel_.end() && accel->second.strikes > 0);
}

// Re-levelling a room whose origin turned kept the stale layout, and every device fought it (live, lhbs:
// A101B835 upright one day, tilted 50-60 deg on others; the headset reset every 4 s and flew between bases).
bool RoomMap::Stale(const Room& room) const {
  if (frozen_) return false;
  const auto origin = std::ranges::find_if(room.bases, [](const auto& entry) { return entry.second.origin; });
  return origin != room.bases.end() && !origin->second.placedThisSession && !Settling(room, origin->second) &&
         TurnedDegrees(room, origin->first) >= 0 && !(TurnedSinceSaved(origin->second) && Gauge(room));
}

bool RoomMap::TurnedSinceSaved(const RoomBase& base) const {
  const auto saved = savedUp_.find(base.serial);
  if (base.placedThisSession || saved == savedUp_.end() || !turnedSinceSaved_.contains(base.serial)) return false;
  const Eigen::Vector3d upWorld = base.worldFromBase.rotation() * saved->second;
  return std::acos(std::clamp(upWorld.y(), -1.0, 1.0)) <= kStaleRad;
}

void RoomMap::RelearnTurned() {
  Room* room = ActiveRoom();
  if (!room || frozen_) return;
  for (const auto& [serial, degrees] : turnedSinceSaved_) {
    const auto base = room->bases.find(serial);
    if (base == room->bases.end() || !TurnedSinceSaved(base->second)) continue;
    char why[80];
    std::snprintf(why, sizeof why, "turned %.1f deg since the room was saved", degrees);
    Bump(serial, why, true);
  }
}

bool RoomMap::Places(const Room& room, uint32_t serial) const {
  const auto found = room.bases.find(serial);
  if (found == room.bases.end()) return false;
  if (frozen_ || found->second.placedThisSession || Settling(room, found->second)) return true;
  return !Stale(room) && (TurnedDegrees(room, serial) < 0 || TurnedSinceSaved(found->second));
}

bool RoomMap::Owns(const Room& room, uint32_t serial) const {
  return Places(room, serial) && !room.bases.at(serial).guest;
}

bool RoomMap::Claims(const Room& room, uint32_t serial) const {
  if (!Places(room, serial)) return false;
  const auto owner = [&](const Room& other) { return &other != &room && Owns(other, serial) && !Superseded(other); };
  return !room.bases.at(serial).guest || std::ranges::none_of(rooms_, owner);
}

// Through a doorway a device sees the next room's stations with this room's. Placed here from those views, they
// merged the rooms (live: three stations chained in from one view of one of them, 4.6 m away, ended 3-6 deg off
// their accelerometers and their own room was never used again).
bool RoomMap::ClaimedElsewhere(uint32_t serial) const {
  const Room* active = Active();
  return std::ranges::any_of(rooms_, [&](const Room& room) { return &room != active && !SamePlace(room) && Claims(room, serial); });
}

bool RoomMap::DropProvisional(uint32_t serial) {
  Room* room = ActiveRoom();
  if (!room) return false;
  const auto base = room->bases.find(serial);
  if (base == room->bases.end() || !base->second.provisional) return false;
  room->bases.erase(base);
  provisionalDroppedAt_[serial] = HostNow();
  Log("Base " + Hex(serial) + " has no place in room " + room->id + " again: light contradicts the one a device's views gave it");
  ++revision_;
  Changed();
  return true;
}

bool RoomMap::OfTwoRooms(uint32_t one, uint32_t other) const {
  const Room* active = Active();
  if (!active || Claims(*active, one) == Claims(*active, other)) return false;
  return ClaimedElsewhere(Claims(*active, one) ? other : one);
}

// A room learned again switched back to its older copy at the first sweep of a station it hadn't placed yet, and
// with the older copy claiming that station, never placed it.
bool RoomMap::SamePlace(const Room& other) const {
  const Room* active = Active();
  return active ? SamePlace(*active, other) : Superseded(other);
}

bool RoomMap::SamePlace(const Room& room, const Room& other) const {
  if (Superseded(other)) return true;
  if (&other == &room) return false;
  auto claimed = room.bases | std::views::keys | std::views::filter([&](uint32_t serial) { return Claims(room, serial); });
  return !claimed.empty() && std::ranges::all_of(claimed, [&](uint32_t serial) { return Claims(other, serial); });
}

bool RoomMap::Superseded(const Room& imported) const {
  const auto shares = [&](const Room& learned) {
    return learned.source != "steamvr" && std::ranges::any_of(learned.bases | std::views::keys, [&](uint32_t serial) {
      return Owns(learned, serial) && Owns(imported, serial);
    });
  };
  return imported.source == "steamvr" && std::ranges::any_of(rooms_, shares);
}

bool RoomMap::LitNow(const std::string& device, uint32_t serial) const {
  const auto light = deviceLight_.find(device);
  if (light == deviceLight_.end()) return false;
  const auto at = light->second.lastLight.find(serial);
  return at != light->second.lastLight.end() && HostNow() - at->second < kLitNowFor;
}

// Visible: its light came in the last kLightVisibleFor seconds or, for a base no device has
// used the light of, its OOTX in the last kVisibleFor; not at any time this session (then a room
// once seen was "visible" forever and never left).
int RoomMap::VisibleIn(const Room& room, double now) const {
  return int(std::ranges::count_if(room.bases, [&](const auto& entry) {
    if (!Claims(room, entry.first)) return false;
    if (const auto light = lastLight_.find(entry.first); light != lastLight_.end()) return now - light->second < kLightVisibleFor;
    const auto seen = lastSeen_.find(entry.first);
    return seen != lastSeen_.end() && now - seen->second < kVisibleFor;
  }));
}

bool RoomMap::Voting(double now) const {
  return std::ranges::any_of(deviceLight_, [&](const auto& entry) {
    return entry.second.inUse &&
           std::ranges::any_of(entry.second.lastLight, [&](const auto& light) { return now - light.second < kLightVisibleFor; });
  });
}

int RoomMap::Votes(const Room& room, const Room* against, double now) const {
  return int(std::ranges::count_if(deviceLight_, [&](const auto& entry) {
    if (!entry.second.inUse) return false;
    const auto litOnlyIn = [&](const Room& in, const Room* notIn) {
      return std::ranges::count_if(entry.second.lastLight, [&](const auto& light) {
        return now - light.second < kLightVisibleFor && Places(in, light.first) && !(notIn && Places(*notIn, light.first));
      });
    };
    const auto lit = litOnlyIn(room, against);
    return lit > 0 && (!against || lit > litOnlyIn(*against, &room));
  }));
}

bool RoomMap::Present(const Room& room, double now) const {
  return Voting(now) ? Votes(room, nullptr, now) > 0 : VisibleIn(room, now) > 0;
}

bool RoomMap::SwitchRoomFor(uint32_t serial, double now, bool away) {
  const Room* active = Active();
  if (active && Claims(*active, serial)) return false;
  const bool voting = Voting(now);
  if (active && !voting && VisibleIn(*active, now) > 0) return false;
  int best = -1, bestScore = 0;
  for (size_t i = 0; i < rooms_.size(); ++i) {
    const Room& room = rooms_[i];
    if (&room == active || !Claims(room, serial) || (away ? Superseded(room) : SamePlace(room))) continue;
    int score;
    if (!voting) {
      score = VisibleIn(room, now);
    } else {
      score = Votes(room, active, now);
      if (active && score <= Votes(*active, &room, now)) continue;
    }
    if (best < 0 || score > bestScore || (score == bestScore && room.updated > rooms_[size_t(best)].updated)) {
      best = int(i);
      bestScore = score;
    }
  }
  if (best < 0) return false;
  active_ = best;
  ResetLevel();
  Log("Using room " + rooms_[size_t(best)].id + " (base " + Hex(serial) + ")");
  ++revision_;
  RelearnTurned();
  return true;
}

void RoomMap::ChooseRoomFor(uint32_t serial, double now) {
  if (SwitchRoomFor(serial, now)) return;
  const bool known = std::ranges::any_of(rooms_, [&](const Room& room) { return room.bases.contains(serial); });
  if (const Room* room = Active()) {
    // A tracker left in the other room started a third room with that room's OOTX, while the devices in use saw
    // only stations no room claims.
    if (Claims(*room, serial) || ClaimedElsewhere(serial) || Present(*room, now)) return;
    // A stored room of this place and the next has the next room's stations and this one's alike.
    if (Voting(now) && SwitchRoomFor(serial, now, true)) return;
    // A station that only rooms sharing a station with this one have is of this place, and is learned here: seen
    // alone before it was placed, it started a room of its own, and the two rooms kept each other's station out.
    const auto own = [](const Room& of, uint32_t station) {
      const auto found = of.bases.find(station);
      return found != of.bases.end() && !found->second.guest;
    };
    const bool joins = !room->bases.contains(serial) && std::ranges::all_of(rooms_, [&](const Room& other) {
      return !other.bases.contains(serial) ||
             std::ranges::any_of(room->bases | std::views::keys, [&](uint32_t station) { return own(*room, station) && own(other, station); });
    });
    // An empty room (new, or reset) learns the stations seen next.
    if (room->bases.empty()) return;
    // It may still be of the next room, which no device need ever see together with this one.
    if (joins && !Stale(*room) && !Away(*room, serial, now)) return;
  }
  CreateRoom(known ? "no stored room has base " + Hex(serial) + " where it is now" : "no stored room contains base " + Hex(serial));
}

bool RoomMap::Away(const Room& room, uint32_t serial, double now) {
  auto lights = deviceLight_ | std::views::values | std::views::filter(&DeviceLight::inUse) |
                std::views::transform(&DeviceLight::lastLight) | std::views::join;
  const bool lit = std::ranges::any_of(lights, [&](const auto& light) { return light.first == serial && now - light.second < kLightVisibleFor; });
  if (!lit) {
    awaySince_.erase(serial);
    return false;
  }
  const auto [entry, started] = awaySince_.try_emplace(serial, now);
  double& since = entry->second;
  const bool back = std::ranges::any_of(lights, [&](const auto& light) { return light.second >= since && Places(room, light.first); });
  if (started || back) {
    since = now;
    return false;
  }
  return now - since >= kAwayFor;
}

void RoomMap::CreateRoom(const std::string& why) {
  Room room;
  room.source = "lh";
  for (auto t = int64_t(Now());; ++t) {
    room.id = "room-" + std::to_string(t);
    if (std::ranges::none_of(rooms_, [&](const Room& r) { return r.id == room.id; })) break;
  }
  room.updated = Now();
  rooms_.push_back(room);
  active_ = int(rooms_.size()) - 1;
  ResetLevel();
  keptGravity_.clear();  // a new room: its bases are learned where they are now
  Log("Created new room " + room.id + " (" + why + ")");
  Changed();
}

void RoomMap::ResetLevel() {
  levelTarget_.reset();
  levelUp_.reset();
  levelOffers_.clear();
  levelSampleAt_ = levelTime_ = levelTargetAt_ = inUseLevelAt_ = std::numeric_limits<double>::quiet_NaN();
  levelled_ = false;
  solvedTarget_.clear();
  originRelearn_ = false;
  awaySince_.clear();
  ++bumps_;  // a solve under way was made in the previous room
}

// A new reset count on the origin means the others' places relative to it are suspect: they are relearned.
void RoomMap::CheckOriginReset(Room& room, RoomBase& origin, const BaseDynamicState& dynamic) {
  const int resetCount = dynamic.sysUnlockCount;
  if (origin.resetCount && *origin.resetCount != resetCount) {  // power cycled: see OnBaseSeen
    for (auto& [s, b] : room.bases)
      if (!b.origin) Suspect(b);
    Changed();
  }
  origin.resetCount = resetCount;
}

void RoomMap::SetOotxFrame(uint32_t serial, const std::vector<uint8_t>& frame) {
  auto& stored = frames_[serial];
  if (stored != frame) { stored = frame; dirty_ = true; }
}

void RoomMap::SetConflictedBases(std::set<uint32_t> bases) {
  if (bases == conflictedBases_) return;
  for (uint32_t serial : bases) solvedTarget_.erase(serial);
  if (bases.contains(Origin())) { levelTarget_.reset(); levelUp_.reset(); levelOffers_.clear(); }
  conflictedBases_ = std::move(bases);
  ++revision_;
  ++bumps_;  // Discard room solves that used observations from before the conflict.
}

const RoomBase* RoomMap::Base(uint32_t serial) const {
  const Room* room = Active();
  if (!room || Conflicted(serial) || !Places(*room, serial)) return nullptr;
  return &room->bases.at(serial);
}

std::vector<RoomBase> RoomMap::Bases() const {
  std::vector<RoomBase> out;
  if (const Room* room = Active())
    for (const auto& [serial, base] : room->bases)
      if (!Conflicted(serial) && Places(*room, serial)) out.push_back(base);
  return out;
}

bool RoomMap::Empty() const {
  const Room* room = Active();
  return !room || room->bases.empty();
}

bool RoomMap::EstablishOrigin(uint32_t serial, const std::array<double, 2>& tilt, double tiltVariance) {
  Room* room = ActiveRoom();
  if (!room || !room->bases.empty() || Conflicted(serial) || ClaimedElsewhere(serial)) return false;
  // On 1.0, the C/slave station is timed off the B/master; the master is the steadier reference and
  // the better origin. A far, weakly-seen slave as origin gave each device a different idea of where it
  // is (596976F2 2026-12-06: calibrated 20 deg apart by two devices, the room hung off it and devices
  // kept flying off and reacquiring). The master usually bootstraps within the same moment, so defer the
  // slave's origin briefly and let the master take it. 2.0 stations are independent: any origin is fine.
  if (const auto me = configs_.find(serial);
      me != configs_.end() && me->second.first.model < 2 && me->second.second.mode == 3) {
    bool masterSeen = false;
    for (const auto& [other, cd] : configs_)
      if (other != serial && cd.first.model < 2 && cd.second.mode == 2) { masterSeen = true; break; }
    if (masterSeen) {
      if (masterWaitRoom_ != room->id) { masterWaitRoom_ = room->id; masterWaitStart_ = clock_; }
      if (clock_ - masterWaitStart_ < kMasterOriginWait) return false;  // the master takes the origin
    }
  }
  RoomBase base;
  base.serial = serial;
  keptGravity_.erase(serial);
  base.origin = true;
  base.placedThisSession = true;
  base.worldFromBase = Eigen::Isometry3d::Identity();
  base.worldFromBase.linear() = Leveling(tilt[0], tilt[1], 0);
  base.positionVariance = 0;
  base.rotationVariance = tiltVariance;
  base.observations = 1;
  if (seenResetCount_.count(serial)) base.resetCount = seenResetCount_[serial];
  room->bases[serial] = base;
  char text[160];
  std::snprintf(text, sizeof text, "Setting %08X as the origin of room %s (pitch %.2f deg roll %.2f deg)", serial,
                room->id.c_str(), tilt[0] * kDegreesPerRadian, tilt[1] * kDegreesPerRadian);
  Log(text);
  Changed();
  return true;
}

void RoomMap::Observe(const std::string& device, uint32_t primary, uint32_t alt,
                      const Eigen::Isometry3d& altFromPrimary, double positionVariance, double rotationVariance,
                      double time) {
  Room* room = ActiveRoom();
  if (!room || primary == alt || frozen_ || Conflicted(primary) || Conflicted(alt)) return;
  const std::string key = device + ":" + Hex(primary) + ":" + Hex(alt);
  auto last = lastObservation_.find(key);
  if (last != lastObservation_.end() && time - last->second < 0.5 && time >= last->second) return;
  lastObservation_[key] = time;

  auto p = room->bases.find(primary);
  auto a = room->bases.find(alt);
  const bool havePrimary = Claims(*room, primary), haveAlt = Claims(*room, alt);
  if (!havePrimary && !haveAlt) return;
  // A pose carried on since one of them last lit the device says where the device was, not where it is.
  if (!(LitNow(device, primary) && LitNow(device, alt))) return;
  const bool guest = havePrimary != haveAlt && Places(*room, havePrimary ? alt : primary);
  if (havePrimary != haveAlt) {
    const RoomBase& here = havePrimary ? p->second : a->second;
    const uint32_t there = havePrimary ? alt : primary;
    const Eigen::Isometry3d measured = here.worldFromBase * (havePrimary ? altFromPrimary.inverse() : altFromPrimary);
    const double pv = here.positionVariance + positionVariance, rv = here.rotationVariance + rotationVariance;
    if (JoinRoomOf(device, here.serial, there, measured, pv, rv)) return;
  }
  auto addBase = [&](uint32_t serial, const Eigen::Isometry3d& pose, double pv, double rv, uint32_t from) {
    // One the room has but doesn't claim is the solver's to place again, from more than one view.
    if (room->bases.contains(serial) || ClaimedElsewhere(serial)) return;
    RoomBase base;
    base.serial = serial;
    keptGravity_.erase(serial);
    base.worldFromBase = pose;
    base.positionVariance = pv;
    base.rotationVariance = rv;
    base.observations = 1;
    if (seenResetCount_.count(serial)) base.resetCount = seenResetCount_[serial];
    base.placedThisSession = true;
    room->bases[serial] = base;
    char text[200];
    std::snprintf(text, sizeof text, "Located base %08X from %08X via %s (%.2fm from origin)", serial, from,
                  device.c_str(), pose.translation().norm());
    Log(text);
    Changed();
  };
  if (havePrimary && !haveAlt && !guest) {
    addBase(alt, p->second.worldFromBase * altFromPrimary.inverse(), p->second.positionVariance + positionVariance,
            p->second.rotationVariance + rotationVariance, primary);
    return;
  }
  if (!havePrimary && haveAlt && !guest) {
    addBase(primary, a->second.worldFromBase * altFromPrimary, a->second.positionVariance + positionVariance,
            a->second.rotationVariance + rotationVariance, alt);
    return;
  }
  // Both located: refine the one that is not the origin and is less certain; a guest, and nothing by it.
  RoomBase* target;
  Eigen::Isometry3d measured;
  double mpv, mrv;
  const bool updateAlt = guest ? !haveAlt : !a->second.origin && (p->second.origin || a->second.positionVariance >= p->second.positionVariance);
  if (updateAlt) {
    target = &a->second;
    measured = p->second.worldFromBase * altFromPrimary.inverse();
    mpv = p->second.positionVariance + positionVariance;
    mrv = p->second.rotationVariance + rotationVariance;
  } else {
    if (p->second.origin) return;
    target = &p->second;
    measured = a->second.worldFromBase * altFromPrimary;
    mpv = a->second.positionVariance + positionVariance;
    mrv = a->second.rotationVariance + rotationVariance;
  }
  // Relearning: the room solver re-places it from fresh keyframes; against the old pose meanwhile, every device's
  // view disagreed and loosened it over and over (a base 30 cm off, called knocked by the solver).
  if (Locked(*target) || target->relearn) return;
  const double dp = (measured.translation() - target->worldFromBase.translation()).norm();
  const double dr = Angle(measured.rotation(), target->worldFromBase.rotation());
  const bool uncertain = target->positionVariance > 0.01;
  if (!uncertain && (dp > 0.10 || dr > 0.0523599)) {
    if (++target->inconsistent >= 10) {
      char text[200];
      std::snprintf(text, sizeof text, "Base %08X disagrees with the room map by %.0fmm / %.1f deg; relearning it (solver re-solves it)",
                    target->serial, dp * 1000, dr * kDegreesPerRadian);
      Log(text);
      // One device's filter (a drifting or occluded one: live, a headset 4-5 deg off)
      // must not rewrite the room on its own: the base stays, uncertain, and the
      // solver places it again from every device's fresh keyframes, gliding there.
      target->positionVariance = std::max(target->positionVariance, 0.02);
      target->rotationVariance = std::max(target->rotationVariance, 0.0523599 * 0.0523599);
      target->inconsistent = 0;
      target->farSolves = 0;
      // Still the solver's: with solved cleared, the next observation from this same
      // device blended the base half way to its view.
      relearned_.push_back(target->serial);
      Changed();
    }
    return;
  }
  target->inconsistent = 0;
  if (target->solved) return;  // the room solver owns this pose
  const double kp = std::clamp(target->positionVariance / (target->positionVariance + mpv), 0.002, 0.5);
  const double kr = std::clamp(target->rotationVariance / (target->rotationVariance + mrv), 0.002, 0.5);
  const Eigen::Quaterniond q0(target->worldFromBase.rotation()), q1(measured.rotation());
  target->worldFromBase.translation() += kp * (measured.translation() - target->worldFromBase.translation());
  target->worldFromBase.linear() = q0.slerp(kr, q1).normalized().toRotationMatrix();
  target->positionVariance = std::max(target->positionVariance * mpv / (target->positionVariance + mpv), 1e-7);
  target->rotationVariance = std::max(target->rotationVariance * mrv / (target->rotationVariance + mrv), 1e-7);
  ++target->observations;
  if (seenResetCount_.count(target->serial)) target->resetCount = seenResetCount_[target->serial];
  Changed();
}

const RoomMap::JoinView* RoomMap::Agreed(const std::deque<JoinView>& views, size_t count, double within, Eigen::Isometry3d JoinView::*kind,
                                         const Room& moved) const {
  if (views.size() < count) return nullptr;
  const auto last = std::ranges::subrange(views.end() - std::ptrdiff_t(count), views.end());
  const auto apartFromOthers = [&](const JoinView& view) {
    return std::ranges::max(last | std::views::transform([&](const JoinView& another) {
      return std::ranges::max(moved.bases | std::views::values | std::views::transform([&](const RoomBase& base) {
        return (view.*kind * base.worldFromBase.translation() - another.*kind * base.worldFromBase.translation()).norm();
      }));
    }));
  };
  const auto nearest = std::ranges::min_element(last, {}, apartFromOthers);
  return apartFromOthers(*nearest) > within ? nullptr : &*nearest;
}

std::optional<Eigen::Isometry3d> RoomMap::SeenAsOnePlace(const Room& older, const Room& newer, const JoinViews& views) const {
  std::map<std::pair<uint32_t, uint32_t>, JoinView> seen;
  for (const auto& [stations, of] : views) {
    const auto [ofOlder, ofNewer] = stations;
    if (!Owns(older, ofOlder) || Owns(newer, ofOlder) || !Owns(newer, ofNewer) || Owns(older, ofNewer)) continue;
    if (const JoinView* view = Agreed(of, kJoinViews, kJoinWithin, &JoinView::asSeen, newer)) seen.emplace(stations, *view);
  }
  for (auto one = seen.begin(); one != seen.end(); ++one) {
    for (auto two = std::next(one); two != seen.end(); ++two) {
      if (one->first.first == two->first.first || one->first.second == two->first.second) continue;
      const auto across = seen.find({one->first.first, two->first.second}), back = seen.find({two->first.first, one->first.second});
      if (across == seen.end() || back == seen.end()) continue;
      const std::deque<JoinView> four{one->second, two->second, across->second, back->second};
      if (const JoinView* view = Agreed(four, four.size(), kJoinWithin, &JoinView::asSeen, newer)) return view->asSeen;
    }
  }
  return std::nullopt;
}

bool RoomMap::JoinRoomOf(const std::string& device, uint32_t here, uint32_t serial, const Eigen::Isometry3d& worldFromBase, double positionVariance,
                         double rotationVariance) {
  const auto active = rooms_.begin() + active_;
  const auto other = std::ranges::find_if(rooms_, [&](const Room& room) { return &room != &*active && !SamePlace(room) && Claims(room, serial); });
  if (other == rooms_.end()) return false;
  const auto older = std::min(active, other), newer = std::max(active, other);
  // Each room keeps the level its own devices gave it: a view through a doorway turns and shifts the other room.
  const Eigen::Isometry3d& there = other->bases.at(serial).worldFromBase;
  const Eigen::Vector3d x = worldFromBase.rotation() * there.rotation().transpose() * Eigen::Vector3d::UnitX();
  const Eigen::AngleAxisd turn(std::atan2(-x.z(), x.x()), Eigen::Vector3d::UnitY());
  const JoinView activeFromOther{Eigen::Translation3d(worldFromBase.translation() - turn * there.translation()) * turn, worldFromBase * there.inverse(), device};
  JoinViews& roomViews = joinViews_[{older->id, newer->id}];
  std::deque<JoinView>& views = roomViews[active == older ? std::pair(here, serial) : std::pair(serial, here)];
  views.push_back(active == older ? activeFromOther : JoinView{activeFromOther.level.inverse(), activeFromOther.asSeen.inverse(), device});
  if (views.size() > kJoinViewsOfOne) views.pop_front();
  auto into = older, from = newer;
  // The newer room goes into the older one, unless more estimates gave the newer one its level: an older room
  // only a tracker lying in it had levelled (5.6 deg off) took in the room the worn devices had, and the room
  // solver then turned that room's stations to the tilted one.
  const auto levelSamples = [](const Room& room) {
    const auto origin = std::ranges::find_if(room.bases, [](const auto& entry) { return entry.second.origin; });
    return origin == room.bases.end() ? 0 : origin->second.levelSamples;
  };
  if (into->source == "lh" && levelSamples(*into) < std::min(levelSamples(*from), kSettledSamples)) std::swap(into, from);
  const auto claimed = [&](const Room& room) {
    return std::ranges::count_if(room.bases | std::views::keys, [&](uint32_t station) { return Claims(room, station); });
  };
  if (claimed(*from) > 1 && claimed(*into) == 1 && into->source == "lh") std::swap(into, from);
  const auto asJoin = [&](const Eigen::Isometry3d& olderFromNewer) { return into == older ? olderFromNewer : olderFromNewer.inverse(); };
  std::optional<Eigen::Isometry3d> intoFromFrom;
  const bool several = claimed(*from) > 1;
  if (several && from->source == "lh") {
    if (const auto onePlace = SeenAsOnePlace(*older, *newer, roomViews)) intoFromFrom = asJoin(*onePlace);
  }
  if (!intoFromFrom) {
    const auto last = views | std::views::drop(views.size() - std::min(views.size(), kJoinViews));
    const bool ofOne = std::ranges::all_of(last, [&](const JoinView& one) { return one.device == device; });
    const bool asGuest = from->source != "lh" || several;
    const JoinView* view = ofOne && !asGuest ? Agreed(views, kJoinViewsOfOne, kJoinWithin / 2, &JoinView::level, *newer)
                                             : Agreed(views, kJoinViews, kJoinWithin, &JoinView::level, *newer);
    if (!view) return false;
    if (asGuest) {
      // The views turn and shift the station between two levels: it is placed as far off this room's as either
      // still is from its own.
      const bool levelled = levelSamples(*active) >= kSettledSamples && levelSamples(*other) >= kSettledSamples;
      const bool forNow = ofOne || !levelled;
      const auto has = active->bases.find(serial);
      if (has != active->bases.end() && (forNow || !has->second.provisional)) return false;
      const auto dropped = provisionalDroppedAt_.find(serial);
      if (forNow && dropped != provisionalDroppedAt_.end() && HostNow() - dropped->second < kProvisionalAgainAfter) return false;
      const Eigen::Isometry3d otherFromActive = active == older ? view->level.inverse() : view->level;
      const auto share = [&](Room& in, const Room& of, uint32_t station, const Eigen::Isometry3d& inFromOf) {
        const auto placed = in.bases.find(station);
        if ((placed != in.bases.end() && !placed->second.provisional) || !MayBeGuest(in, station)) return false;
        const RoomBase& theirs = of.bases.at(station);
        AddGuest(in, station, inFromOf * theirs.worldFromBase, theirs.positionVariance + positionVariance, theirs.rotationVariance + rotationVariance, 1,
                 ofOne ? "one device's views of both rooms" : levelled ? "views of both rooms" : "views of both rooms, one still being levelled");
        in.bases.at(station).provisional = forNow;
        return true;
      };
      if (!forNow) share(*other, *active, here, otherFromActive);
      return share(*active, *other, serial, otherFromActive.inverse());
    }
    intoFromFrom = asJoin(view->level);
  }
  int joined = 0;
  for (const auto& [station, placed] : from->bases) {
    if (!Claims(*from, station)) continue;
    const auto guest = into->bases.find(station);
    if (guest != into->bases.end() && (guest->second.solved || !several)) {
      guest->second.guest = false;
      continue;
    }
    RoomBase base;
    base.serial = station;
    base.worldFromBase = *intoFromFrom * placed.worldFromBase;
    base.positionVariance = placed.positionVariance + positionVariance;
    base.rotationVariance = placed.rotationVariance + rotationVariance;
    base.observations = 1;
    base.resetCount = placed.resetCount;
    base.placedThisSession = true;
    if (guest != into->bases.end()) base.epoch = guest->second.epoch + 1;
    into->bases[station] = base;
    keptGravity_.erase(station);
    if (into == active) solvedTarget_.erase(station);
    ++joined;
  }
  const Eigen::Vector3d shift = intoFromFrom->translation();
  const Eigen::Vector3d ahead = intoFromFrom->rotation() * Eigen::Vector3d::UnitX();
  char text[280];
  std::snprintf(text, sizeof text, "Joined room %s into room %s: %d base station(s), turned %.1f deg and moved %.2f %.2f %.2f m, from %s", from->id.c_str(),
                into->id.c_str(), joined, std::atan2(-ahead.z(), ahead.x()) * kDegreesPerRadian, shift.x(), shift.y(), shift.z(),
                several ? "views of two stations of each with both of the other's" : "views of both rooms");
  const bool switched = from == active;
  const auto kept = (into - rooms_.begin()) - (from < into ? 1 : 0);
  rooms_.erase(from);
  joinViews_.clear();
  active_ = int(kept);
  if (switched) {
    ResetLevel();
    RelearnTurned();
  }
  Log(text);
  ++revision_;
  Changed();
  return true;
}

bool RoomMap::Stuck(uint32_t serial) {
  const double now = clock_;
  // A device's filter calling a base off (Observe) loosens it at once; the room solver takes it from there.
  // Taking mixed keyframes for every such base had the solver nudging it from one keyframe at a time, and the
  // next device calling it off again, over and over (mixed-1127 from scratch: 2 relearns -> 15).
  constexpr double kStuckFor = 20;
  const RoomBase* b = Base(serial);
  if (!b || b->origin || (!b->relearn && b->positionVariance < 0.01)) { untrustedSince_.erase(serial); return false; }
  const auto since = untrustedSince_.emplace(serial, now).first->second;
  if (now < since) untrustedSince_[serial] = now;
  return now - since >= kStuckFor;
}

uint32_t RoomMap::Origin() const {
  if (const Room* room = Active())
    for (const auto& [serial, b] : room->bases)
      if (b.origin) return serial;
  return 0;
}

namespace {
constexpr double kMoveFloor = 0.05;                     // m: closer than this is never a move
constexpr double kMoveRotFloor = 0.5 * kRadiansPerDegree;
constexpr double kMoveSigmas = 5.0;
constexpr double kRelearnVariance = 3 * 0.02 * 0.02;    // a solve this confident re-places a bumped base
constexpr double kBumpRad = 1.2 * kRadiansPerDegree; // accelerometer turn: 2-3 counts of its 1/127
// Against the gravity saved by an earlier session: the reference followed the base's thermal drift
// while it ran warm, and a base just woken from standby reads cold. A 1.3 deg difference on the first
// frames re-learned a base at every first start (back after a SteamVR restart); a base moved while
// nothing ran turns far more.
constexpr double kBumpSavedRad = 2.5 * kRadiansPerDegree;
}  // namespace

bool RoomMap::FarOff(uint32_t serial, const Eigen::Isometry3d& pose, double pv, double rv) const {
  const RoomBase* b = Base(serial);
  if (!b || b->origin) return false;
  const auto target = solvedTarget_.find(serial);
  const Eigen::Isometry3d& now = target != solvedTarget_.end() ? target->second : b->worldFromBase;
  const double dp = (now.translation() - pose.translation()).norm();
  const double dr = Eigen::AngleAxisd(now.rotation().transpose() * pose.rotation()).angle();
  const double sigma = std::sqrt((b->positionVariance + pv) / 3), rsigma = std::sqrt((b->rotationVariance + rv) / 3);
  return dp > std::max(kMoveFloor, kMoveSigmas * sigma) || dr > std::max(kMoveRotFloor, kMoveSigmas * rsigma);
}

bool RoomMap::LevelWithItsAccelerometer(uint32_t serial, const Eigen::Isometry3d& worldFromBase) const {
  const auto off = TiltOffAccelerometer(serial, worldFromBase);
  return off && *off < kGuestTilt;
}

void RoomMap::AddGuest(Room& room, uint32_t serial, const Eigen::Isometry3d& worldFromBase, double positionVariance, double rotationVariance,
                       int keyframes, const std::string& from) {
  RoomBase base;
  base.serial = serial;
  base.worldFromBase = worldFromBase;
  base.positionVariance = positionVariance;
  base.rotationVariance = rotationVariance;
  base.observations = keyframes;
  if (seenResetCount_.count(serial)) base.resetCount = seenResetCount_[serial];
  base.placedThisSession = true;
  base.guest = true;
  if (const auto turned = room.bases.find(serial); turned != room.bases.end()) base.epoch = turned->second.epoch + 1;
  room.bases[serial] = base;
  if (&room == Active()) {
    solvedTarget_.erase(serial);
    keptGravity_.erase(serial);
  }
  char text[240];
  std::snprintf(text, sizeof text, "Placed base %08X in room %s too, from %s (%.2fm from origin): it lights this room and the one that has it",
                serial, room.id.c_str(), from.c_str(), worldFromBase.translation().norm());
  Log(text);
  ++revision_;
  dirty_ = true;
  if (&room == Active()) room.updated = Now();
}

bool RoomMap::MayBeGuest(const Room& room, uint32_t serial) const {
  const auto claimsAnother = [&](const Room& owner) {
    return std::ranges::any_of(owner.bases | std::views::keys,
                               [&](uint32_t other) { return other != serial && Claims(owner, other) && !Places(room, other); });
  };
  auto claiming = rooms_ | std::views::filter([&](const Room& owner) { return &owner != &room && !SamePlace(room, owner) && Claims(owner, serial); });
  return !claiming.empty() && std::ranges::all_of(claiming, claimsAnother);
}

// Every decoded OOTX frame carries the base's gravity direction (lhbs refreshes it in
// the frame; stock only at power-up). Turned by more than kBumpRad, twice running (two
// frames, or two devices decoding one): knocked. Against the gravity saved with the room map
// (kBumpSavedRad) the first live frame is enough: the saved reading is a settled one.
void RoomMap::CheckAccel(uint32_t serial, const BaseDynamicState& dynamic, const Eigen::Vector3d* saved) {
  const Eigen::Vector3d up(dynamic.accelDir[0], dynamic.accelDir[1], dynamic.accelDir[2]);
  if (dynamic.cached || up.norm() < 0.5) return;  // a recalled frame: an earlier session's gravity
  AccelTrack& a = accel_[serial];
  const Eigen::Vector3d u = up.normalized();
  auto deg = [](double rad) { return rad * kDegreesPerRadian; };
  if (!a.has) {
    a.ref = saved ? *saved : u;
    a.has = true;
    a.fromSaved = saved != nullptr;
    if (!saved) return;
  }
  const double angle = std::acos(std::clamp(a.ref.dot(u), -1.0, 1.0));
  if (angle <= (a.fromSaved ? kBumpSavedRad : kBumpRad)) {
    if (a.fromSaved) {   // this session's own reference from here on
      // Between kBumpRad and kBumpSavedRad a base woken cold and one moved a little look the same (a 2.0
      // base moved 35 mm turned 1.4 deg, and nothing else caught it). Not relearned for it: loosened, so
      // the room solver follows it if it moved, and its saved level is kept for the next session.
      if (angle > kBumpRad) {
        char text[200];
        std::snprintf(text, sizeof text, "Base %08X: level %.1f deg off the saved one (woken cold, or moved a little): loosened",
                      serial, deg(angle));
        Log(text);
        if (Room* room = ActiveRoom()) {
          auto found = room->bases.find(serial);
          if (found != room->bases.end() && !found->second.origin) Loosen(found->second);
        }
      } else {
        keptGravity_.erase(serial);   // where it was saved: this session's reading goes with the room
      }
      a.ref = u;
      a.fromSaved = false;
    }
    a.strikes = 0;
    a.ref = (0.9 * a.ref + 0.1 * u).normalized();  // follows a slow (thermal) drift
    return;
  }
  const bool sinceSaved = a.fromSaved;
  if (!sinceSaved && ++a.strikes < 2) return;
  a.ref = u;
  a.fromSaved = false;
  a.strikes = 0;
  char text[160];
  if (sinceSaved) {
    turnedSinceSaved_[serial] = deg(angle);
    std::snprintf(text, sizeof text, "Base %08X turned %.1f deg since the room map was saved", serial, deg(angle));
    Log(text);
    RelearnTurned();
    return;
  }
  std::snprintf(text, sizeof text, "its accelerometer turned %.1f deg", deg(angle));
  Bump(serial, text);
}

void RoomMap::Refine(uint32_t serial, const std::string& why) {
  Room* room = ActiveRoom();
  if (!room || frozen_) return;
  auto found = room->bases.find(serial);
  if (found == room->bases.end() || found->second.origin || found->second.relearn) return;
  Loosen(found->second);
  char text[200];
  std::snprintf(text, sizeof text, "Base %08X not placed well yet (%s): refining it", serial, why.c_str());
  Log(text);
}

void RoomMap::Bump(uint32_t serial, const std::string& why, bool keyframesHold) {
  Room* room = ActiveRoom();
  if (!room || frozen_) return;
  auto found = room->bases.find(serial);
  if (found == room->bases.end()) return;
  if (!keyframesHold) ++bumps_;  // a solve already running was made from keyframes before this
  RoomBase& b = found->second;
  if (b.origin) {
    if (!OriginGauge()) { Log("Origin base " + Hex(serial) + " knocked (" + why + "), but no other placed base to relearn it against"); return; }
    if (originRelearn_) return;
    originRelearn_ = true;
    char text[200];
    std::snprintf(text, sizeof text, "Origin base %08X knocked (%s): relearning its place against base %08X", serial,
                  why.c_str(), OriginGauge());
    Log(text);
  } else {
    if (b.relearn) return;
    b.relearn = true;
    b.positionVariance = std::max(b.positionVariance, 3 * 0.05 * 0.05);
    b.rotationVariance = std::max(b.rotationVariance, 3 * 0.03 * 0.03);
    b.observations = 0;
    b.inconsistent = 0;
    b.farSolves = 0;
    b.tiltedSolves = 0;
    solvedTarget_.erase(serial);
    char text[200];
    std::snprintf(text, sizeof text, "Base %08X knocked (%s): relearning its pose", serial, why.c_str());
    Log(text);
  }
  if (!keyframesHold) relearned_.push_back(serial);  // keyframes from before the knock are stale
  Changed();
}

uint32_t RoomMap::OriginGauge() const {
  const Room* room = Active();
  return room ? Gauge(*room) : 0;
}

uint32_t RoomMap::Gauge(const Room& room) const {
  uint32_t best = 0;
  double bestVariance = 1e300;
  for (const auto& [serial, b] : room.bases)
    if (!b.origin && !b.guest && b.solved && !b.relearn && !TurnedSinceSaved(b) && b.positionVariance < bestVariance) { best = serial; bestVariance = b.positionVariance; }
  return best;
}

void RoomMap::ApplyOriginSolved(const Eigen::Isometry3d& pose, double pv, int keyframes) {
  Room* room = ActiveRoom();
  if (!room || !originRelearn_ || !pose.matrix().allFinite() || pv >= kRelearnVariance) return;
  for (auto& [serial, b] : room->bases) {
    if (!b.origin) continue;
    const double dp = (b.worldFromBase.translation() - pose.translation()).norm();
    const double dr = Eigen::AngleAxisd(b.worldFromBase.rotation().transpose() * pose.rotation()).angle();
    char text[200];
    std::snprintf(text, sizeof text, "Room solver: origin base %08X re-placed after a bump: %.1f mm, %.2f deg (%d keyframes, sigma %.1f mm)",
                  serial, dp * 1000, dr * kDegreesPerRadian, keyframes, std::sqrt(pv / 3) * 1000);
    Log(text);
    b.worldFromBase = pose;
    b.placedThisSession = true;
    keptGravity_.erase(serial);
    originRelearn_ = false;
    ++originEpoch_;
    ++b.epoch;
    Changed();
    return;
  }
}

void RoomMap::ApplySolved(uint32_t serial, const Eigen::Isometry3d& pose, double pv, double rv, int keyframes,
                          double rms, int fresh, int devices, double span, int linkedDevices, int linkedSeconds) {
  constexpr int kMaxEvidence = 100000;
  // 1 mm per axis: what model errors leave, and what keeps a settled room following a
  // base that really shifted a little (a 1 cm shift is half taken in a few minutes).
  constexpr double kFloorVariance = 3 * 0.001 * 0.001;
  Room* room = ActiveRoom();
  if (!room || !pose.matrix().allFinite() || frozen_ || keyframes <= 0 || Conflicted(serial)) return;
  auto found = room->bases.find(serial);
  if (found != room->bases.end() && found->second.origin) return;
  if (fresh < 0) fresh = keyframes;
  char text[220];
  bool place = false;
  // A base is first placed from at least this many keyframes. From one (taken mid-swing
  // in a new room) it was 1.3 m off, devices took it from the map and flew off, and it
  // was moved 1.4 m and 25 deg a few seconds later. Learning a room from scratch,
  // fastmotionindex's jumps > 5 cm 92 -> 28, spin-01's 258 -> 49 (12; 5-10 also helped);
  // vrchat-01 and ms4-01 unchanged.
  if (found == room->bases.end() && keyframes < kMinLocateKeyframes) return;
  // One the room has stopped trusting (relearning, or called off by a device) is placed as anew, from as many: a
  // solve from one keyframe (rms 621 urad) made a station called off by 10 cm learned at once, every device then
  // taking its light.
  if (found != room->bases.end() && !found->second.origin && (found->second.relearn || found->second.positionVariance >= 0.01) &&
      keyframes < kMinLocateKeyframes)
    return;
  const bool provisional = found != room->bases.end() && found->second.provisional;
  const bool placed = found != room->bases.end() && Places(*room, serial) && !provisional;
  // Seen with none but stations another room claims too, it would be chained in from that room.
  if (!placed && linkedDevices == 0 &&
      std::ranges::any_of(room->bases | std::views::keys, [&](uint32_t other) { return Places(*room, other) && ClaimedElsewhere(other); }))
    return;
  // A station another room has joins this one too once seen with this room's stations for a minute, from more than
  // one device: one that sees into both rooms. Walking through the doorway a few times isn't that (live: the next
  // room's three stations joined from 196 keyframes, 0.7 deg and 10-30 cm off). Until then it is a guest here, after
  // a few seconds of that: with no place for it, a device it alone lit had none either (live: a headset, 27 s).
  constexpr int kSharedSeconds = 60;
  const bool together = linkedDevices >= 2 && linkedSeconds >= kSharedSeconds;
  if (!placed && (!together || provisional) && ClaimedElsewhere(serial)) {
    constexpr double kGuestVariance = 3 * 0.025 * 0.025;
    if (keyframes < kGuestKeyframes || linkedDevices < 2 || linkedSeconds < kGuestSeconds || pv >= kGuestVariance ||
        !LevelWithItsAccelerometer(serial, pose) || !MayBeGuest(*room, serial))
      return;
    AddGuest(*room, serial, pose, std::max(pv, kFloorVariance), std::max(rv, 1e-9), keyframes,
             std::to_string(keyframes) + " keyframes of " + std::to_string(linkedDevices) + " devices");
    room->bases.at(serial).solved = true;
    return;
  }
  if (placed && together && found->second.guest) {
    found->second.guest = false;
    Log("Base " + Hex(serial) + " is one of room " + room->id + "'s own too: seen with its stations for a minute");
    Changed();
  }
  if (found != room->bases.end() && !placed) {
    if (keyframes < kMinLocateKeyframes) return;
    RoomBase& b = found->second;
    std::snprintf(text, sizeof text, "Base %08X, turned in room %s, re-placed by the room solver: %.2f deg (%d keyframes, rms %.0f urad)", serial,
                  room->id.c_str(), Eigen::AngleAxisd(b.worldFromBase.rotation().transpose() * pose.rotation()).angle() * kDegreesPerRadian,
                  keyframes, rms * 1e6);
    Log(text);
    b.worldFromBase = pose;
    b.placedThisSession = true;
    solvedTarget_.erase(serial);
    b.positionVariance = std::max(pv, kFloorVariance);
    b.rotationVariance = std::max(rv, 1e-9);
    b.observations = keyframes;
    b.storedObservations = 0;
    b.solved = true;
    b.farSolves = 0;
    b.inconsistent = 0;
    keptGravity_.erase(serial);
    ++b.epoch;
    Changed();
    return;
  }
  if (found == room->bases.end()) {
    RoomBase base;
    base.serial = serial;
    if (seenResetCount_.count(serial)) base.resetCount = seenResetCount_[serial];
    found = room->bases.emplace(serial, base).first;
    std::snprintf(text, sizeof text, "Located base %08X by the room solver (%.2fm from origin, %d keyframes, rms %.0f urad)",
                  serial, pose.translation().norm(), keyframes, rms * 1e6);
    Log(text);
    place = true;
  }
  auto& b = found->second;
  const Eigen::Isometry3d now = solvedTarget_.count(serial) ? solvedTarget_[serial] : b.worldFromBase;
  const double dp = (now.translation() - pose.translation()).norm();
  const double dr = Eigen::AngleAxisd(now.rotation().transpose() * pose.rotation()).angle();
  // Locked (placed well: 100+ keyframes, under 20 mm) used to be frozen: one locked at 19 mm
  // stayed 2 cm off for good. It keeps its lock (no device can relearn it, a move is the
  // session's to find: Session::LightMovedLockedBase), and still takes the refinement below
  // from solves that agree with it, at half the weight and only from more than one device's
  // view (or plenty of keyframes): a well-placed one barely moves, a loosely locked one
  // settles toward where the room's light puts it, over this session and the next.
  const bool locked = Locked(b);
  if (locked && (fresh == 0 || (devices < 2 && keyframes < 80) || FarOff(serial, pose, pv, rv))) return;
  if (!locked) {
  if (place) {
    b.worldFromBase = pose;
    b.placedThisSession = true;
    solvedTarget_.erase(serial);
    b.positionVariance = std::max(pv, kFloorVariance);
    b.rotationVariance = std::max(rv, 1e-9);
    b.observations = keyframes;
    b.solved = true;
    b.farSolves = 0;
    Changed();
    return;
  }
  if (!b.solved) {
    // An imported or filter-observed pose the solver hasn't confirmed: 20 cm uncertain
    // (SteamVR's own variance claims far less; its room was 7-19 cm off), so the first
    // solves take over (at 1-5 cm, vrchat-01's imported 7 cm error lingered for
    // minutes, devices rejecting a fifth of that base's light).
    b.positionVariance = std::max(b.positionVariance, 3 * 0.2 * 0.2);
    b.rotationVariance = std::max(b.rotationVariance, 3 * 0.05 * 0.05);
    b.observations = std::min(b.observations, 30);
    b.solved = true;
    Changed();
  }
  // Stations relearned together can be tied to the rest of the room by each other alone, and a solve then turns
  // them as one. Their accelerometers don't turn with them.
  const auto tilt = b.relearn ? TiltOffAccelerometer(serial, pose) : std::nullopt;
  if (tilt && *tilt > kStaleRad &&
      std::ranges::any_of(room->bases, [&](const auto& other) { return other.first != serial && other.second.relearn; })) {
    if (b.tiltedSolves++ == 0) {
      std::snprintf(text, sizeof text, "Room solver: base %08X %.1f deg off its accelerometer, another relearned with it: not placed there",
                    serial, *tilt * kDegreesPerRadian);
      Log(text);
    }
    return;
  }
  b.tiltedSolves = 0;
  // Bumped: the first confident solve from fresh keyframes is the base's new place.
  // From enough of the room to stand on: live, re-places from 1-8 keyframes locked
  // again at once and the next knock followed.
  if (b.relearn && pv < kRelearnVariance && keyframes >= 40 && (devices >= 2 || keyframes >= 80)) {
    std::snprintf(text, sizeof text, "Room solver: base %08X re-placed after a bump: %.1f mm, %.2f deg (%d keyframes, sigma %.1f mm)",
                  serial, dp * 1000, dr * kDegreesPerRadian, keyframes, std::sqrt(pv / 3) * 1000);
    Log(text);
    b.worldFromBase = pose;
    b.placedThisSession = true;
    solvedTarget_.erase(serial);
    b.positionVariance = std::max(pv, kFloorVariance);
    b.rotationVariance = std::max(rv, 1e-9);
    b.observations = keyframes;
    b.storedObservations = 0;  // earlier sessions' evidence is for the old place: lock again on new solves only
    b.farSolves = 0;
    b.relearn = false;
    keptGravity_.erase(serial);  // learned where it is now: its gravity now goes with it
    ++b.epoch;
    Changed();
    return;
  }
  // Moved? Far outside what both the room and this solve allow, in place or in turn
  // (a knocked base mostly turns on its mount: 1 deg is 9 cm at 5 m).
  if (FarOff(serial, pose, pv, rv)) {
    if (++b.farSolves < 3) return;
    // A knock (20 cm, 3 deg) is taken at once: light against the old place is wrong.
    // Less (an imported room's error, a slow drift) glides there, as every other solve:
    // a step moves every device on this base at once (live: a 10 cm head shift).
    const bool knock = dp > 0.20 || dr > 0.0523599;
    std::snprintf(text, sizeof text, "Room solver: base %08X moved by %.1f mm, %.2f deg (%d keyframes, rms %.0f urad, sigma %.1f mm)%s",
                  serial, dp * 1000, dr * kDegreesPerRadian, keyframes, rms * 1e6, std::sqrt(pv / 3) * 1000,
                  knock ? "" : "; gliding there");
    Log(text);
    keptGravity_.erase(serial);
    if (knock) {
      b.worldFromBase = pose;
      b.placedThisSession = true;
      solvedTarget_.erase(serial);
    } else {
      solvedTarget_[serial] = pose;
    }
    b.positionVariance = std::max(pv, kFloorVariance);
    b.rotationVariance = std::max(rv, 1e-9);
    b.observations = keyframes;
    b.storedObservations = 0;  // earlier sessions' evidence is for the old place, as after a bump
    b.farSolves = 0;
    ++b.epoch;
    relearned_.push_back(serial);  // keyframes from before the move are stale
    Changed();
    return;
  }
  b.farSolves = 0;
  }  // !locked
  if (fresh <= 0) return;
  // Information-weighted: the fresh share of this window is new evidence, worth
  // fresh / keyframes of the window's information; the room's own is its variance's.
  // An early solve from a few keyframes (sigma 2 cm) moves a settled room hardly at all.
  const double roomInfo = 1.0 / std::max(b.positionVariance, kFloorVariance);
  const double newInfo = (locked ? 0.5 : 1.0) * double(std::min(fresh, keyframes)) / double(keyframes) / std::max(pv, 1e-12);
  const double gain = newInfo / (roomInfo + newInfo);
  Eigen::Isometry3d target = now;
  target.translation() += gain * (pose.translation() - now.translation());
  const Eigen::AngleAxisd turn(pose.rotation() * now.rotation().transpose());
  target.linear() = Eigen::AngleAxisd(gain * turn.angle(), turn.axis()).toRotationMatrix() * now.rotation();
  b.observations = std::min(b.observations + fresh, kMaxEvidence);
  b.positionVariance = std::max(1.0 / (roomInfo + newInfo), kFloorVariance);
  b.rotationVariance = std::max(b.rotationVariance * (1 - gain), 1e-9);
  if (gain * dp < 0.0002 && gain * dr < 0.0001) {  // too small to glide: kept for the next one
    Changed();
    return;
  }
  // Refinements glide in (Advance) so devices tracking from this base never see a step.
  solvedTarget_[serial] = target;
  Changed();
  if (gain * dp > 0.01) {
    std::snprintf(text, sizeof text, "Room solver: base %08X refined by %.1f mm (%d keyframes, %d new, sigma %.1f mm)",
                  serial, gain * dp * 1000, keyframes, fresh, std::sqrt(b.positionVariance / 3) * 1000);
    Log(text);
  }
}

// The origin's tilt from a device's filter (its IMU's gravity against the base). The
// first estimate of a session levels the room at once (during acquisition). Later,
// better estimates only move the target: the room turns toward it at kLevelSlew, so a
// correction is never a step. A 1 deg step of the whole room moves a hand 5 m from
// the origin by 9 cm in one frame; the live session did that mid-game.
void RoomMap::Advance(double time) {
  constexpr double kMetersPerSecond = 0.02, kRadiansPerSecond = 0.5 * kRadiansPerDegree;
  const double dt = std::isfinite(time - advanceTime_) ? std::clamp(time - advanceTime_, 0.0, 0.1) : 0.0;  // first call: NaN
  advanceTime_ = time;
  Room* room = ActiveRoom();
  if (!room || dt <= 0) return;
  for (auto it = solvedTarget_.begin(); it != solvedTarget_.end();) {
    auto found = room->bases.find(it->first);
    if (found == room->bases.end() || found->second.origin) { it = solvedTarget_.erase(it); continue; }
    Eigen::Isometry3d& pose = found->second.worldFromBase;
    const Eigen::Vector3d dp = it->second.translation() - pose.translation();
    const Eigen::AngleAxisd dr(it->second.rotation() * pose.rotation().transpose());
    const double kp = dp.norm() > 0 ? std::min(1.0, kMetersPerSecond * dt / dp.norm()) : 1.0;
    const double kr = dr.angle() > 0 ? std::min(1.0, kRadiansPerSecond * dt / dr.angle()) : 1.0;
    pose.translation() += kp * dp;
    pose.linear() = Eigen::AngleAxisd(kr * dr.angle(), dr.axis()).toRotationMatrix() * pose.rotation();
    Changed();
    if (kp >= 1 && kr >= 1) it = solvedTarget_.erase(it); else ++it;
  }
}

// The tilt variance the devices' filters give is no guide: in replays it said 0.04-0.15 deg while
// the next estimate differed by 0.4-2.8 deg. Settled: no new level for kQuiet seconds, and none
// still gliding in. A stored room that isn't re-levelled when it loads is settled at once.
bool RoomMap::LevelSettled() const {
  constexpr double kApplied = 0.05 * kRadiansPerDegree;
  const Room* room = Active();
  if (!room) return false;
  for (const auto& [serial, b] : room->bases) {
    if (!b.origin) continue;
    if (b.levelSamples < kSettledSamples) return false;
    return !levelTarget_ || Eigen::AngleAxisd(*levelTarget_ * b.worldFromBase.rotation().transpose()).angle() < kApplied;
  }
  return false;
}

bool RoomMap::RefineOriginTilt(uint32_t serial, const std::array<double, 2>& tilt, double tiltVariance, double time, bool moving,
                               const std::string& device) {
  constexpr double kLevelSlew = 0.05 * kRadiansPerDegree, kFirstLevelSlew = 2.0 * kRadiansPerDegree;  // rad/s
  Room* room = ActiveRoom();
  if (!room || frozen_ || Conflicted(serial) || !Claims(*room, serial)) return false;
  const RoomBase& from = room->bases.at(serial);
  const auto originEntry = std::ranges::find_if(room->bases, [](const auto& entry) { return entry.second.origin; });
  if (originEntry == room->bases.end()) return false;
  RoomBase& origin = originEntry->second;
  // Another station's tilt tells the origin's only through its place in the room, which has to be sure.
  if (!from.origin && (Settling(*room, from) || !Locked(from))) return false;
  const Eigen::Matrix3d originFromBase = origin.worldFromBase.rotation().transpose() * from.worldFromBase.rotation();
  // The room's level is the average of the devices' estimates of the origin's tilt, over time and over
  // devices, not the surest one. A device's estimate wanders 1.5-4 deg within a session (its accelerometer's
  // error shows in it differently as it's held one way or another) while the devices' averages agree to about
  // 0.5 deg; the claimed variance is no guide (0.04-0.15 deg claimed). Taking the surest estimate re-levelled
  // rooms by 1-4.5 deg, somewhere else every session, and a stored room by 0.9 deg two minutes in: the floor
  // tilted. One estimate is taken every kSampleEvery, from whichever device is tracking from the origin, and
  // moves the level by 1/n of the way to it (n capped at kMaxSamples, so a level that was wrong still follows,
  // slowly). The first replaces the level the origin's own accelerometer gave. The count is kept with the room.
  constexpr double kSampleEvery = 2, kUnconverged = 1.0 * 1.0 * 3.046174197867086e-4;   // (1 deg)^2
  // The origin's variance as the room solver and the filters' recorded tilt see it: (0.25 deg)^2 after the first
  // estimate, as a device's first level was given before, and smaller with more.
  constexpr double kSampleVariance = 0.25 * 0.25 * 3.046174197867086e-4;
  constexpr int kMaxSamples = 200;
  constexpr double kNewLevel = 0.2 * kRadiansPerDegree;
  // Far from the level, an estimate is wrong, whatever it claims: in fast swings and spins estimates 15-25
  // deg off passed as converged, and even at 1/31 weight each tilted a stored room by 0.5-0.8 deg. Devices
  // that are fine disagree by 2-3 deg at most; a level from the origin's accelerometer alone can be 4-5 deg
  // off, so a level still being learned takes more.
  constexpr double kOutlierSettled = 3.0 * kRadiansPerDegree, kOutlierLearning = 8.0 * kRadiansPerDegree;
  const Eigen::Vector3d upNow = origin.worldFromBase.rotation().transpose() * Eigen::Vector3d::UnitY();
  const Eigen::Vector3d upEstimate = originFromBase * Leveling(tilt[0], tilt[1], 0).transpose() * Eigen::Vector3d::UnitY();
  const double off = std::acos(std::clamp((levelUp_ ? *levelUp_ : upNow).dot(upEstimate), -1.0, 1.0));
  const bool outlier = off > (origin.levelSamples >= kSettledSamples ? kOutlierSettled : kOutlierLearning) &&
                       origin.levelSamples > 0;   // (the first device level replaces the accelerometer's, whatever it is)
  // A device lying still can't tell its accelerometer's error from the origin's tilt: a tracker on a bed was
  // 1.7 deg off the moving devices, and one put down elsewhere 3 and 8 deg off through two other stations. It
  // levels a room no moving device has and no device in use is in (a single tracker used to calibrate another
  // headset), counts for nothing there, and is replaced by the first moving one: counted, its estimates settled
  // the level where it lay and kept every moving device's out as an outlier.
  const bool usable = tiltVariance < kUnconverged && !outlier;
  if (usable && moving) {
    if (!(advanceTime_ - inUseLevelAt_ < kInUseLevelFor)) levelOffers_.clear();
    inUseLevelAt_ = advanceTime_;
  }
  const bool movingLevels = advanceTime_ - inUseLevelAt_ < kInUseLevelFor;
  const bool offered = usable && (moving || (!movingLevels && origin.levelSamples == 0 && Votes(*room, nullptr, HostNow()) == 0));
  // The first level waits for the other devices' offers, to have something to compare.
  if (offered && origin.levelSamples == 0 && levelOffers_.empty()) levelSampleAt_ = advanceTime_;
  if (offered) levelOffers_.insert_or_assign(device, LevelOffer{upEstimate, advanceTime_});
  if (offered && !(advanceTime_ - levelSampleAt_ < kSampleEvery)) {
    levelSampleAt_ = advanceTime_;
    // A device can hold a wrong estimate as converged: the one nearest the other devices' is taken and, of two,
    // the one nearer the level.
    std::erase_if(levelOffers_, [&](const auto& offer) { return offer.first != device && !(advanceTime_ - offer.second.at < kSampleEvery); });
    const auto apart = [](const Eigen::Vector3d& a, const Eigen::Vector3d& b) { return std::acos(std::clamp(a.dot(b), -1.0, 1.0)); };
    const Eigen::Vector3d level = levelUp_ ? *levelUp_ : upNow;
    const Eigen::Vector3d upMiddle = std::ranges::min_element(levelOffers_, {}, [&](const auto& offer) {
      const double fromOthers = std::transform_reduce(levelOffers_.begin(), levelOffers_.end(), 0.0, std::plus{}, [&](const auto& other) {
        return other.first == offer.first ? 0.0 : apart(offer.second.up, other.second.up);
      });
      return std::pair(fromOthers, apart(offer.second.up, level));
    })->second.up;
    levelOffers_.clear();
    const int n = moving ? std::min(origin.levelSamples + 1, kMaxSamples) : 0;
    // Averaged as the world's up seen from the origin (its base frame): only the tilt. A whole rotation
    // averaged toward the estimate's (heading 0) turned a stored room's heading too, ~1 deg a sample.
    const Eigen::Matrix3d now = origin.worldFromBase.rotation();
    if (origin.levelSamples == 0) {
      levelUp_ = upMiddle;
    } else {
      if (!levelUp_) levelUp_ = Eigen::Vector3d(now.transpose() * Eigen::Vector3d::UnitY());   // a stored level
      levelUp_ = (*levelUp_ + (upMiddle - *levelUp_) / double(n)).normalized();
    }
    // The least turn of the room that makes that direction the world's up (its heading stays).
    const Eigen::Matrix3d next = Eigen::Quaterniond::FromTwoVectors(now * *levelUp_, Eigen::Vector3d::UnitY()).toRotationMatrix() * now;
    // The variance only while the level is learned: the filters take it as the recorded tilt's, and a settled
    // room's changing with every sample changed tracking in replays though the level moved 0.001 deg.
    if (origin.levelSamples < kSettledSamples) origin.rotationVariance = std::max(kSampleVariance / std::max(n, 1), 1e-7);
    origin.levelSamples = n;
    if (n == 1) levelled_ = false;
    const double moved = levelTarget_ ? Eigen::AngleAxisd(next * levelTarget_->transpose()).angle()
                                      : Eigen::AngleAxisd(next * origin.worldFromBase.rotation().transpose()).angle();
    // Under kApplyMin from the room's level, nothing to turn: the average goes on in levelUp_, and the bases
    // aren't touched (turning them by thousandths of a degree changed tracking in replays).
    constexpr double kApplyMin = 0.05 * kRadiansPerDegree;
    if (levelTarget_ || moved >= kApplyMin || (moving && n < kSettledSamples)) levelTarget_ = next;
    if (moved > kNewLevel) {
      levelTargetAt_ = advanceTime_;
      char text[200];
      std::snprintf(text, sizeof text, "Re-levelling room %s from %08X tilt by %.2f deg (%s)%s", room->id.c_str(), serial,
                    moved * kDegreesPerRadian, n ? (std::to_string(n) + " estimates").c_str() : "a device lying still",
                    levelled_ ? " (gradually)" : "");
      Log(text);
    }
  }
  if (!levelTarget_) return false;
  const Eigen::Matrix3d full = *levelTarget_ * origin.worldFromBase.rotation().transpose();
  const Eigen::AngleAxisd aa(full);
  const double dt = std::isfinite(time - levelTime_) ? std::clamp(time - levelTime_, 0.0, 0.1) : 0.0;  // first call: NaN
  levelTime_ = time;
  if (aa.angle() < 1e-7) { levelled_ = true; return false; }
  // The first level of a session goes quickly (it is usually seconds into
  // acquisition), but still never as one step.
  const double step = std::min(aa.angle(), (levelled_ ? kLevelSlew : kFirstLevelSlew) * dt);
  if (step <= 0) return false;
  const Eigen::Matrix3d delta = Eigen::AngleAxisd(step, aa.axis()).toRotationMatrix();
  for (auto& [s, b] : room->bases) {
    b.worldFromBase.linear() = delta * b.worldFromBase.rotation();
    b.worldFromBase.translation() = delta * b.worldFromBase.translation();
  }
  // Glide targets turn with the room: left behind, the next solve (in the turned room)
  // differed from them by the turn (8 cm at 5 m for 2.5 deg) and was taken for a move.
  for (auto& [s, target] : solvedTarget_) {
    target.linear() = delta * target.rotation();
    target.translation() = delta * target.translation();
  }
  if (step == aa.angle()) levelled_ = true;
  Changed();
  return true;
}

void RoomMap::ResetActive() {
  if (Room* room = ActiveRoom()) {
    room->bases.clear();
    Log("Room " + room->id + " reset; relearning base stations");
    Changed();
  }
}

void RoomMap::ForgetAll() {
  rooms_.clear();
  ForgetSession();
  Log("Room map forgotten; learning a new room");
  ++revision_;
  dirty_ = true;
}

bool RoomMap::ForgetRoomInUse() {
  const Room* inUse = Active();
  if (!inUse) return false;
  const std::string id = inUse->id;
  const auto own = [](const auto& entry) { return !entry.second.guest; };
  auto inUseBases = inUse->bases | std::views::filter(own) | std::views::keys;
  const std::set<uint32_t> bases(inUseBases.begin(), inUseBases.end());
  // One base in common is a station seen through a doorway; two place the same stations again.
  const auto samePlace = [&](const Room& room) {
    return room.id == id ||
           std::ranges::count_if(room.bases | std::views::filter(own) | std::views::keys, [&](uint32_t serial) { return bases.contains(serial); }) >= 2;
  };
  const size_t forgotten = std::erase_if(rooms_, samePlace);
  ForgetSession();
  Log("Room " + id + " forgotten" + (forgotten > 1 ? " with " + std::to_string(forgotten - 1) + " other room(s) of the same place" : "") +
      "; relearning its base stations");
  ++revision_;
  dirty_ = true;
  return true;
}

void RoomMap::ForgetSession() {
  active_ = -1;
  seenResetCount_.clear();
  lastSeen_.clear();
  lastLight_.clear();
  deviceLight_.clear();
  lightChoiceAt_.clear();
  lastObservation_.clear();
  joinViews_.clear();
  relearned_.clear();
  ResetLevel();
  advanceTime_ = std::numeric_limits<double>::quiet_NaN();
  accel_.clear();
  keptGravity_.clear();
  savedUp_.clear();
  turnedSinceSaved_.clear();
  ++originEpoch_;
}

std::vector<std::string> RoomMap::TakeLogs() {
  std::vector<std::string> out;
  out.swap(logs_);
  return out;
}

}  // namespace lh::runtime

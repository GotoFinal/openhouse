#include "raw_alignment.hpp"

#include "platform/platform.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace lh::openvr {
bool RawAlignment::Load(const std::string& path, std::string* error) {
  std::ifstream f(lh::platform::FsPath(path));
  if (!f) { if (error) *error = "cannot open reference room " + path; return false; }
  std::ostringstream text; text << f.rdbuf();
  return LoadText(text.str(), error);
}
bool RawAlignment::LoadText(const std::string& lighthousedb, std::string* error) {
  reference_ = {};
  // SteamVR's poses as they are: never re-levelled, and no base left out for being off its accelerometer.
  reference_.SetFrozen(true);
  anchor_ = 0; roomId_.clear(); rawFromWorld_.setIdentity();
  levelDecided_ = false; levelFix_.setIdentity(); decided_.clear();
  levelRoom_ = {}; levelPendingUp_.setZero(); levelConfirmAt_ = -1; levelNow_ = false;
  trimDecided_ = false; trimDegrees_ = 0; trimTime_ = firstTime_ = -1;
  trimTarget_.setIdentity(); trim_.setIdentity(); trimRoom_ = {};
  return reference_.ImportSteamDatabase(lighthousedb, error);
}
bool RawAlignment::Update(const SessionSnapshot& snapshot) {
  // Another room without the anchor: a new one at once, not a frame of no alignment first.
  if (anchor_ && std::ranges::none_of(snapshot.bases, [&](const auto& b) { return b.id == anchor_ && b.known; })) anchor_ = 0;
  // Select the reference universe using observed base IDs, not a made-up room ID.
  if (!anchor_) {
    for (bool originOnly : {true, false}) {
      for (const auto& b : snapshot.bases) {
        if (!b.known || (originOnly && !b.origin)) continue;
        auto known = reference_.KnownConfigs().find(b.id);
        if (known == reference_.KnownConfigs().end()) continue;
        reference_.OnBaseSeen(known->second.first, known->second.second);
        if (reference_.Base(b.id)) { anchor_ = b.id; break; }
      }
      if (anchor_) break;
    }
  }
  for (const auto& b : snapshot.bases) {
    if (b.id != anchor_ || !b.known) continue;
    const auto* ref = reference_.Base(anchor_);
    if (!ref) continue;
    const auto& p = b.worldFromBase;
    Eigen::Isometry3d worldFromBase = Eigen::Isometry3d::Identity();
    worldFromBase.linear() = Eigen::Quaterniond(p.orientation[0], p.orientation[1], p.orientation[2], p.orientation[3]).normalized().toRotationMatrix();
    worldFromBase.translation() = Eigen::Vector3d(p.position.data());
    rawFromWorld_ = ref->worldFromBase * worldFromBase.inverse();
    // The host frame is SteamVR's (lighthousedb.json): its yaw and origin, with the anchor
    // where SteamVR has it, whatever our room does inside (our own re-levelling cancels out
    // here). Tools that align SteamVR's lighthouse frame to something else (motoc, Space
    // Calibrator and the like) count on the anchor staying put: some start over when it
    // turns a few degrees. A level that's grossly off (> 5 deg: a base moved since SteamVR
    // last saw it) is corrected at once, about the anchor.
    // A room entered later in the session (another room of the same universe, whose stations were
    // moved since SteamVR saw them) needs its own: once a second look agrees, like a large trim. The
    // trim alone took 23 deg at 0.5 deg/s, only after the new room's level had settled: two minutes
    // of a tilted world.
    const double now = snapshot.hostTime;
    const RoomAnchor key{snapshot.roomId, anchor_};
    if (const auto known = decided_.find(key); known != decided_.end()) {
      if (levelRoom_ != key) {
        levelFix_ = known->second.levelFix;
        levelRoom_ = key;
        levelPendingUp_.setZero();
      }
      if (trimRoom_ != key) {
        trimTarget_ = trim_ = known->second.trim;
        trimDegrees_ = known->second.trimDegrees;
        trimDecided_ = known->second.trimDecided;
        trimRoom_ = key;
        firstTime_ = now;
        pendingUp_.setZero();
        confirmAt_ = -1;
      }
    }
    const Eigen::Vector3d upRaw = levelFix_ * rawFromWorld_.rotation() * Eigen::Vector3d::UnitY();
    const double offLevel = std::acos(std::clamp(upRaw.y(), -1.0, 1.0));
    if (!levelDecided_) {
      levelDecided_ = true;
      levelRoom_ = key;
      if (offLevel > kGrossLevelRad)
        levelFix_ = Eigen::Quaterniond::FromTwoVectors(upRaw, Eigen::Vector3d::UnitY()).toRotationMatrix();
    } else if (key != levelRoom_) {
      if (offLevel <= kGrossLevelRad) {
        levelRoom_ = key;
        levelPendingUp_.setZero();
      } else if (now >= levelConfirmAt_) {
        const bool agrees = levelPendingUp_.norm() > 0 &&
                            std::acos(std::clamp(levelPendingUp_.dot(upRaw), -1.0, 1.0)) * kDegreesPerRadian <= kConfirmAgreeDegrees;
        if (agrees) {
          levelFix_ = Eigen::Quaterniond::FromTwoVectors(upRaw, Eigen::Vector3d::UnitY()).toRotationMatrix() * levelFix_;
          levelRoom_ = key;
          levelPendingUp_.setZero();
          levelFixDegrees_ = offLevel * kDegreesPerRadian;
          ++levelFixDecisions_;
          // The trim is decided again against the corrected frame.
          trimDecided_ = false; pendingUp_.setZero(); confirmAt_ = -1;
        } else {
          levelPendingUp_ = upRaw;
          levelConfirmAt_ = now + (snapshot.levelSettled ? kSettledConfirmSeconds : kConfirmSeconds);
        }
      }
    }
    const Eigen::Vector3d at = ref->worldFromBase.translation();
    rawFromWorld_.linear() = levelFix_ * rawFromWorld_.rotation();
    rawFromWorld_.translation() = at + levelFix_ * (rawFromWorld_.translation() - at);
    // The rest of SteamVR's level error, which the stock driver estimated from Valve's
    // accelerometers, maybe years ago: 1.4-1.9 deg in a user's 2021 universe made the view
    // lean one way facing forward and the other way turned around, and no floor tool fixes
    // a tilt. Our room's level comes from the devices' own gravity, so once it has settled
    // (or after kTrimWaitSeconds, whatever it is) the frame is turned to it, gliding in, about
    // SteamVR's origin (the play area's floor: its height there stays), and then held for the
    // session: the same each session within our level's accuracy, never a frame that drifts.
    // A new room (a room reset) has its own level, learned again: the trim decided against the old one
    // no longer holds (after a reset, the old room, imported from this very universe, had needed none, and the
    // universe's own tilt came back for the rest of the session). Decided again once the new level has
    // settled, gliding from where it is.
    if (key != trimRoom_) {
      if (trimRoom_.second) {
        trimDecided_ = false;
        trimFollows_ = true;
        trimTarget_.setIdentity();
        firstTime_ = now;
        pendingUp_.setZero();
        confirmAt_ = -1;
      }
      trimRoom_ = key;
    }
    if (firstTime_ < 0) firstTime_ = now;
    // A large trim is taken only once a second look, kConfirmSeconds later, agrees: after a room reset, one was
    // decided at 16.5 deg while the room itself agreed with the old one to 0.4 deg (and with SteamVR's frame to 2),
    // and the whole world tilted toward it. A real difference is still there 10 s later; a passing one isn't.
    if (levelNow_) {
      levelNow_ = false;
      const Eigen::Vector3d up = rawFromWorld_.rotation() * Eigen::Vector3d::UnitY();
      trimTarget_ = trim_ = Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitY()).toRotationMatrix();
      trimDegrees_ = std::acos(std::clamp(up.y(), -1.0, 1.0)) * kDegreesPerRadian;
      // Before our level settles it's still the origin's accelerometer, a few degrees off: the trim is decided
      // again once it settles, gliding the rest.
      trimDecided_ = snapshot.levelSettled;
      ++trimDecisions_;
      pendingUp_.setZero();
      // Nothing later turns it back: a gross level still waiting for its second look is dropped.
      levelRoom_ = key;
      levelPendingUp_.setZero();
    } else if (!trimDecided_ && (snapshot.levelSettled || now - firstTime_ > kTrimWaitSeconds) && now >= confirmAt_) {
      const Eigen::Vector3d up = rawFromWorld_.rotation() * Eigen::Vector3d::UnitY();
      const double degrees = std::acos(std::clamp(up.y(), -1.0, 1.0)) * kDegreesPerRadian;
      const bool large = degrees > kConfirmAboveDegrees;
      if (large && !(pendingUp_.norm() > 0 && std::acos(std::clamp(pendingUp_.dot(up), -1.0, 1.0)) * kDegreesPerRadian <= kConfirmAgreeDegrees)) {
        pendingUp_ = up;  // look again later
        confirmAt_ = now + kConfirmSeconds;
      } else {
        trimDecided_ = true;
        pendingUp_.setZero();
        trimTarget_ = Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitY()).toRotationMatrix();
        trimDegrees_ = degrees;
        ++trimDecisions_;
      }
    } else if (!trimDecided_ && trimFollows_) {
      const Eigen::Vector3d up = rawFromWorld_.rotation() * Eigen::Vector3d::UnitY();
      if (std::acos(std::clamp(up.y(), -1.0, 1.0)) * kDegreesPerRadian <= kConfirmAboveDegrees)
        trimTarget_ = Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitY()).toRotationMatrix();
    }
    const double dt = trimTime_ < 0 ? 0 : std::clamp(now - trimTime_, 0.0, 0.1);
    trimTime_ = now;
    const Eigen::AngleAxisd left(trimTarget_ * trim_.transpose());
    if (left.angle() > 1e-9)
      trim_ = Eigen::AngleAxisd(std::min(left.angle(), kTrimRad * dt), left.axis()).toRotationMatrix() * trim_;
    rawFromWorld_ = Eigen::Isometry3d(trim_) * rawFromWorld_;
    if (levelRoom_ == key) {
      Decided& d = decided_[key];
      d.levelFix = levelFix_;
      d.trim = trimTarget_;
      d.trimDegrees = trimDegrees_;
      d.trimDecided = trimDecided_;
    }
    roomId_ = reference_.Active()->id;
    return true;
  }
  // Do not apply an alignment to an unrelated room, or to an invalidated anchor.
  anchor_ = 0; roomId_.clear(); rawFromWorld_.setIdentity();
  return false;
}
bool RawAlignment::LevelNow() {
  if (!anchor_) return false;
  levelNow_ = true;
  return true;
}
}

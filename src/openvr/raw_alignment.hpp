#pragma once
#include "lh/session.hpp"
#include "runtime/room_map.hpp"

namespace lh::openvr {
// Keep the host's raw/chaperone frame distinct from our optimizable room frame.
// Align through one shared physical base; never rewrite SteamVR's own universes.
class RawAlignment {
 public:
  bool Load(const std::string& path, std::string* error);
  bool LoadText(const std::string& lighthousedb, std::string* error);  // a lighthousedb.json's text
  bool Update(const SessionSnapshot& snapshot);
  const Eigen::Isometry3d& RawFromWorld() const { return rawFromWorld_; }
  const std::string& RoomId() const { return roomId_; }
  // How far SteamVR's level was off ours (deg), once decided this session; < 0 until then.
  double LevelTrimDegrees() const { return trimDecided_ ? trimDegrees_ : -1; }
  int LevelTrimDecisions() const { return trimDecisions_; }  // one per room this session
  // How far a room entered later in the session was grossly off SteamVR's level (deg), corrected at once;
  // < 0 until one was.
  double LevelFixDegrees() const { return levelFixDecisions_ ? levelFixDegrees_ : -1; }
  int LevelFixDecisions() const { return levelFixDecisions_; }
  // On the next Update, the frame is turned to our room's level at once and held there (openhouse-level).
  // false: no anchor yet.
  bool LevelNow();
 private:
  runtime::RoomMap reference_;
  uint32_t anchor_ = 0;
  Eigen::Isometry3d rawFromWorld_ = Eigen::Isometry3d::Identity();
  std::string roomId_;
  static constexpr double kGrossLevelRad = 5.0 * 0.017453292519943295;
  bool levelDecided_ = false;  // the session's first room (Load)
  std::string levelRoom_;      // the room levelFix_ was last decided in
  Eigen::Vector3d levelPendingUp_ = Eigen::Vector3d::Zero();  // a later room's gross level, waiting for its second look
  double levelConfirmAt_ = -1;
  double levelFixDegrees_ = 0;
  int levelFixDecisions_ = 0;
  bool levelNow_ = false;
  Eigen::Matrix3d levelFix_ = Eigen::Matrix3d::Identity();
  // The rest of the level (under the gross limit), once our room's own level has settled: glided
  // in at kTrimRad per second about SteamVR's origin, then held for the session.
  static constexpr double kTrimRad = 0.5 * 0.017453292519943295, kTrimWaitSeconds = 120;
  bool trimDecided_ = false;
  double trimDegrees_ = 0, trimTime_ = -1, firstTime_ = -1;
  std::string trimRoom_;  // the room the trim was decided against
  int trimDecisions_ = 0;
  static constexpr double kConfirmAboveDegrees = 3.0, kConfirmAgreeDegrees = 0.5, kConfirmSeconds = 10;
  Eigen::Vector3d pendingUp_ = Eigen::Vector3d::Zero();  // a large trim's first look, waiting for its confirmation
  double confirmAt_ = -1;
  Eigen::Matrix3d trimTarget_ = Eigen::Matrix3d::Identity(), trim_ = Eigen::Matrix3d::Identity();
};
}

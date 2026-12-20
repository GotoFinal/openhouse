#pragma once
#include <map>
#include <utility>

#include "lh/angles.hpp"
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
  static constexpr double kGrossLevelRad = 5.0 * kRadiansPerDegree;
  // Each anchor's SteamVR pose is off level in its own way: a SteamVR universe whose two rooms' stations
  // disagreed by 20 deg needs a different level in each.
  using RoomAnchor = std::pair<std::string, uint32_t>;
  struct Decided {
    Eigen::Matrix3d levelFix = Eigen::Matrix3d::Identity(), trim = Eigen::Matrix3d::Identity();
    bool trimDecided = false;
    double trimDegrees = 0;
  };
  std::map<RoomAnchor, Decided> decided_;  // re-entering a room this session: at once, no second look
  bool levelDecided_ = false;  // the session's first room (Load)
  RoomAnchor levelRoom_;       // levelFix_ was last decided for
  Eigen::Vector3d levelPendingUp_ = Eigen::Vector3d::Zero();  // a later room's gross level, waiting for its second look
  double levelConfirmAt_ = -1;
  double levelFixDegrees_ = 0;
  int levelFixDecisions_ = 0;
  bool levelNow_ = false;
  Eigen::Matrix3d levelFix_ = Eigen::Matrix3d::Identity();
  // The rest of the level (under the gross limit), once our room's own level has settled: glided
  // in at kTrimRad per second about SteamVR's origin, then held for the session.
  static constexpr double kTrimRad = 0.5 * kRadiansPerDegree, kTrimWaitSeconds = 120;
  bool trimDecided_ = false;
  // From the first room or anchor change on, a trim not yet decided follows our room's level: the one decided
  // before levelled another frame.
  bool trimFollows_ = false;
  double trimDegrees_ = 0, trimTime_ = -1, firstTime_ = -1;
  RoomAnchor trimRoom_;  // the trim was decided against
  int trimDecisions_ = 0;
  static constexpr double kConfirmAboveDegrees = 3.0, kConfirmAgreeDegrees = 0.5, kConfirmSeconds = 10;
  // A room whose own level has settled (a stored room entered again) takes its second look sooner.
  static constexpr double kSettledConfirmSeconds = 1;
  Eigen::Vector3d pendingUp_ = Eigen::Vector3d::Zero();  // a large trim's first look, waiting for its confirmation
  double confirmAt_ = -1;
  Eigen::Matrix3d trimTarget_ = Eigen::Matrix3d::Identity(), trim_ = Eigen::Matrix3d::Identity();
};
}

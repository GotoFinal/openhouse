// One tracked device on top of the shared room map.
//
// The filter itself is the verified port of CLighthouseDirect (LighthouseDirect).
// What differs from the stock per-device behaviour:
//   * IMU calibration learned in a previous track (states 18..30) is carried into
//     the next one, so a re-acquired device does not recalibrate;
//   * located room bases give the bootstrap its tilt and are added to the filter
//     as known alternate bases as soon as their light is seen;
//   * converged alternate-base estimates are reported back to the room map;
//   * the world pose comes from the room map, so it is valid right after acquiring
//     on any located base.
#pragma once

#include <cstdlib>
#include <algorithm>
#include <array>

#include <Eigen/Geometry>
#include <deque>
#include <functional>
#include <map>
#include <set>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "runtime/covered_imu.hpp"
#include "lh/session.hpp"
#include "room_map.hpp"
#include "room_solver.hpp"
#include "tracking/lighthouse_direct.hpp"
#include "tracking/tracking_source.hpp"

namespace lh::runtime {

struct TrackerOutput {
  TrackingState state = TrackingState::Uninitialized;
  TrackingResult result = TrackingResult::Uninitialized;
  bool valid = false;
  double deviceTime = 0;
  Eigen::Isometry3d worldFromImu = Eigen::Isometry3d::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero(), angularVelocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();  // world, gravity removed (0 if not reported)
  uint32_t primary = 0;
  std::vector<uint32_t> bases;
  std::vector<DevicePose::Coverage> coverage;  // light per base, last 0.5 s
  uint64_t updates = 0;
  Eigen::Vector3d filterPosition = Eigen::Vector3d::Zero();  // world, at filterTime (no prediction)
  double filterTime = 0;
  double holdLeft = 0;  // s left of a covered hold (SetHoldDark), 0 when not held
};

class DeviceTracker {
 public:
  static constexpr double kDefaultSmoothing = 0.06;  // s
  // How long a correction from the light takes to show in the output (glide time
  // constant, s), for position and rotation; 0 shows it at once (less latency in fast
  // motion, more visible steps).
  // Whether the output carries the acceleration (hosts predict with it; settings.json
  // "acceleration").
  void SetReportAcceleration(bool on) { reportAcceleration_ = on; }
  // Disable IMU integration for this device (optical-only tracking for a defective IMU).
  void SetImuDisabled(bool on);
  void SetImpactStops(bool on) { impactStops_ = on; if (filter_) filter_->SetImpactStops(on); }
  void Restart() { ResetFilter(); }   // a fresh filter (bootstraps again from light)
  // Whether the output holds the pose while the device is physically still (on by
  // default). Off for head-mounted displays: a head sitting still passes the stillness
  // test most of the time, so the view froze to the head and caught up 0.1-0.65 deg
  // whenever a small movement released it, every ~0.5-7 s (22.9 s of 30 s frozen).
  void SetHoldStill(bool on) {
    allowHold_ = on;
    if (!on) heldPose_.reset();
  }
  // Whether a covered device (the filter reset after 2 s without light, or on refused light) keeps a valid output, held in
  // place and turned by the gyro with the carried calibration, for up to maxSeconds (opt-in, trackers).
  // With slide, moved by the accelerometer just after a long rest (HoldDarkStep; slideCoveredDevices).
  void SetHoldDark(bool on, double maxSeconds, bool slide = false) {
    holdDark_ = on;
    holdDarkFor_ = maxSeconds;
    slide_ = slide;
    if (!on) EndHoldDark("turned off");
  }
  // The covered hold's start pose and current held pose, or nothing when not held.
  std::optional<std::pair<Eigen::Isometry3d, Eigen::Isometry3d>> CoveredHold() const {
    if (!darkPose_) return std::nullopt;
    return std::make_pair(darkStart_, *darkPose_);
  }
  // The last pose the light gave, while held: a hold starts a while after the light goes, the turn since is the gyro's.
  std::optional<Eigen::Isometry3d> CoveredLastLit() const { return darkPose_ ? lastLit_ : std::nullopt; }
  // Where the accelerometer has it (CoveredImu, from the last lit pose and speed), while held.
  std::optional<Eigen::Vector3d> CoveredImuPosition() const {
    if (!darkPose_ || !coveredImu_) return std::nullopt;
    return coveredImu_->Pose().translation();
  }
  // Moves the held pose (the session's covered-leg estimate); the output and the light-back glide read it.
  // A step over 5 cm, more than real motion makes in one update (a late pickup, a pivot changing), glides.
  void MoveHeld(const Eigen::Vector3d& p) {
    if (!darkPose_) return;
    if ((p - darkPose_->translation()).norm() > 0.05) darkOffset_ -= p - darkPose_->translation();
    slideFrom_.reset();  // one writer of the held position: no slide, nor the accelerometer, while the session moves it
    heldMovedBySession_ = true;
    restLength_ = 0;
    darkPose_->translation() = p;
    output_.worldFromImu.translation() = p + darkOffset_;  // the output holds darkPose_ while covered
  }
  void SetCharging(bool on) { charging_ = on; }
  // Worn or held: clearly moved in the last kInUseFor, or kChargingInUseFor while charging. The room choice goes by
  // these devices' light only: a tracker left in another room lies still there.
  bool InUse() const;
  // Moved since the room's level was last sampled: the level comes from these devices (RoomMap::RefineOriginTilt).
  // A tracker handled for 3 s counted as in use for two minutes, and levelled the room from where it was put down.
  bool Moving() const;
  void SetSmoothing(double position, double rotation) {
    smoothPosition_ = std::max(0.0, position);
    smoothRotation_ = std::max(0.0, rotation);
  }
  // LighthouseDirect::SetMixedLightScatter, kept for every filter this tracker starts.
  void SetMixedLightScatter(double sortedSeconds, double lh1Radians, double wobbleRadians = 0, double wobbleSeconds = 0) {
    mixedScatter_ = {sortedSeconds, lh1Radians, wobbleRadians, wobbleSeconds};
    filter_->SetMixedLightScatter(sortedSeconds, lh1Radians, wobbleRadians, wobbleSeconds);
  }
  // Whether LH1 frames may go into keyframes (runtime::Lh1KeyframesUsable): off while their light may hold
  // 2.0 sweeps this device can't sort.
  void SetLh1Keyframes(bool on) { lh1Keyframes_ = on; }
  // Whether 1.0 frames are checked for 2.0 sweeps that weren't sorted out (runtime::ForeignSweeps): on
  // while 2.0 light is about. ForeignSweepSamples: how many samples that dropped.
  void SetLh1SweepCheck(bool on) { lh1SweepCheck_ = on; }
  uint64_t ForeignSweepSamples() const { return foreignSweepSamples_; }
  // Not stock (runtime/rotor_reference.hpp): a 2.0 rotor's offset at a moment on this device's clock, as
  // the devices in LH2 mode measure it (rad), taken off this device's sorted hits of it; false: none does.
  using RotorOffset = std::function<bool(uint32_t base, double deviceTime, double* radians)>;
  void SetRotorReference(RotorOffset offset) { rotorOffset_ = std::move(offset); }
  // Frames of sorted hits so far, and of those the ones the rotor reference corrected.
  uint64_t SortedFrames() const { return sortedFrames_; }
  uint64_t ReferencedFrames() const { return referencedFrames_; }
  DeviceTracker(std::string id, TrackedObjectModel model, RoomMap* room);

  void OnBaseConfig(const BaseConfig&, const BaseDynamicState&);
  void OnImu(const ImuSample&);
  void OnPulse(const LightPulse&);
  void OnLh2BeamWord(const Lh2BeamWord& w) { source_.OnLh2BeamWord(w); }
  void OnLh2SensorWord(const Lh2SensorWord& w) { source_.OnLh2SensorWord(w); }
  // Runs queued IMU and optical work after the session has processed base identities.
  void Process();

  TrackerOutput Output() const;
  // TDM/disambiguator counters for diagnostics (no effect on tracking).
  const lh::tdm::TdmStats& SourceStats() const { return source_.Stats(); }
  uint64_t FramesHandled() const { return framesHandled_; }
  int BootstrapAttempts() const { return filter_->Info().bootstrapAttempts; }
  int SensorType() const { return model_.sensorType; }
  bool Bootstrapped() const { return filter_->Bootstrapped(); }
  std::vector<std::string> TakeLogs();
  // Keyframes for the room solver collected since the last call.
  std::vector<std::shared_ptr<const Keyframe>> TakeKeyframes();
  // Bases whose light kept contradicting the pose from the primary, each time this device
  // reacquired because of it: {primary, contradicting base} (Session::OnContradiction).
  std::vector<std::pair<uint32_t, uint32_t>> TakeContradictions() {
    std::vector<std::pair<uint32_t, uint32_t>> out;
    out.swap(contradictions_);
    return out;
  }
  std::shared_ptr<const TrackedObjectModel> ImuModel() const { return imuModel_; }
  TrackingSource& Source() { return source_; }

 private:
  friend struct DeviceTrackerTestAccess;  // deterministic health/recovery fault injection
  void ResetFilter();
  // Restarts the filter on base `to`, from the pose it has now carried there by toFromPrimary (and that relation's
  // variances), with the calibration it has or last carried. False when it starts from nothing instead.
  bool HandOver(uint32_t to, const std::optional<Eigen::Isometry3d>& toFromPrimary, double positionVariance, double rotationVariance);
  void HandleFrame(const OpticalFrame& frame);
  void OnAcquired();
  void SyncRoom();
  void CheckHealth();
  TrackerOutput RawOutput() const;
  void TrackStillness(const ImuSample&, double dt);
  void UpdateOutput();
  void CollectKeyframe(const OpticalFrame& frame);
  void DropForeignSweeps(OpticalFrame* frame);
  double Now() const;
  void Log(std::string text) { logs_.push_back(id_ + ": " + text); }
  void StartHoldDark(const char* kind);
  void EndHoldDark(const std::string& why);
  void HoldDarkStep(const ImuSample& sample, double dt, const Eigen::Vector3d& gyro);
  void EndSlide(double now, bool rest);
  Eigen::Vector3d ClampSlide(Eigen::Vector3d p) const;

  std::string id_;
  TrackedObjectModel model_;
  RoomMap* room_;
  TrackingSource source_;
  std::unique_ptr<LighthouseDirect> filter_;
  std::array<double, 4> mixedScatter_{};  // SetMixedLightScatter
  std::map<uint32_t, std::pair<BaseConfig, BaseDynamicState>> bases_;
  std::optional<direct::DirectFilter> carry_;  // calibrated filter from the last track
  // The calibration as of the last calm, well-lit moment (no violent motion, light
  // flowing): what a fly-away falls back on, its own having soaked up the error.
  std::optional<direct::DirectFilter> calm_;
  uint64_t calmUpdates_ = 0;
  std::optional<double> latestImu_;
  uint64_t roomRevision_ = ~uint64_t{0};
  uint64_t altSyncRevision_ = 0;
  uint64_t updatesAtAcquire_ = 0;
  // Acquisitions in a row that started from a carried calibration and lost the light again before
  // converging: the carried calibration may be why (CheckHealth drops it after kCarryStrikes).
  std::vector<std::pair<uint32_t, uint32_t>> contradictions_;
  bool acquiredWithCarry_ = false;
  // When this acquisition's filter first counted as calibrated (0: not yet): its tilt only levels
  // the room after kLevelAfter of it, and never as more certain than kTiltFloor.
  double calibratedAt_ = 0;
  static constexpr double kLevelAfter = 20.0;                                   // s
  static constexpr double kTiltFloor = 0.25 * 0.25 * 3.046174197867086e-4;      // (0.25 deg)^2
  int carryStrikes_ = 0;
  // Calibrations rejected for a large IMU misalignment while one base (not the origin) was the primary: a base
  // placed wrong in the room does that to every device that leans on it. A few in a row and it's refined.
  uint32_t misalignBase_ = 0;
  int misalignStrikes_ = 0;
  double misalignSince_ = 0;
  static constexpr int kCarryStrikes = 3;
  bool hadTrack_ = false;
  bool calibratedLogged_ = false;
  std::vector<std::string> logs_;
  std::shared_ptr<const TrackedObjectModel> imuModel_;
  struct BufferedFrame {
    double time;
    uint32_t base;
    int axis;
    uint32_t primary;                     // filter frame of the poses below
    Eigen::Isometry3d primaryFromDevice;  // filter pose at `time`
    std::vector<KeySample> samples;       // point/normal in the primary frame
  };
  std::deque<BufferedFrame> frameBuffer_;
  std::vector<std::shared_ptr<const Keyframe>> keyframes_;
  double lastKeyframe_ = -1e300;
  bool lh1Keyframes_ = true;  // SetLh1Keyframes
  bool lh2KeyframesOff_ = std::getenv("LH_NO_LH2_KEYFRAMES") != nullptr;  // A/B: the old gate for 2.0 light
  bool lh1SweepCheck_ = false;  // SetLh1SweepCheck
  uint64_t foreignSweepSamples_ = 0;
  RotorOffset rotorOffset_;  // SetRotorReference
  uint64_t sortedFrames_ = 0, referencedFrames_ = 0;
  std::map<uint32_t, double> lastFrame_;  // last sweep time per base
  std::optional<double> preferLocatedSince_;
  std::optional<double> unplacedPrimarySince_;
  double unplacedResetAt_ = -1e300;
  // Reacquiring on a placed base can fail (too weakly lit after all): not again at once, and each time after twice
  // as long. Back on the unplaced base every 3 s, the filter never holds an alternate base long enough to learn it.
  static constexpr double kUnplacedRetryAfter = 3.0;
  static constexpr double kUnplacedRetryMax = 48.0;
  double unplacedRetryAfter_ = kUnplacedRetryAfter;
  std::map<uint32_t, std::deque<double>> recentLit_;  // sync times of frames with 4+ sensors, 0.5 s
  // A room still learning the base is given a moment; a room switched under the device doesn't learn it.
  static constexpr double kUnplacedPrimaryFor = 1.0;
  // Well-lit frames in 0.5 s from a base the room places: enough to bootstrap on.
  static constexpr int kUnplacedPrimaryLitFrames = 4;
  bool charging_ = false;
  double lastMovedAt_ = -1e300;  // IMU time
  // Long enough for a player standing still a while; a tracker put down stops counting after it.
  static constexpr double kInUseFor = 120;
  // A controller played with on its charging cable keeps moving; a device put on a charger stops counting this soon.
  static constexpr double kChargingInUseFor = 10;
  static constexpr double kMovingFor = 2;
  uint64_t framesHandled_ = 0;
  // Light diagnostics, logged as a summary (LogLightDiagnostics): what became of each light frame handed to
  // the filter, how far behind the IMU the light was, and how long a processing pass took. For tracking that
  // loses the light live though its recording replays fine (late light the filter has already passed).
  struct LightDiagnostics {
    double since = -1;                 // host seconds (steady) the window started
    int frames = 0, used = 0, late = 0, other = 0, resets = 0;
    double lateMaxMs = 0;              // how far the latest late frame was behind the filter
    std::vector<float> behindImuMs;    // each frame's light behind the newest IMU sample
    double processMaxMs = 0, processSumMs = 0;
    int processCalls = 0, imu = 0;
  } lightDiag_;
  void LogLightDiagnostics(bool force);
  int backwardPulses_ = 0;  // consecutive pulses timestamped behind the filter
  // Output stage (UpdateOutput)
  bool predictOutput_ = true, smoothOutput_ = true;
  // Output glide time constants in s (settings.json "smoothing"; 0 = corrections show at once).
  double smoothPosition_ = kDefaultSmoothing, smoothRotation_ = kDefaultSmoothing;
  bool reportAcceleration_ = true;
  bool imuDisabled_ = false;
  bool impactStops_ = false;
  std::map<uint32_t, double> lastUsed_;
  // consecutive well-lit frames of a base the filter rejected, per sweep axis: a view of
  // the base turned about one rotor's axis spoils only the other axis's angles
  std::map<std::pair<uint32_t, int>, int> rejectStreak_;
  int refusedLit_ = 0;  // well-lit frames refused since light was last taken
  static constexpr double kRefusedLightReset = 0.5;  // s of refused light before reacquiring
  std::map<uint32_t, int> disagreeing_;   // rejection streaks of an alt base the room and filter agree on
  std::map<uint32_t, std::pair<uint32_t, uint32_t>> altEpochs_;
  std::map<uint32_t, double> loosened_;  // alternate bases loosened for a relearn: since when
  uint32_t reacquireOn_ = 0;              // CheckHealth: the pose is wrong, start over on this base
  std::optional<std::pair<uint32_t, double>> avoidBase_;  // (base, until Now()): don't bootstrap on it
  // Reacquire throttling (not stock). A reacquire throws the filter away and starts
  // over, so one that begins on the base it just began on has gained nothing: the light
  // it rejected is the light it bootstraps on again. Live report 2026-11-09 (5 x LH 2.0,
  // 399 s): 1101 reacquires = 2.75/s, 129 of them onto the same base, one base pair
  // cycling 345 times, 4 of 6 devices affected.
  uint32_t lastReacquireOn_ = 0;           // base the last reacquire started over on
  double lastReacquireAt_ = -1e300;        // Now() of that reacquire
  double reacquireBlockedUntil_ = -1e300;  // Now() before which another is not even queued
  int reacquireBurst_ = 0;                 // reacquires since the tracker last settled
  std::map<uint32_t, std::deque<std::pair<double, int>>> recentUsed_;  // (sync time, sensors) of used frames, 0.5 s
  // When the filter last took well-lit frames of both within kTogether of each other: their relation is a
  // measurement then. Of an alternate base found while the primary was dark it is what the pose had drifted by,
  // however sure the filter is of it.
  std::map<std::pair<uint32_t, uint32_t>, double> usedTogether_;
  static constexpr double kTogether = 0.1;
  bool UsedTogether(uint32_t one, uint32_t other, double within) const;
  // Evidence for suppressing an alternate-base reset belongs to this filter and room placement.
  // Keep it separate from recentUsed_, whose coverage/handover history survives resets.
  // Each supporting base must supply repeated >= 3-row updates from both axes within 0.5 s.
  struct OpticalSupport { uint32_t epoch = 0; std::deque<std::pair<double, int>> frames; };
  std::map<uint32_t, OpticalSupport> opticalSupport_;
  std::pair<uint32_t, uint32_t> supportPrimary_{};  // (primary base, room epoch)
  std::set<uint32_t> outvoted_;
  bool BaseFitsRoom(uint32_t base) const;
  void RecordOpticalSupport(uint32_t base, double time, int axis, int acceptedRows);
  int FittingBasesBesides(uint32_t base) const;
  std::optional<double> switchedAt_;
  double handedOverAt_ = -1e9;  // the last switch of primary base: its correction glides (UpdateOutput)
  double acquiredAt_ = 0;
  double firstTrackedAt_ = 0;  // first acquire since this device attached (keyframe votes)
  static constexpr double kVoteSettle = 10;  // s from it before its keyframes may vote a base moved
  bool multiRoom_ = false;  // a lhbs multi-station frame was seen  // device time of the last (re)acquisition  // device time of the last deliberate primary switch  // base -> sync time of its last frame the filter used
  double sweepInterval_ = 1.0 / 60;  // of the last frame's base
  double inertialLag_ = 0.12;  // s behind the newest IMU sample the filter may advance without light
  TrackerOutput output_, lastRaw_;
  double lastSmoothAt_ = 0;  // Now() of the last smoothed output
  bool haveSmooth_ = false;
  Eigen::Vector3d offsetP_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond offsetQ_ = Eigen::Quaterniond::Identity();
  struct CoastAnchor { Eigen::Vector3d position, velocity; double time; };
  std::optional<CoastAnchor> coastAnchor_;
  // When the filter last took light, in IMU time (Now()). Not the light's own time: LH2
  // frames reach the filter ~50-100 ms after their sweep (a revolution closes on the
  // next beam word, then frames are held to merge channels), which read as darkness.
  double lastOpticalTaken_ = -1e300, lastOpticalSeen_ = -1e300;
  bool holdStill_ = true, still_ = false, haveAccelMean_ = false;
  bool allowHold_ = true;  // SetHoldStill
  Eigen::Vector3d accelMean_ = Eigen::Vector3d::Zero(), accelSlow_ = Eigen::Vector3d::Zero();  // 20 ms and 0.5 s means
  std::optional<double> quietSince_;
  std::optional<Eigen::Isometry3d> heldPose_;
  bool holdDark_ = false;     // SetHoldDark
  double holdDarkFor_ = 10;   // s
  std::optional<Eigen::Isometry3d> darkPose_;  // the covered device's held pose (SetHoldDark)
  const char* darkKind_ = "covered";          // StartHoldDark's kind, for the log
  std::string darkRoom_;                      // the room the pose is held in
  Eigen::Isometry3d darkStart_ = Eigen::Isometry3d::Identity();  // the pose when the hold began
  double darkSince_ = 0, darkTurn_ = 0, darkRested_ = 0;  // Now() at its start, turn (rad), time at rest (s)
  Eigen::Vector3d darkBias0_ = Eigen::Vector3d::Zero(), darkBias_ = Eigen::Vector3d::Zero();  // carried gyro bias, and as learnt at rest
  std::optional<Eigen::Vector3d> darkRate_;  // the held gyro's mean rate less darkBias_ (0.5 s)
  // The accelerometer's estimate (CoveredImu): started when the light goes, from the last lit pose and speed; it
  // places a held device (the session may move it instead).
  std::unique_ptr<CoveredImu> coveredImu_;
  std::optional<Eigen::Isometry3d> lastLit_;
  std::string lastLitRoom_;  // the room lastLit_ is in
  Eigen::Vector3d lastLitVelocity_ = Eigen::Vector3d::Zero();
  bool heldMovedBySession_ = false;
  Eigen::Vector3d darkOffset_ = Eigen::Vector3d::Zero();  // what the output still lags darkPose_ by (MoveHeld)
  double darkOffsetAt_ = 0;                                // Now() when it last decayed
  bool slide_ = false;                // SetHoldDark
  std::optional<double> restFrom_;    // Now() the current rest of the hold began
  double restEnded_ = 0, restLength_ = 0;  // the last rest's end and length (s)
  std::optional<double> slideFrom_;   // Now() the slide began
  Eigen::Vector3d slideV_ = Eigen::Vector3d::Zero(), slideStart_ = Eigen::Vector3d::Zero();  // its velocity, and where it began
  int darkRestarts_[4] = {};  // rest restarted by: gyro, accelerometer, saturated, turning
  double darkAccelSq_ = 0;    // the accelerometer's squared deviation from accelSlow_, summed over
  long darkSamples_ = 0;      // this many samples
};

}  // namespace lh::runtime

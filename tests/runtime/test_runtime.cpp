#include "common/ootx_frame.hpp"
#include "common/test_paths.hpp"
#include <set>
// Tests for the lh runtime: room map, Index input, device roles, and an end-to-end
// session replay of the recorded motion capture.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include "platform/platform.hpp"
#include <random>
#include <tuple>
#include <sstream>
#include <thread>

#include <nlohmann/json.hpp>
#include <optional>

#include "lh/angles.hpp"
#include "lh/input_sink.hpp"
#include "lh/session.hpp"
#include "runtime/body_calibration.hpp"
#include "runtime/covered_imu.hpp"
#include "runtime/covered_legs.hpp"
#include "runtime/device_role.hpp"
#include "runtime/device_tracker.hpp"
#include "runtime/index_input.hpp"
#include "runtime/mapped_input.hpp"
#include "runtime/model_scale.hpp"
#include "runtime/room_map.hpp"
#include "runtime/room_solver.hpp"
#include "runtime/sob_channels.hpp"
#include "tracking/lighthouse_model.hpp"
#ifdef LH_TEST_USB
#include "transport/usb/raw_capture.hpp"
#endif

namespace lh::runtime {
namespace {
SessionBase ChannelBase(uint32_t serial, int channel, bool seen = true, bool cached = false) {
  SessionBase base;
  base.config.serial = serial;
  base.config.valid = true;
  base.config.cal.resize(14);
  base.dynamic.sobChannel = channel;
  base.dynamic.cached = cached;
  base.seen = seen;
  return base;
}
}  // namespace

TEST(SobChannels, DirectReportsOnOneChannelConflict) {
  const auto resolved = ResolveSobChannels({{1, ChannelBase(1, 0)}, {2, ChannelBase(2, 0)}});
  EXPECT_EQ(resolved.blocked, std::bitset<sob::kChannels>(1));
  EXPECT_EQ(resolved.conflictedBases, (std::set<uint32_t>{1, 2}));
  EXPECT_EQ(resolved.firstConflict[0], std::make_pair(1u, 2u));
  EXPECT_TRUE(resolved.known.empty());
}

TEST(SobChannels, DirectReportWinsOverARecall) {
  const auto resolved = ResolveSobChannels({{1, ChannelBase(1, 0, false)}, {2, ChannelBase(2, 0)}});
  EXPECT_TRUE(resolved.blocked.none());
  EXPECT_TRUE(resolved.conflictedBases.empty());
  ASSERT_EQ(resolved.known.count(0), 1u);
  EXPECT_EQ(resolved.known.at(0).first.serial, 2u);
}

TEST(SobChannels, TwoRecallsGiveNoChannelAssignmentOrConflict) {
  const auto resolved = ResolveSobChannels({{1, ChannelBase(1, 0, false)}, {2, ChannelBase(2, 0, true, true)}});
  EXPECT_TRUE(resolved.blocked.none());
  EXPECT_TRUE(resolved.conflictedBases.empty());
  EXPECT_TRUE(resolved.known.empty());
}

TEST(SobChannels, CachedReportCannotReplaceDirectReportForSameBase) {
  auto base = ChannelBase(1, 0);
  const auto cached = ChannelBase(1, 1, true, true);
  EXPECT_FALSE(base.Accepts(cached.dynamic));
  EXPECT_TRUE(base.Accepts(ChannelBase(1, 1).dynamic));
  EXPECT_TRUE(cached.Accepts(ChannelBase(1, 1).dynamic));
  if (base.Accepts(cached.dynamic)) base.dynamic = cached.dynamic;
  const auto resolved = ResolveSobChannels({{1, base}});
  EXPECT_EQ(resolved.known.count(0), 1u);
  EXPECT_EQ(resolved.known.count(1), 0u);
}

TEST(SobChannels, DirectReportOnNewChannelClearsConflict) {
  std::map<uint32_t, SessionBase> bases{{1, ChannelBase(1, 0)}, {2, ChannelBase(2, 0)}};
  ASSERT_TRUE(ResolveSobChannels(bases).blocked[0]);
  bases.at(2).dynamic.sobChannel = 1;
  const auto resolved = ResolveSobChannels(bases);
  EXPECT_TRUE(resolved.blocked.none());
  EXPECT_TRUE(resolved.conflictedBases.empty());
  ASSERT_EQ(resolved.known.size(), 2u);
  EXPECT_EQ(resolved.known.at(0).first.serial, 1u);
  EXPECT_EQ(resolved.known.at(1).first.serial, 2u);
}

namespace {
constexpr char kTestTracker[] = "LHR-TEST-SOB";
constexpr char kTestTrackerConfig[] = R"({
  "device_class": "generic_tracker",
  "lighthouse_config": {"modelPoints": [[0, 0, 0]], "modelNormals": [[0, 0, 1]]}
})";

double FeedSobOotx(IInputSink& input, uint32_t serial, int channel, double start, int generation = 0) {
  std::vector<uint8_t> payload(43, 0);
  payload[0] = 8;
  for (int byte = 0; byte < 4; ++byte) payload[2 + byte] = uint8_t(serial >> (8 * byte));
  payload[15] = 0x0b;
  const double period = sob::kPeriodTicks[channel] * sob::kTickSeconds;
  double time = start;
  for (uint8_t bit : test::LhbsFrame(payload)) {
    input.OnLh2BeamWord(kTestTracker, {time, channel, bit, generation});
    time += period;
  }
  return time;
}
}  // namespace

TEST(SessionSobChannels, ThirdStationKeepsTheOldChannelBlockedAfterOneMoves) {
  auto session = Session::Create();
  auto* input = dynamic_cast<IInputSink*>(session.get());
  ASSERT_NE(input, nullptr);
  input->OnDeviceAttached(kTestTracker, kTestTrackerConfig);

  double time = FeedSobOotx(*input, 1, 0, 1);
  input->OnImu(kTestTracker, {time});
  time = FeedSobOotx(*input, 2, 0, time, 1);
  input->OnImu(kTestTracker, {time});
  const auto conflict = session->PollEvents();
  ASSERT_TRUE(std::any_of(conflict.begin(), conflict.end(), [](const auto& event) {
    return event.text.find("channel 1 conflict:") != std::string::npos;
  }));

  time = FeedSobOotx(*input, 3, 0, time);
  input->OnImu(kTestTracker, {time});
  const auto withThird = session->Snapshot();
  EXPECT_TRUE(std::any_of(withThird.bases.begin(), withThird.bases.end(), [](const auto& base) {
    return base.id == 3 && base.seen && base.channel == "1";
  }));
  time = FeedSobOotx(*input, 2, 1, time);
  input->OnImu(kTestTracker, {time});
  const auto afterFirstMove = session->PollEvents();
  EXPECT_TRUE(std::none_of(afterFirstMove.begin(), afterFirstMove.end(), [](const auto& event) {
    return event.text.find("channel 1 conflict cleared") != std::string::npos;
  }));

  time = FeedSobOotx(*input, 3, 2, time);
  input->OnImu(kTestTracker, {time});
  const auto afterSecondMove = session->PollEvents();
  EXPECT_TRUE(std::any_of(afterSecondMove.begin(), afterSecondMove.end(), [](const auto& event) {
    return event.text.find("channel 1 conflict cleared") != std::string::npos;
  }));
}

TEST(SessionSobChannels, OpticalObservationTimePrecedesDelayedImu) {
  auto session = Session::Create();
  auto* input = dynamic_cast<IInputSink*>(session.get());
  ASSERT_NE(input, nullptr);
  input->OnDeviceAttached(kTestTracker, kTestTrackerConfig);

  const double time = FeedSobOotx(*input, 7, 2, 1);
  const double writeCompletedAt = session->HostNow();
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  input->OnImu(kTestTracker, {time});
  const auto snap = session->Snapshot();
  ASSERT_EQ(snap.bases.size(), 1u);
  EXPECT_EQ(snap.bases.front().channel, "3");
  EXPECT_GE(snap.bases.front().channelObservedAt, 0);
  EXPECT_LE(snap.bases.front().channelObservedAt, writeCompletedAt);
}

struct DeviceTrackerTestAccess {
  static LighthouseDirect& Core(DeviceTracker& d) { return *d.filter_; }
  static direct::DirectFilter& Filter(DeviceTracker& d) { return d.filter_->FilterForTest(); }
  static bool HasCarry(const DeviceTracker& d) { return d.carry_.has_value(); }
  static const std::optional<direct::DirectFilter>& Calm(const DeviceTracker& d) { return d.calm_; }
  static void SetRefusedLit(DeviceTracker& d, int n) { d.refusedLit_ = n; }
  static void SetHeldPose(DeviceTracker& d, const Eigen::Isometry3d& pose) { d.heldPose_ = pose; }
  static bool HasHeldPose(const DeviceTracker& d) { return d.heldPose_.has_value(); }
  static void UpdateOutput(DeviceTracker& d) { d.UpdateOutput(); }
  static bool HasLastLit(const DeviceTracker& d) { return d.lastLit_.has_value(); }
  static bool EstimatesCovered(const DeviceTracker& d) { return d.coveredImu_ != nullptr; }
  static void Carry(DeviceTracker& d) { d.carry_ = d.filter_->Filter(); }
  static void Check(DeviceTracker& d, double now) { d.latestImu_ = now; d.CheckHealth(); }
  static void Acquired(DeviceTracker& d) { d.OnAcquired(); }
  static void Frame(DeviceTracker& d, const OpticalFrame& f) { d.HandleFrame(f); }
  static void Now(DeviceTracker& d, double now) { d.latestImu_ = now; }
  static int Fitting(const DeviceTracker& d, uint32_t base) { return d.FittingBasesBesides(base); }
  static void Reset(DeviceTracker& d) { d.ResetFilter(); }
  static uint32_t RejectedAlt(DeviceTracker& d, uint32_t base) {
    d.rejectStreak_[{base, 0}] = 20;
    d.SyncRoom();
    return d.reacquireOn_;
  }
  static void Lit(DeviceTracker& d, uint32_t base, double time) { d.recentLit_[base].push_back(time); }
  static uint32_t Avoided(const DeviceTracker& d) { return d.avoidBase_ ? d.avoidBase_->first : 0; }
  static void Imu(DeviceTracker& d, const ImuSample& s) {
    const double dt = s.time - d.latestImu_.value_or(s.time);
    d.latestImu_ = s.time;
    d.TrackStillness(s, dt);
  }
};
}

namespace {
using namespace lh;
using namespace lh::runtime;

const std::string kCapture = TestCapture("session-20261016-142931Z-147083");

std::string ReadFile(const std::string& path) {
  std::ifstream in(path);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

Eigen::Isometry3d Pose(double x, double y, double z, double yawDeg) {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = Eigen::AngleAxisd(yawDeg * kRadiansPerDegree, Eigen::Vector3d::UnitY()).toRotationMatrix();
  t.translation() = Eigen::Vector3d(x, y, z);
  return t;
}

BaseConfig Config(uint32_t serial) {
  BaseConfig c;
  c.valid = true;
  c.serial = serial;
  c.cal.assign(14, 0.0);
  return c;
}

TEST(DeviceTrackerOutput, InvalidTrackingClearsAHeldPose) {
  RoomMap room;
  TrackedObjectModel model;
  DeviceTracker tracker("LHR-HELD", model, &room);
  DeviceTrackerTestAccess::SetHeldPose(tracker, Pose(1.0, 2.0, 3.0, 0.0));
  ASSERT_TRUE(DeviceTrackerTestAccess::HasHeldPose(tracker));

  // No bootstrap and no located primary base make RawOutput invalid. The old
  // loss path returned without clearing heldPose_, allowing a later valid output
  // to reuse this stale location after the device had been moved while lost.
  DeviceTrackerTestAccess::UpdateOutput(tracker);
  EXPECT_FALSE(tracker.Output().valid);
  EXPECT_FALSE(DeviceTrackerTestAccess::HasHeldPose(tracker));
}

TEST(DeviceRole, ComesFromDeviceClassOnly) {
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"hmd","model_number":"Vive. MV"})"), DeviceRole::Hmd);
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"controller","model_number":"Knuckles Right"})"), DeviceRole::Controller);
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"controller","render_model":"{knuckles}valve_controller_knu_1_0_left"})"),
            DeviceRole::Controller);
  // An Index controller the user mapped as a tracker stays a tracker.
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"generic_tracker","model_number":"Knuckles Left"})"), DeviceRole::Tracker);
  // Physically a Vive wand, configured as a tracker.
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"generic_tracker","render_model":"vr_controller_vive_1_5"})"),
            DeviceRole::Tracker);
  // Vive wands (1.0 and the 2.0 Pro) are controllers; other controllers stay trackers.
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"controller","model_number":"Vive. Controller MV"})"), DeviceRole::Controller);
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"controller","model_number":"VIVE Controller Pro MV"})"),
            DeviceRole::Controller);
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"controller","model_number":"Something Else"})"), DeviceRole::Tracker);
  EXPECT_EQ(ControllerTypeFromConfig(R"({"device_class":"controller","render_model":"vr_controller_vive_1_5"})"),
            ControllerType::ViveWand);
  EXPECT_EQ(ControllerTypeFromConfig(R"({"device_class":"controller","model_number":"Knuckles Right"})"),
            ControllerType::Index);
}

TEST(ViveWandInput, DecodesButtonsTriggerAndTrackpad) {
  ControllerInputDecoder d(ControllerType::ViveWand);
  InputReport r;
  r.hasButtons = true; r.buttons = 0x01 | 0x02 | 0x04 | 0x10 | 0x20;  // trigger, pad touch+click, grip, menu
  r.hasTrigger = true; r.trigger = 255;
  r.hasAxes = true; r.axisX = 16384; r.axisY = -16384;
  EXPECT_TRUE(d.Apply(r, 1.0));
  const auto& s = d.State();
  EXPECT_TRUE(s.triggerClick && s.trackpadTouch && s.trackpadClick && s.gripClick && s.menuClick);
  EXPECT_FALSE(s.systemClick || s.aClick || s.thumbstickClick);
  EXPECT_DOUBLE_EQ(s.trackpadX, 0.5);
  EXPECT_DOUBLE_EQ(s.trackpadY, -0.5);
  EXPECT_DOUBLE_EQ(s.thumbstickX, 0.0);  // a wand has no thumbstick
  InputReport release;
  release.hasButtons = true; release.buttons = 0x08;  // system only, finger off the pad
  d.Apply(release, 2.0);
  EXPECT_TRUE(d.State().systemClick);
  EXPECT_FALSE(d.State().gripClick);
  EXPECT_DOUBLE_EQ(d.State().trackpadX, 0.0);
}

// Shiftall FlipVR: device_class controller, mapped-input firmware, its own profile. The
// stock driver makes it a controller; it was a tracker here before.
TEST(MappedInput, FlipVrIsAMappedController) {
  const std::string flip = R"({"device_class":"controller","manufacturer":"Shiftall Inc.",
    "model_number":"FlipVR Controller VC1B Left","render_model":"{shiftall}flipvr_controller_vc1b_left_2_0",
    "input_profile":"{shiftall}/input/flipvr_controller_vc1b_profile.json","resource_root":"shiftall",
    "tracked_controller_role":"left_hand","firmware_config":{"mapped_input":true}})";
  EXPECT_EQ(RoleFromConfig(flip), DeviceRole::Controller);
  EXPECT_EQ(ControllerTypeFromConfig(flip), ControllerType::Mapped);
  // Without mapped input it stays what it was (a tracker), and wands/Index are unchanged.
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"controller","model_number":"Something Else",
    "input_profile":"{x}/input/p.json","firmware_config":{"mapped_input":false}})"), DeviceRole::Tracker);
  EXPECT_EQ(ControllerTypeFromConfig(R"({"device_class":"controller","model_number":"Knuckles Right",
    "firmware_config":{"mapped_input":true},"input_profile":"{indexcontroller}/input/index_controller_profile.json"})"),
            ControllerType::Index);
  // A tracker role still wins.
  EXPECT_EQ(RoleFromConfig(R"({"device_class":"controller","tracked_controller_role":"generic_tracker",
    "input_profile":"{x}/input/p.json","firmware_config":{"mapped_input":true}})"), DeviceRole::Tracker);
}

TEST(MappedInput, DecoderKeepsTheRawRecord) {
  ControllerInputDecoder d(ControllerType::Mapped);
  InputReport legacy;
  legacy.hasButtons = true; legacy.buttons = 0xff;
  EXPECT_FALSE(d.Apply(legacy, 1.0));  // not this device's format
  InputReport r;
  r.format = InputFormat::Raw;
  r.raw = {1, 2, 3, 4, 5, 6};
  EXPECT_TRUE(d.Apply(r, 2.0));
  EXPECT_EQ(d.State().mapped, r.raw);
  EXPECT_FALSE(d.Apply(r, 3.0));  // same record
  EXPECT_DOUBLE_EQ(d.State().hostTime, 3.0);
}

// The components of {shiftall}/input/flipvr_controller_vc1b_profile.json (abridged).
const char* kFlipProfile = R"({
  "controller_type": "flipvr_controller_vc1b",
  "input_source": {
    "/input/joystick": {"type": "joystick"}, "/input/trigger": {"type": "trigger"},
    "/input/grip": {"type": "trigger"},
    "/input/a": {"type": "button", "side": "right"}, "/input/b": {"type": "button", "side": "right"},
    "/input/x": {"type": "button", "side": "left"}, "/input/y": {"type": "button", "side": "left"},
    "/input/system": {"type": "button"}
  },
  "input_components": {
    "/input/joystick/x": {"bit_offset": 0, "bit_width": 8, "min": 0, "max": 255, "type": "scalar", "unit": "twos_complement"},
    "/input/joystick/y": {"bit_offset": 8, "bit_width": 8, "min": 0, "max": 255, "type": "scalar", "unit": "twos_complement"},
    "/input/trigger/value": {"bit_offset": 16, "bit_width": 8, "min": 0, "max": 255, "type": "scalar", "unit": "onesided"},
    "/input/grip/value": {"bit_offset": 24, "bit_width": 8, "min": 0, "max": 255, "type": "scalar", "unit": "onesided"},
    "/input/a/touch": {"bit_offset": 32, "type": "bool"}, "/input/x/touch": {"bit_offset": 32, "type": "bool"},
    "/input/b/touch": {"bit_offset": 33, "type": "bool"}, "/input/y/touch": {"bit_offset": 33, "type": "bool"},
    "/input/trigger/touch": {"bit_offset": 34, "type": "bool"},
    "/input/joystick/touch": {"bit_offset": 35, "type": "bool"},
    "/input/a/click": {"bit_offset": 36, "type": "bool"}, "/input/x/click": {"bit_offset": 36, "type": "bool"},
    "/input/b/click": {"bit_offset": 37, "type": "bool"}, "/input/y/click": {"bit_offset": 37, "type": "bool"},
    "/input/system/click": {"bit_offset": 38, "type": "bool"},
    "/input/trigger/click": {"bit_offset": 39, "type": "bool"},
    "/input/grip/click": {"bit_offset": 40, "type": "bool"},
    "/input/joystick/click": {"bit_offset": 41, "type": "bool"},
    "/output/haptic": {"type": "vibration"}
  }
})";

TEST(MappedInput, ParsesTheProfileForOneHand) {
  using lh::runtime::MappedComponent;
  lh::runtime::MappedProfile left, right, both;
  std::string error;
  ASSERT_TRUE(lh::runtime::ParseMappedProfile(kFlipProfile, "left_hand", &left, &error)) << error;
  ASSERT_TRUE(lh::runtime::ParseMappedProfile(kFlipProfile, "right_hand", &right, &error)) << error;
  ASSERT_TRUE(lh::runtime::ParseMappedProfile(kFlipProfile, "", &both, &error)) << error;
  EXPECT_EQ(left.controllerType, "flipvr_controller_vc1b");
  auto has = [](const lh::runtime::MappedProfile& p, const std::string& path) {
    return std::any_of(p.components.begin(), p.components.end(), [&](const MappedComponent& c) { return c.path == path; });
  };
  EXPECT_TRUE(has(left, "/input/x/click") && has(left, "/input/y/touch"));
  EXPECT_FALSE(has(left, "/input/a/click") || has(left, "/input/b/touch"));
  EXPECT_TRUE(has(right, "/input/a/click") && !has(right, "/input/x/click"));
  EXPECT_TRUE(has(left, "/output/haptic") && has(left, "/input/system/click") && has(left, "/input/joystick/x"));
  EXPECT_EQ(both.components.size(), 19u);
  EXPECT_EQ(left.components.size(), 15u);
  std::string bad;
  lh::runtime::MappedProfile none;
  EXPECT_FALSE(lh::runtime::ParseMappedProfile(R"({"controller_type":"x"})", "", &none, &bad));
  EXPECT_FALSE(lh::runtime::ParseMappedProfile("not json", "", &none, &bad));
}

TEST(MappedInput, ReadsTheBitsOfARecord) {
  lh::runtime::MappedProfile p;
  std::string error;
  ASSERT_TRUE(lh::runtime::ParseMappedProfile(kFlipProfile, "right_hand", &p, &error)) << error;
  auto value = [&](const std::vector<uint8_t>& record, const std::string& path) {
    for (const auto& c : p.components)
      if (c.path == path) return lh::runtime::MappedValue(record, c);
    return std::optional<double>();
  };
  // At rest (recorded from a FlipVR): stick 0x7f 0x7f is centered, not full scale.
  const std::vector<uint8_t> rest = {0x7f, 0x7f, 0x2c, 0x00, 0x00, 0x00};
  EXPECT_NEAR(*value(rest, "/input/joystick/x"), 0.0, 0.01);
  EXPECT_NEAR(*value(rest, "/input/joystick/y"), 0.0, 0.01);
  EXPECT_DOUBLE_EQ(*value(rest, "/input/a/click"), 0.0);
  // Stick full left and up, trigger half, grip full; A touched, A and grip clicked.
  const std::vector<uint8_t> record = {0x00, 0xff, 0x80, 0xff, 0x01 | 0x10, 0x01};
  EXPECT_DOUBLE_EQ(*value(record, "/input/joystick/x"), -1.0);
  EXPECT_DOUBLE_EQ(*value(record, "/input/joystick/y"), 1.0);
  EXPECT_NEAR(*value(record, "/input/trigger/value"), 128.0 / 255.0, 1e-12);
  EXPECT_DOUBLE_EQ(*value(record, "/input/grip/value"), 1.0);
  EXPECT_DOUBLE_EQ(*value(record, "/input/a/touch"), 1.0);
  EXPECT_DOUBLE_EQ(*value(record, "/input/b/touch"), 0.0);
  EXPECT_DOUBLE_EQ(*value(record, "/input/a/click"), 1.0);
  EXPECT_DOUBLE_EQ(*value(record, "/input/grip/click"), 1.0);
  EXPECT_DOUBLE_EQ(*value(record, "/input/joystick/click"), 0.0);
  EXPECT_FALSE(value({0x00, 0x00}, "/input/grip/click").has_value());  // too short for its bit
  EXPECT_FALSE(value(record, "/output/haptic").has_value());

  ControllerInput named;
  lh::runtime::MappedToControllerInput(p, record, &named);
  EXPECT_DOUBLE_EQ(named.thumbstickX, -1.0);
  EXPECT_DOUBLE_EQ(named.thumbstickY, 1.0);
  EXPECT_NEAR(named.trigger, 128.0 / 255.0, 1e-12);
  EXPECT_TRUE(named.aTouch && named.aClick && named.gripClick);
  EXPECT_FALSE(named.bClick || named.systemClick || named.triggerClick);
  EXPECT_DOUBLE_EQ(named.gripForce, 1.0);
  EXPECT_DOUBLE_EQ(named.fingerMiddle, 1.0);
}

// lighthouse_scale.json, as the stock driver applies it: a FlipVR right controller's own
// points are Shiftall's reference to 0.4 mm, so its geometry takes the reference's scale.
TEST(ModelScale, AppliesTheMatchingReference) {
  using lh::runtime::ScaleReference;
  std::vector<ScaleReference> refs;
  std::string error;
  ASSERT_TRUE(lh::runtime::ParseScaleReferences(R"({
    "Other": {"scale": 0.9, "modelPoints": [[0.1, 0, 0], [0, 0.1, 0]]},
    "FlipVR Controller VC1B Right": {"scale": 1.04819540747,
      "modelPoints": [[0.0900820717, 0.03899635, 0.0344087742], [0.0833031312, 0.044179827, 0.0245249346],
                      [0.0770357102, 0.0486424901, 0.0294898432]]},
    "Broken": {"modelPoints": [[0, 0, 0]]}})", &refs, &error)) << error;
  ASSERT_EQ(refs.size(), 2u);  // "Broken" has no scale
  // The device's own points, a fraction of a millimetre off the reference.
  std::vector<std::array<double, 3>> points = {
      {0.0903927162, 0.0390972607, 0.0344037004}, {0.0833, 0.0442, 0.0245}, {0.0770, 0.0486, 0.0295}};
  const auto before = points;
  auto match = lh::runtime::ApplyScaleReference(refs, &points);
  ASSERT_NE(match.reference, nullptr);
  EXPECT_EQ(match.reference->name, "FlipVR Controller VC1B Right");
  for (size_t i = 0; i < points.size(); ++i)
    for (int k = 0; k < 3; ++k) EXPECT_NEAR(points[i][k], before[i][k] * 1.04819540747, 1e-12);

  // Another point count (the FlipVR left: 26 own points, 25 in the reference): unchanged.
  std::vector<std::array<double, 3>> two = {{0.0903927162, 0.0390972607, 0.0344037004}, {0.0833, 0.0442, 0.0245}};
  EXPECT_EQ(lh::runtime::ApplyScaleReference(refs, &two).reference, nullptr);
  EXPECT_DOUBLE_EQ(two[0][0], 0.0903927162);

  // The same CAD measured at another size: logged as a mismatch, not scaled.
  std::vector<std::array<double, 3>> big = {{0.1004, 0, 0}, {0, 0.1004, 0}};
  match = lh::runtime::ApplyScaleReference(refs, &big);
  EXPECT_EQ(match.reference, nullptr);
  ASSERT_EQ(match.mismatched.size(), 1u);
  EXPECT_EQ(match.mismatched[0], "Other");
  EXPECT_DOUBLE_EQ(big[0][0], 0.1004);

  std::vector<ScaleReference> none;
  EXPECT_FALSE(lh::runtime::ParseScaleReferences("[1, 2]", &none, &error));
}

TEST(IndexInput, DecodesButtonsAxesAndExtendedRecord) {
  ControllerInputDecoder d;
  InputReport r;
  r.hasButtons = true; r.buttons = 0x01 | 0x10 | 0x08;  // trigger click, A, system
  r.hasTrigger = true; r.trigger = 255;
  r.hasAxes = true; r.axisX = 16384; r.axisY = -32768;
  EXPECT_TRUE(d.Apply(r, 1.0));
  EXPECT_TRUE(d.State().triggerClick);
  EXPECT_TRUE(d.State().aClick);
  EXPECT_TRUE(d.State().systemClick);
  EXPECT_FALSE(d.State().bClick);
  EXPECT_DOUBLE_EQ(d.State().trigger, 1.0);
  EXPECT_DOUBLE_EQ(d.State().thumbstickX, 0.5);   // trackpad not touched -> thumbstick
  EXPECT_DOUBLE_EQ(d.State().thumbstickY, -1.0);
  // Trackpad touch routes the axes to the trackpad.
  InputReport pad;
  pad.hasButtons = true; pad.buttons = 0x02;
  pad.hasAxes = true; pad.axisX = -16384; pad.axisY = 8192;
  d.Apply(pad, 2.0);
  EXPECT_TRUE(d.State().trackpadTouch);
  EXPECT_DOUBLE_EQ(d.State().trackpadX, -0.5);
  EXPECT_DOUBLE_EQ(d.State().thumbstickX, 0.5);  // unchanged
  InputReport ext;
  ext.hasExtended = true;
  ext.extended = {0xa1, 0x01 | 0x20 | 0x40, 51, 102, 153, 204, 255, 0};
  d.Apply(ext, 3.0);
  EXPECT_TRUE(d.State().triggerTouch);
  EXPECT_TRUE(d.State().bTouch);
  EXPECT_TRUE(d.State().thumbstickTouch);
  EXPECT_FALSE(d.State().aTouch);
  EXPECT_DOUBLE_EQ(d.State().fingerMiddle, 0.2);
  EXPECT_DOUBLE_EQ(d.State().fingerRing, 0.4);
  EXPECT_DOUBLE_EQ(d.State().fingerPinky, 0.6);
  EXPECT_DOUBLE_EQ(d.State().fingerIndex, 0.8);
  EXPECT_DOUBLE_EQ(d.State().gripForce, 1.0);
  // Same state again: no change reported.
  EXPECT_FALSE(d.Apply(ext, 4.0));
  // Unknown raw format is ignored.
  InputReport raw;
  raw.format = InputFormat::Raw;
  raw.raw = {1, 2, 3};
  EXPECT_FALSE(d.Apply(raw, 5.0));
}

TEST(RoomMap, TiltRoundTripAndLeveling) {
  for (double pitch : {0.0, 0.3, 2.4}) {
    for (double roll : {-0.05, 0.0, 0.7}) {
      const auto t = TiltFromUp(UpFromTilt(pitch, roll));
      EXPECT_NEAR(UpFromTilt(t[0], t[1]).dot(UpFromTilt(pitch, roll)), 1.0, 1e-12);
      for (int method : {0, 1}) {
        // Levelling maps the base "up" direction onto world +Y.
        const Eigen::Vector3d up = Leveling(pitch, roll, method) * UpFromTilt(pitch, roll);
        EXPECT_NEAR(up.y(), 1.0, 1e-9) << pitch << " " << roll << " " << method;
      }
    }
  }
}

TEST(RoomMap, ImportsSteamUniversesAndSelectsByVisibleBase) {
  const auto db = ReadFile(kCapture + "/lighthousedb.json");
  if (db.empty()) GTEST_SKIP() << "no lighthousedb snapshot";
  RoomMap room;
  ASSERT_TRUE(room.ImportSteamDatabase(db));
  EXPECT_EQ(room.KnownConfigs().count(0xA101B835u), 1u);
  EXPECT_EQ(room.Active(), nullptr);
  auto [config, dynamic] = room.KnownConfigs().at(0xE236DC40u);
  room.OnBaseSeen(config, dynamic);
  ASSERT_NE(room.Active(), nullptr);
  EXPECT_EQ(room.Active()->id, "steamvr-1770781428");
  const RoomBase* origin = room.Base(0xA101B835u);
  const RoomBase* other = room.Base(0xE236DC40u);
  ASSERT_TRUE(origin && other);
  EXPECT_TRUE(origin->origin);
  EXPECT_LT(origin->worldFromBase.translation().norm(), 1e-9);
  // SteamVR logged "RELATIONSHIP bases A101B835 <-> e236dc40 distance 4.92m".
  EXPECT_NEAR((other->worldFromBase.translation() - origin->worldFromBase.translation()).norm(), 4.92, 0.05);
}

// The whole room never moves as a step under a tracked device: a better tilt turns it
// at 2 deg/s the first time and 0.05 deg/s after that (live: 2.3 deg at once moved
// every device 17 cm), and a room-solver refinement glides at 2 cm/s.
TEST(RoomMap, LevelAndSolverCorrectionsAreNeverSteps) {
  RoomMap room;
  room.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1e-3));
  room.Observe("dev", 1, 2, Pose(3, 0.5, -2, 40).inverse() * room.Base(1)->worldFromBase, 1e-5, 1e-6, 0.0);
  ASSERT_NE(room.Base(2), nullptr);
  auto angle = [&] { return Eigen::AngleAxisd(room.Base(1)->worldFromBase.rotation()).angle(); };
  const double tilt = 2.0 * kRadiansPerDegree;
  double t = 0, largest = 0, last = angle();
  for (; t < 3; t += 0.01) {
    room.RefineOriginTilt(1, {tilt, 0}, 1e-5, t);
    largest = std::max(largest, std::abs(angle() - last));
    last = angle();
  }
  EXPECT_NEAR(angle(), tilt, 1e-6) << "the first level arrives within ~1 s";
  EXPECT_LT(largest, 2.01 * kRadiansPerDegree * 0.01 + 1e-9) << "at most 2 deg/s";
  // A later, better estimate 1 deg away: 0.05 deg/s.
  const double before = angle();
  for (int i = 0; i < 100; ++i, t += 0.01) room.RefineOriginTilt(1, {tilt + kRadiansPerDegree, 0}, 1e-6, t);
  EXPECT_NEAR(angle() - before, 0.05 * kRadiansPerDegree, 1e-4);
  // A solver refinement 3 cm off: glides, not jumps.
  const Eigen::Isometry3d at = room.Base(2)->worldFromBase;
  room.ApplySolved(2, Eigen::Translation3d(0.03, 0, 0) * at, 1e-6, 1e-7, 10, 1e-4);  // first solve: placed at once
  const Eigen::Isometry3d placed = room.Base(2)->worldFromBase;
  room.ApplySolved(2, Eigen::Translation3d(0.03, 0, 0) * placed, 1e-6, 1e-7, 11, 1e-4);
  EXPECT_TRUE(room.Base(2)->worldFromBase.isApprox(placed, 1e-12)) << "not applied as a step";
  room.Advance(t);
  for (int i = 0; i < 100; ++i) { t += 0.01; room.Advance(t); }
  EXPECT_NEAR((room.Base(2)->worldFromBase.translation() - placed.translation()).norm(), 0.02, 1e-6);  // 2 cm/s for 1 s
  for (int i = 0; i < 100; ++i) { t += 0.01; room.Advance(t); }
  EXPECT_NEAR((room.Base(2)->worldFromBase.translation() - placed.translation()).norm(), 0.03, 1e-3);  // the solve, weighed against what the room knew
}

// What SteamVR's frame is levelled to (RawAlignment): a fresh origin's base accelerometer isn't
// settled; a level is once no new one has come for 60 s and it has glided in; a stored room's
// origin (small variance, no level this session) is settled at once.
TEST(RoomMap, LevelSettlesOnceItStopsChanging) {
  // The level is the average of the devices' estimates, one every 2 s: settled after kSettledSamples of
  // them, once the level has glided in.
  RoomMap room;
  room.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1.5e-4));  // its accelerometer only
  double t = 100;
  room.Advance(t);
  EXPECT_FALSE(room.LevelSettled());
  for (; t < 110; t += 0.01) { room.Advance(t); room.RefineOriginTilt(1, {0.03, 0}, 1e-6, t); }
  EXPECT_FALSE(room.LevelSettled()) << "levelled, but from a few estimates";
  EXPECT_LT(room.Base(1)->levelSamples, RoomMap::kSettledSamples);
  for (; t < 175; t += 0.01) { room.Advance(t); room.RefineOriginTilt(1, {0.03, 0}, 1e-6, t); }
  EXPECT_GE(room.Base(1)->levelSamples, RoomMap::kSettledSamples);
  EXPECT_TRUE(room.LevelSettled());

  // An estimate that claims to be sure counts no more than any other: a stray one 1.7 deg off (claiming
  // 0.02 deg) moves a level of 30+ estimates by under 0.1 deg. One not converged yet isn't taken.
  const auto pitchOf = [](const RoomMap& r) { return std::asin(std::clamp(-r.Base(1)->worldFromBase.rotation()(1, 2), -1.0, 1.0)); };
  const double before = pitchOf(room);
  room.RefineOriginTilt(1, {0.06, 0}, 1e-7, t);
  for (double u = t; u < t + 60; u += 0.01) room.Advance(u), room.RefineOriginTilt(1, {0.03, 0}, 1e-6, u);
  t += 60;
  EXPECT_LT(std::abs(pitchOf(room) - before), 0.1 * 0.0175) << "a stray estimate barely moves it";
  const int samples = room.Base(1)->levelSamples;
  for (double u = t; u < t + 10; u += 0.01) room.Advance(u), room.RefineOriginTilt(1, {0.2, 0}, 0.01, u);
  EXPECT_EQ(room.Base(1)->levelSamples, samples) << "an unconverged estimate (6 deg sigma) isn't taken";

  // A stored room keeps its count: settled at once.
  const std::string path = ::testing::TempDir() + "level_settled_room.json";
  {
    std::ofstream f(path);
    f << R"({"rooms": [{"id": "room-1", "source": "lh", "updated": 1, "bases": [{"serial": 1, "pose": {"position": [0, 0, 0],
        "orientation": [1, 0, 0, 0]}, "rotationVariance": 1e-6, "origin": true, "levelSamples": 120}]}]})";
  }
  RoomMap stored;
  ASSERT_TRUE(stored.Load(path));
  stored.OnBaseSeen(Config(1), {});
  ASSERT_NE(stored.Base(1), nullptr);
  EXPECT_EQ(stored.Base(1)->levelSamples, 120);
  EXPECT_TRUE(stored.LevelSettled());

  // A room from SteamVR's database: its heading, origin and floor, but its level is the stock
  // driver's, so the devices level it before it is settled, as a new room.
  RoomMap imported;
  ASSERT_TRUE(imported.ImportSteamDatabase(R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.035, "roll": 0.0},
      "base_stations": [{"base_serial_number": 1, "target_pose": {"pose": [0, 0, 0, 1, 0, 0, 0], "variance": 0}}]}]})"));
  imported.OnBaseSeen(Config(1), {});
  ASSERT_NE(imported.Active(), nullptr);
  ASSERT_EQ(imported.Active()->id, "steamvr-77");
  EXPECT_DOUBLE_EQ(imported.Base(1)->rotationVariance, RoomMap::kImportedLevelVariance);
  t = 100;
  imported.Advance(t);
  EXPECT_FALSE(imported.LevelSettled());
  for (; t < 103; t += 0.01) { imported.Advance(t); imported.RefineOriginTilt(1, {0.0, 0}, 1e-6, t); }
  EXPECT_GT(Eigen::AngleAxisd(imported.Base(1)->worldFromBase.rotation()).angle(), 0.0) << "levelled by the devices";
  for (; t < 175; t += 0.01) { imported.Advance(t); imported.RefineOriginTilt(1, {0.0, 0}, 1e-6, t); }
  EXPECT_TRUE(imported.LevelSettled());
}

// A tracker put down was 3 to 8 deg off the moving devices for the room's origin, by the station it saw.
TEST(RoomMap, ADeviceLyingStillLevelsTheRoomOnlyUntilAMovingOneDoes) {
  RoomMap room;
  room.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1.5e-4));
  const auto pitchOf = [](const RoomMap& r) { return std::abs(std::asin(std::clamp(-r.Base(1)->worldFromBase.rotation()(1, 2), -1.0, 1.0))); };
  const double still = 9 * kRadiansPerDegree;
  double t = 100;
  for (; t < 220; t += 0.01) { room.Advance(t); room.RefineOriginTilt(1, {still, 0}, 1e-6, t, false, "still"); }
  EXPECT_NEAR(pitchOf(room), still, 0.05 * kRadiansPerDegree);
  EXPECT_EQ(room.Base(1)->levelSamples, 0);
  EXPECT_FALSE(room.LevelSettled());
  for (; t < 230; t += 0.01) {
    room.Advance(t);
    room.RefineOriginTilt(1, {still, 0}, 1e-6, t, false, "still");
    room.RefineOriginTilt(1, {0.0, 0}, 1e-6, t, true, "worn");
  }
  EXPECT_LT(pitchOf(room), 0.05 * kRadiansPerDegree);
  const int samples = room.Base(1)->levelSamples;
  EXPECT_GT(samples, 0);
  for (; t < 500; t += 0.01) { room.Advance(t); room.RefineOriginTilt(1, {still, 0}, 1e-6, t, false, "still"); }
  EXPECT_EQ(room.Base(1)->levelSamples, samples);
  EXPECT_LT(pitchOf(room), 0.05 * kRadiansPerDegree);
}

TEST(RoomMap, TheLevelIsTheMiddleOfTheDevicesEstimates) {
  const auto pitchOf = [](const RoomMap& r) { return std::abs(std::asin(std::clamp(-r.Base(1)->worldFromBase.rotation()(1, 2), -1.0, 1.0))); };
  const double still = 10 * kRadiansPerDegree, moving = 1 * kRadiansPerDegree;
  RoomMap three;
  three.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(three.EstablishOrigin(1, {0.0, 0.0}, 1.5e-4));
  for (double t = 100; t < 160; t += 0.01) {
    three.Advance(t);
    three.RefineOriginTilt(1, {still, 0}, 1e-6, t, true, "still");
    three.RefineOriginTilt(1, {moving, 0}, 1e-6, t, true, "left");
    three.RefineOriginTilt(1, {moving + 0.002, 0}, 1e-6, t, true, "right");
  }
  EXPECT_NEAR(pitchOf(three), moving, 0.003);
  RoomMap two;
  two.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(two.EstablishOrigin(1, {0.0, 0.0}, 1.5e-4));
  for (double t = 100; t < 160; t += 0.01) {
    two.Advance(t);
    two.RefineOriginTilt(1, {still, 0}, 1e-6, t, true, "still");
    two.RefineOriginTilt(1, {moving, 0}, 1e-6, t, true, "moving");
  }
  EXPECT_NEAR(pitchOf(two), moving, 1e-4) << "the one nearer the origin's own level";
}

TEST(RoomMap, AStationTheRoomIsSureOfLevelsItToo) {
  const double tilt = 2 * kRadiansPerDegree;
  RoomMap room;
  room.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1.5e-4));
  room.OnBaseSeen(Config(2), {});
  const Eigen::Isometry3d at = Pose(3, 0.5, -2, 40);
  room.ApplySolved(2, at, 1e-6, 1e-7, 12, 1e-4);
  ASSERT_NE(room.Base(2), nullptr);
  ASSERT_FALSE(RoomMap::Locked(*room.Base(2)));
  const auto turned = [&] { return Eigen::AngleAxisd(room.Base(1)->worldFromBase.rotation()).angle(); };
  double t = 100;
  for (; t < 130; t += 0.01) {
    room.Advance(t);
    room.RefineOriginTilt(2, {tilt, 0}, 1e-6, t, true, "dev");
  }
  EXPECT_EQ(turned(), 0.0);
  room.ApplySolved(2, at, 1e-6, 1e-7, 150, 1e-4);
  ASSERT_TRUE(RoomMap::Locked(*room.Base(2)));
  for (; t < 160; t += 0.01) {
    room.Advance(t);
    room.RefineOriginTilt(2, {tilt, 0}, 1e-6, t, true, "dev");
  }
  EXPECT_NEAR(turned(), tilt, 1e-4);
}

TEST(RoomMap, KeepsA2StationsChannelAcrossARestart) {
  RoomMap room;
  BaseConfig config = Config(7);
  config.hardwareVersion = 15;
  config.model = 2;
  BaseDynamicState dynamic;
  dynamic.sobChannel = 4;
  room.OnBaseSeen(config, dynamic);
  room.OnBaseSeen(config, {});  // seen again without a channel: the last one is kept
  const std::string path = ::testing::TempDir() + "sob_channel_room.json";
  ASSERT_TRUE(room.Save(path));
  RoomMap restarted;
  ASSERT_TRUE(restarted.Load(path));
  ASSERT_TRUE(restarted.KnownConfigs().count(7));
  EXPECT_EQ(restarted.KnownConfigs().at(7).second.sobChannel, 4);
}

TEST(RoomMap, LearnsRefinesAndRelearnsBases) {
  RoomMap room;
  room.OnBaseSeen(Config(1), {});
  ASSERT_NE(room.Active(), nullptr);
  EXPECT_TRUE(room.Empty());
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
  EXPECT_FALSE(room.EstablishOrigin(2, {0.0, 0.0}, 1e-6));  // only for an empty room
  const Eigen::Isometry3d worldFrom2 = Pose(3, 0.5, -2, 40);
  const Eigen::Isometry3d altFromPrimary = worldFrom2.inverse() * room.Base(1)->worldFromBase;
  room.Observe("dev", 1, 2, altFromPrimary, 1e-5, 1e-6, 0.0);
  ASSERT_NE(room.Base(2), nullptr);
  EXPECT_TRUE(room.Base(2)->worldFromBase.isApprox(worldFrom2, 1e-9));
  // Observations closer than 0.5 s from the same device are rate limited.
  const uint64_t revision = room.Revision();
  room.Observe("dev", 1, 2, altFromPrimary, 1e-5, 1e-6, 0.1);
  EXPECT_EQ(room.Revision(), revision);
  // Small disagreements are blended in, the origin never moves.
  const Eigen::Isometry3d shifted = Pose(3.02, 0.5, -2, 40);
  for (int i = 0; i < 50; ++i) room.Observe("dev", 1, 2, shifted.inverse(), 1e-5, 1e-6, 1.0 + i);
  EXPECT_NEAR(room.Base(2)->worldFromBase.translation().x(), 3.02, 0.005);
  EXPECT_TRUE(room.Base(1)->worldFromBase.isApprox(Eigen::Isometry3d::Identity()));
  // A base that keeps disagreeing by > 10 cm, seen by one device only, is not
  // overwritten (that device may be the one that is wrong): it is marked uncertain and
  // left to the room solver.
  const Eigen::Isometry3d moved = Pose(4, 0.5, -2, 40);
  for (int i = 0; i < 10; ++i) room.Observe("dev", 1, 2, moved.inverse(), 1e-5, 1e-6, 100.0 + i);
  EXPECT_NEAR(room.Base(2)->worldFromBase.translation().x(), 3.02, 0.01);
  EXPECT_GE(room.Base(2)->positionVariance, 3 * 0.01 * 0.01);
  // A primary that is not in the map is located from a known alternate base.
  room.Observe("dev2", 3, 2, Pose(0, 0, 1, 0), 1e-5, 1e-6, 300.0);
  ASSERT_NE(room.Base(3), nullptr);
  EXPECT_TRUE(room.Base(3)->worldFromBase.isApprox(room.Base(2)->worldFromBase * Pose(0, 0, 1, 0), 1e-9));
}

// A room saved while its origin stood upright (A101B835 on 2026-10-18: lighthousedb.json
// gravity [0.024, -1.0, -0.008]), the base remounted at its usual tilt ([0.128, -0.738,
// 0.663]) before the next session: that session re-levels the room from the base's
// accelerometer, keeping the bases' layout, and relearns the others when its reset
// count says it was power cycled.
// By default a turned origin makes the stored room stale: a new room is learned (the
// headset otherwise fought the old layout: teststill, 2026-10-23).
// A well-placed base is locked: solves far off don't move it; only its accelerometer
// turning (a bump) lets the solver re-place it.
TEST(RoomMap, LockedBaseMovesOnlyWhenBumped) {
  RoomMap room;
  BaseDynamicState level;
  level.accelDir = {0.f, 1.f, 0.f};
  room.OnBaseSeen(Config(1), level);
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
  room.OnBaseSeen(Config(2), level);
  const Eigen::Isometry3d at = Pose(3, 0.5, -2, 40);
  room.ApplySolved(2, at, 1e-6, 1e-7, 150, 1e-4);  // placed from 150 keyframes
  ASSERT_TRUE(RoomMap::Locked(*room.Base(2)));
  const Eigen::Isometry3d away = Eigen::Translation3d(0.3, 0, 0) * at;
  for (int i = 0; i < 5; ++i) room.ApplySolved(2, away, 1e-6, 1e-7, 150, 1e-4);
  EXPECT_TRUE(room.Base(2)->worldFromBase.isApprox(at, 1e-9));
  BaseDynamicState turned;
  turned.accelDir = {0.f, 0.94f, 0.34f};  // 20 deg
  room.OnBaseSeen(Config(2), turned);
  room.OnBaseSeen(Config(2), turned);
  EXPECT_FALSE(RoomMap::Locked(*room.Base(2)));
  room.ApplySolved(2, away, 1e-6, 1e-7, 80, 1e-4);  // re-placed from enough keyframes (>= 40, 80 from one device)
  EXPECT_NEAR(room.Base(2)->worldFromBase.translation().x(), away.translation().x(), 1e-6);
}

// Stations relearned together can be tied to the rest of the room by each other alone, and a solve then turns them as
// one. Their accelerometers say they didn't turn.
TEST(RoomMap, StationsRelearnedTogetherAreNotPlacedOffTheirAccelerometers) {
  RoomMap room;
  BaseDynamicState level;
  level.accelDir = {0.f, 1.f, 0.f};
  room.OnBaseSeen(Config(1), level);
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
  room.OnBaseSeen(Config(2), level);
  room.OnBaseSeen(Config(3), level);
  const Eigen::Isometry3d at2 = Pose(3, 0.5, -2, 40), at3 = Pose(-3, 0.5, -2, -40);
  room.ApplySolved(2, at2, 1e-6, 1e-7, 150, 1e-4);
  room.ApplySolved(3, at3, 1e-6, 1e-7, 150, 1e-4);
  const auto tilted = [](double degrees, const Eigen::Isometry3d& pose) {
    return Eigen::AngleAxisd(degrees * kRadiansPerDegree, Eigen::Vector3d::UnitX()) * pose;
  };
  room.Bump(2, "test");
  room.Bump(3, "test");
  for (int i = 0; i < 3; ++i) room.ApplySolved(2, tilted(20, at2), 1e-6, 1e-7, 20, 1e-4);
  EXPECT_TRUE(room.Base(2)->worldFromBase.isApprox(at2, 1e-9));
  room.ApplySolved(2, tilted(20, at2), 1e-6, 1e-7, 80, 1e-4);
  EXPECT_TRUE(room.Base(2)->worldFromBase.isApprox(at2, 1e-9));
  room.ApplySolved(2, tilted(5, at2), 1e-6, 1e-7, 80, 1e-4);
  EXPECT_TRUE(room.Base(2)->worldFromBase.isApprox(tilted(5, at2), 1e-9));
  // One that isn't being relearned, or is relearned alone, is where the light puts it: its accelerometer's reading may
  // be from before it was turned.
  for (int i = 0; i < 3; ++i) room.ApplySolved(2, tilted(20, at2), 1e-6, 1e-7, 20, 1e-4);
  EXPECT_TRUE(room.Base(2)->worldFromBase.isApprox(tilted(20, at2), 1e-9));
  room.Bump(2, "test");
  room.ApplySolved(2, at2, 1e-6, 1e-7, 80, 1e-4);
  ASSERT_TRUE(room.Base(2)->worldFromBase.isApprox(at2, 1e-9));
  room.ApplySolved(3, tilted(20, at3), 1e-6, 1e-7, 80, 1e-4);
  EXPECT_TRUE(room.Base(3)->worldFromBase.isApprox(tilted(20, at3), 1e-9));
}

// A base's gravity at the first start of a day differs a little from the one saved warm the session
// before (standby, temperature): 1.3 deg re-learned a base at every first start. A real turn while
// nothing ran still counts, and within a session the tight threshold still applies.
TEST(RoomMap, SmallTurnAgainstSavedGravityIsNotABump) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-coldstart-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  const auto tilted = [](double deg) {
    BaseDynamicState d;
    const double r = deg * kRadiansPerDegree;
    d.accelDir = {0.f, float(std::cos(r)), float(std::sin(r))};
    d.sysUnlockCount = 7;
    return d;
  };
  {
    RoomMap r;
    r.OnBaseSeen(Config(1), tilted(0));
    ASSERT_TRUE(r.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
    r.OnBaseSeen(Config(2), tilted(0));
    r.ApplySolved(2, Pose(3, 0.5, -2, 40), 1e-6, 1e-7, 150, 1e-4);
    ASSERT_TRUE(RoomMap::Locked(*r.Base(2)));
    ASSERT_TRUE(r.Save(path));
  }
  const auto bumped = [](RoomMap& r) {
    for (const auto& line : r.TakeLogs()) if (line.find("knocked") != std::string::npos) return true;
    return false;
  };
  {
    RoomMap r;  // first start: 1.3 deg off the saved gravity
    ASSERT_TRUE(r.Load(path));
    r.OnBaseSeen(Config(1), tilted(0));
    for (int i = 0; i < 3; ++i) r.OnBaseSeen(Config(2), tilted(1.3));
    EXPECT_FALSE(bumped(r));
    EXPECT_FALSE(RoomMap::Locked(*r.Base(2)));   // loosened (SmallTurnKeepsTheSavedLevel), not relearned
    EXPECT_FALSE(r.Base(2)->relearn);
    for (int i = 0; i < 2; ++i) r.OnBaseSeen(Config(2), tilted(3.0));   // then knocked in the session: 1.7 deg
    EXPECT_TRUE(bumped(r));
  }
  {
    RoomMap r;  // turned 5 deg while nothing ran
    ASSERT_TRUE(r.Load(path));
    r.OnBaseSeen(Config(1), tilted(0));
    for (int i = 0; i < 2; ++i) r.OnBaseSeen(Config(2), tilted(5.0));
    EXPECT_TRUE(bumped(r));
  }
  std::filesystem::remove(path);
}

// Moved a little while nothing ran: 1.4 deg reads like a cold base, so it isn't relearned, but it's
// loosened so the room solver can follow it, and the saved level is kept rather than replaced by the new
// reading (which would hide the move from the next session). Close to the saved level, nothing changes.
TEST(RoomMap, SmallTurnKeepsTheSavedLevel) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-keptlevel-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  const auto tilted = [](double deg) {
    BaseDynamicState d;
    const double r = deg * kRadiansPerDegree;
    d.accelDir = {0.f, float(std::cos(r)), float(std::sin(r))};
    d.sysUnlockCount = 7;
    return d;
  };
  const auto savedTilt = [&] {
    RoomMap r;
    EXPECT_TRUE(r.Load(path));
    const auto& g = r.KnownConfigs().at(2u).second.accelDir;
    return std::atan2(double(g[2]), double(g[1])) * kDegreesPerRadian;
  };
  {
    RoomMap r;
    r.OnBaseSeen(Config(1), tilted(0));
    ASSERT_TRUE(r.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
    r.OnBaseSeen(Config(2), tilted(0));
    r.ApplySolved(2, Pose(3, 0.5, -2, 40), 1e-6, 1e-7, 150, 1e-4);
    ASSERT_TRUE(RoomMap::Locked(*r.Base(2)));
    ASSERT_TRUE(r.Save(path));
  }
  {
    RoomMap r;  // 1.4 deg off: loosened, its saved level kept
    ASSERT_TRUE(r.Load(path));
    r.OnBaseSeen(Config(1), tilted(0));
    for (int i = 0; i < 3; ++i) r.OnBaseSeen(Config(2), tilted(1.4));
    bool logged = false, knocked = false;
    for (const auto& line : r.TakeLogs()) {
      logged |= line.find("off the saved one") != std::string::npos;
      knocked |= line.find("knocked") != std::string::npos;
    }
    EXPECT_TRUE(logged);
    EXPECT_FALSE(knocked);
    EXPECT_FALSE(RoomMap::Locked(*r.Base(2)));
    ASSERT_TRUE(r.Save(path));
  }
  EXPECT_NEAR(savedTilt(), 0.0, 0.01);
  {
    RoomMap r;  // next session, still 1.4 deg off the level its pose was learned at: noticed again
    ASSERT_TRUE(r.Load(path));
    r.OnBaseSeen(Config(1), tilted(0));
    for (int i = 0; i < 3; ++i) r.OnBaseSeen(Config(2), tilted(1.4));
    bool logged = false;
    for (const auto& line : r.TakeLogs()) logged |= line.find("off the saved one") != std::string::npos;
    EXPECT_TRUE(logged);
  }
  {
    RoomMap r;  // re-placed after a bump: its level now goes with its new pose
    ASSERT_TRUE(r.Load(path));
    r.OnBaseSeen(Config(1), tilted(0));
    for (int i = 0; i < 2; ++i) r.OnBaseSeen(Config(2), tilted(5.0));
    r.ApplySolved(2, Pose(3.03, 0.5, -2, 41), 1e-6, 1e-7, 150, 1e-4, 2);
    ASSERT_FALSE(r.Base(2)->relearn);
    ASSERT_TRUE(r.Save(path));
  }
  EXPECT_NEAR(savedTilt(), 5.0, 0.05);
  {
    RoomMap r;  // close to the saved level: still locked, and this reading is saved
    ASSERT_TRUE(r.Load(path));
    r.OnBaseSeen(Config(1), tilted(0));
    r.ApplySolved(2, Pose(3.03, 0.5, -2, 41), 1e-6, 1e-7, 150, 1e-4, 2);
    for (int i = 0; i < 3; ++i) r.OnBaseSeen(Config(2), tilted(5.4));
    for (const auto& line : r.TakeLogs()) EXPECT_EQ(line.find("off the saved one"), std::string::npos) << line;
    ASSERT_TRUE(r.Save(path));
  }
  EXPECT_NEAR(savedTilt(), 5.4, 0.05);
  std::filesystem::remove(path);
}

TEST(RoomMap, TurnedOriginStartsANewRoom) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-stale-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  const Eigen::Vector3d upright(0.024, -1.0, -0.008), mounted(0.128, -0.738, 0.663);
  BaseDynamicState saved, live;
  saved.accelDir = {float(upright.x()), float(upright.y()), float(upright.z())};
  live.accelDir = {float(mounted.x()), float(mounted.y()), float(mounted.z())};
  saved.sysUnlockCount = live.sysUnlockCount = 13;
  {
    RoomMap room;
    room.OnBaseSeen(Config(1), saved);
    ASSERT_TRUE(room.EstablishOrigin(1, TiltFromUp(upright), 1e-6));
    room.Observe("dev", 1, 2, Pose(3, 0.5, -2, 40).inverse() * room.Base(1)->worldFromBase, 1e-5, 1e-6, 0.0);
    ASSERT_TRUE(room.Save(path));
  }
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(1), live);
  ASSERT_NE(room.Active(), nullptr);
  EXPECT_TRUE(room.Empty());
  EXPECT_EQ(room.Base(2), nullptr);
  bool said = false;
  for (const auto& line : room.TakeLogs()) said |= line.find("is stale") != std::string::npos;
  EXPECT_TRUE(said);
  // An origin that kept its tilt keeps its room.
  RoomMap same;
  {
    RoomMap r;
    r.OnBaseSeen(Config(1), saved);
    ASSERT_TRUE(r.EstablishOrigin(1, TiltFromUp(upright), 1e-6));
    ASSERT_TRUE(r.Save(path));
  }
  ASSERT_TRUE(same.Load(path));
  std::filesystem::remove(path);
  same.OnBaseSeen(Config(1), saved);
  EXPECT_FALSE(same.Empty());
}

TEST(RoomMap, PowerCycledOriginKeepsTheOthersLoosely) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-relevel-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  const Eigen::Vector3d upright(0.024, -1.0, -0.008), mounted(0.128, -0.738, 0.663);
  BaseDynamicState saved, live;
  saved.accelDir = {float(upright.x()), float(upright.y()), float(upright.z())};
  saved.sysUnlockCount = 13;
  live.accelDir = {float(mounted.x()), float(mounted.y()), float(mounted.z())};
  live.sysUnlockCount = 13;
  // A power-cycled origin (new reset count: rotor locks since power-up, not a move): the
  // others' places are kept with little weight, not thrown away; a level that agrees
  // with the accelerometer isn't touched.
  Eigen::Isometry3d level, kept;
  {
    RoomMap r;
    r.OnBaseSeen(Config(1), live);
    ASSERT_TRUE(r.EstablishOrigin(1, TiltFromUp(mounted), 1.5e-4));
    r.Observe("dev", 1, 2, Pose(3, 0.5, -2, 40).inverse() * r.Base(1)->worldFromBase, 1e-5, 1e-6, 0.0);
    level = r.Base(1)->worldFromBase;
    ASSERT_NE(r.Base(2), nullptr);
    kept = r.Base(2)->worldFromBase;
    ASSERT_TRUE(r.Save(path));
  }
  RoomMap again;
  ASSERT_TRUE(again.Load(path));
  std::filesystem::remove(path);
  BaseDynamicState reset = live;
  reset.sysUnlockCount = 14;
  again.OnBaseSeen(Config(1), reset);
  EXPECT_TRUE(again.Base(2)->worldFromBase.isApprox(kept, 1e-6));
  EXPECT_GE(again.Base(2)->positionVariance, 3e-4);
  EXPECT_LE(again.Base(2)->observations, 30);
  EXPECT_TRUE(again.TakeRelearned().empty());
  ASSERT_NE(again.Base(1), nullptr);
  EXPECT_TRUE(again.Base(1)->worldFromBase.isApprox(level, 1e-9));
}

// A hand behind the body: no light at all for 1.5 s. The device coasts on its IMU and
// keeps its track (the stock 2 s optical timeout), then resets keeping its calibration.
// It used to be reset after 0.5 s with the calibration discarded: the inertial advance
// moves the filter past the newest pulse, which read as a receiver's new epoch.
TEST(DeviceRecovery, OcclusionCoastsForTheStockTimeoutAndKeepsCalibration) {
  TrackedObjectModel model;
  model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                  {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
  model.normals.assign(6, {0, 0, 1});
  for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
  RoomMap room;
  DeviceTracker tracker("LHR-HIDDEN", model, &room);
  BaseConfig base;
  base.valid = true; base.serial = 1; base.cal.assign(14, 0.0);
  tracker.OnBaseConfig(base, {});
  LighthouseDirect::Seed seed;
  seed.base = 1; seed.calibrated = true; seed.time = 10.0;
  seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).SeedPose(seed));
  for (double t = 10.05; t < 11.9; t += 0.05) {
    DeviceTrackerTestAccess::Check(tracker, t);
    ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped()) << "reset " << t - 10 << " s into the occlusion";
  }
  DeviceTrackerTestAccess::Check(tracker, 12.1);
  EXPECT_FALSE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_TRUE(DeviceTrackerTestAccess::HasCarry(tracker));
  bool timeout = false;
  for (const auto& line : tracker.TakeLogs()) {
    timeout |= line.find("no optical samples") != std::string::npos;
    EXPECT_EQ(line.find("no forward light"), std::string::npos) << line;
  }
  EXPECT_TRUE(timeout);

  // A new epoch (power cycle): light keeps arriving timestamped behind the filter.
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).SeedPose(seed));
  for (int i = 0; i < 1000; ++i) tracker.OnPulse({0.001 * i, 1e-5, i % 6});
  DeviceTrackerTestAccess::Check(tracker, 10.2);
  EXPECT_FALSE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  bool epoch = false;
  for (const auto& line : tracker.TakeLogs()) epoch |= line.find("no forward light") != std::string::npos;
  EXPECT_TRUE(epoch);
}

// A tracker under a blanket: with holdCoveredTrackers, the 2 s no-light reset or a refused-light reset keeps its output
// valid, held in place and turned by its gyro with the carried calibration, until the cap, an IMU gap,
// a clipped gyro sample or the IMU turned off; light coming back glides from the held pose.
TEST(DeviceRecovery, CoveredTrackerHoldsOnItsGyro) {
  using A = DeviceTrackerTestAccess;
  TrackedObjectModel model;
  model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                  {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
  model.normals.assign(6, {0, 0, 1});
  for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
  RoomMap room;
  room.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
  constexpr double kRate = 0.5 * M_PI / 180, kBias = 0.01;  // rad/s: the turn, and the gyro's bias
  // Tracked until 10 s, dark since: the stock timeout resets it at 12.1 s.
  auto lit = [&](bool hold, bool calibrated = true, double cap = 10) {
    auto t = std::make_unique<DeviceTracker>("LHR-COVERED", model, &room);
    t->OnBaseConfig(Config(1), {});
    t->SetHoldDark(hold, cap);
    LighthouseDirect::Seed seed;
    seed.base = 1; seed.calibrated = calibrated; seed.time = 10.0;
    seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);
    EXPECT_TRUE(A::Core(*t).SeedPose(seed));
    A::Filter(*t).x[19] = kBias;  // carried with the calibration
    return t;
  };
  auto covered = [&](bool hold, bool calibrated, double cap = 10) {
    auto t = lit(hold, calibrated, cap);
    A::Check(*t, 11.9);
    A::UpdateOutput(*t);
    EXPECT_TRUE(t->Output().valid);
    // dark ~2 s, coasting before the reset: reported as tracking only with the hold on
    EXPECT_EQ(t->Output().result, hold ? TrackingResult::RunningOk : TrackingResult::RunningOutOfRange);
    A::Check(*t, 12.1);
    EXPECT_FALSE(A::Core(*t).Bootstrapped());
    return t;
  };
  // 1 kHz, turning about the IMU's z at `rate`, the accelerometer reading `up` (shaken +-`shake` in x); the
  // output updated every 10 ms.
  auto imu = [&](DeviceTracker& t, double from, double to, uint32_t saturated = 0, double rate = 0.5 * M_PI / 180 /* kRate */, double shake = 0,
                 Eigen::Vector3d up = {0, 9.81, 0}) {
    for (int k = 1; from + 0.001 * k <= to + 1e-9; ++k) {
      ImuSample s;
      s.time = from + 0.001 * k;
      s.gyro = {kBias, 0, rate};
      s.accel = {up.x() + (k % 2 ? shake : -shake), up.y(), up.z()};
      s.saturated = saturated;
      t.OnImu(s);
      if (k % 10 == 0) A::UpdateOutput(t);
    }
    A::UpdateOutput(t);
  };
  auto logged = [](DeviceTracker& t, const char* text) {
    bool found = false;
    for (const auto& line : t.TakeLogs()) found |= line.find(text) != std::string::npos;
    return found;
  };
  auto angle = [](const Eigen::Isometry3d& a, const Eigen::Matrix3d& b) {
    return Eigen::AngleAxisd(Eigen::Quaterniond(a.rotation()).conjugate() * Eigen::Quaterniond(b)).angle();
  };

  {  // a reacquire (seeded at update 201) refreshes the calm calibration again; it used to wait out the old count
    auto t = lit(false);
    A::Filter(*t).updateCount = 50000;
    A::Check(*t, 10.5);
    ASSERT_TRUE(A::Calm(*t).has_value());
    A::Filter(*t).updateCount = 201;
    A::Check(*t, 10.6);
    A::Filter(*t).updateCount = 301;
    A::Check(*t, 10.7);
    EXPECT_EQ(A::Calm(*t)->updateCount, 301u);
  }
  {  // flew off: light refused for 0.5 s resets the filter, and the hold keeps the shown pose
    auto t = lit(true);
    A::UpdateOutput(*t);
    ASSERT_TRUE(t->Output().valid);
    const Eigen::Isometry3d shown = t->Output().worldFromImu;
    A::SetRefusedLit(*t, 8);
    A::Check(*t, 10.6);
    A::UpdateOutput(*t);
    EXPECT_FALSE(A::Core(*t).Bootstrapped());
    ASSERT_TRUE(t->CoveredHold().has_value());
    EXPECT_TRUE(logged(*t, "flew off: holding the pose on the gyro"));
    EXPECT_TRUE(t->Output().valid);
    EXPECT_LT((t->Output().worldFromImu.translation() - shown.translation()).norm(), 1e-9);
    EXPECT_LT(angle(t->Output().worldFromImu, shown.rotation()), 1e-9);
    t->SetHoldDark(false, 10);
    EXPECT_TRUE(logged(*t, "flew off: hold ended (turned off)"));
  }
  {  // the whole turn shows; valid, coasting, in place, deviceTime advancing; ends at the 10 s cap
    auto t = covered(true, true);
    ASSERT_TRUE(t->CoveredHold().has_value());
    EXPECT_TRUE(logged(*t, "covered: holding the pose on the gyro"));
    A::UpdateOutput(*t);
    const Eigen::Isometry3d start = t->Output().worldFromImu;
    imu(*t, 12.1, 20.1);
    const TrackerOutput o = t->Output();
    EXPECT_TRUE(o.valid);
    EXPECT_EQ(o.state, TrackingState::Coasting);
    EXPECT_EQ(o.result, TrackingResult::RunningOk);  // games freeze out-of-range trackers
    EXPECT_NEAR(o.deviceTime, 20.1, 1e-6);
    EXPECT_NEAR(o.holdLeft, 2.0, 0.01);  // of the 10 s cap, held since 12.1 s (the overlay's countdown)
    EXPECT_LT((o.worldFromImu.translation() - start.translation()).norm(), 1e-9);
    EXPECT_TRUE(o.velocity.isZero() && o.angularVelocity.isZero() && o.coverage.empty());
    const Eigen::Matrix3d turned = start.rotation() * Eigen::AngleAxisd(8 * kRate, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    EXPECT_LT(angle(o.worldFromImu, turned), 1e-4) << "turned " << angle(o.worldFromImu, start.rotation()) * 180 / M_PI << " deg";
    imu(*t, 20.1, 22.05);
    EXPECT_TRUE(t->CoveredHold().has_value());
    imu(*t, 22.05, 22.2);
    EXPECT_FALSE(t->CoveredHold().has_value());
    EXPECT_FALSE(t->Output().valid);
    EXPECT_EQ(t->Output().holdLeft, 0);
    EXPECT_TRUE(logged(*t, "covered: hold ended (time limit)"));
  }
  {  // a 0.2 s IMU gap is turned across
    auto t = covered(true, true);
    A::UpdateOutput(*t);
    const Eigen::Isometry3d start = t->Output().worldFromImu;
    imu(*t, 12.1, 13.0);
    imu(*t, 13.2, 14.0);
    ASSERT_TRUE(t->CoveredHold().has_value());
    const Eigen::Matrix3d turned = start.rotation() * Eigen::AngleAxisd(1.9 * kRate, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    EXPECT_LT(angle(t->Output().worldFromImu, turned), 1e-4);
  }
  {  // a 0.3 s IMU gap ends it
    auto t = covered(true, true);
    imu(*t, 12.1, 13.0);
    ASSERT_TRUE(t->CoveredHold().has_value());
    imu(*t, 13.299, 13.3);
    EXPECT_FALSE(t->CoveredHold().has_value());
    EXPECT_FALSE(t->Output().valid);
    EXPECT_TRUE(logged(*t, "hold ended (IMU gap)"));
  }
  {  // a clipped gyro sample ends it
    auto t = covered(true, true);
    imu(*t, 12.1, 12.5);
    ASSERT_TRUE(t->CoveredHold().has_value());
    imu(*t, 12.5, 12.501, 0x20);
    EXPECT_FALSE(t->CoveredHold().has_value());
    EXPECT_FALSE(t->Output().valid);
    EXPECT_TRUE(logged(*t, "hold ended (gyro clipped)"));
  }
  {  // no carried calibration: no hold
    auto t = covered(true, false);
    EXPECT_FALSE(A::HasCarry(*t));
    EXPECT_FALSE(t->CoveredHold().has_value());
    imu(*t, 12.1, 12.2);
    EXPECT_FALSE(t->Output().valid);
  }
  {  // the setting off: as before
    auto t = covered(false, true);
    EXPECT_TRUE(A::HasCarry(*t));
    EXPECT_FALSE(t->CoveredHold().has_value());
    imu(*t, 12.1, 12.2);
    EXPECT_FALSE(t->Output().valid);
  }
  {  // the IMU turned off ends it
    auto t = covered(true, true);
    imu(*t, 12.1, 12.5);
    t->SetImuDisabled(true);
    EXPECT_FALSE(t->CoveredHold().has_value());
    EXPECT_TRUE(logged(*t, "hold ended (IMU disabled)"));
  }
  {  // light back: the output starts at the held pose
    auto t = covered(true, true);
    imu(*t, 12.1, 14.1);
    const Eigen::Isometry3d held = t->Output().worldFromImu;
    LighthouseDirect::Seed seed;
    seed.base = 1; seed.calibrated = true; seed.time = 14.1;
    seed.baseFromImu.translation() = Eigen::Vector3d(0.03, 0.04, -2);
    ASSERT_TRUE(A::Core(*t).SeedPose(seed));
    A::UpdateOutput(*t);
    EXPECT_FALSE(t->CoveredHold().has_value());
    EXPECT_TRUE(logged(*t, "hold ended (light back, correction 5.0 cm (4.0 cm up) 1.0 deg, plain hold 5.0 cm)"));
    const TrackerOutput o = t->Output();
    EXPECT_TRUE(o.valid);
    EXPECT_LT((o.worldFromImu.translation() - held.translation()).norm(), 1e-9);
    EXPECT_LT(angle(o.worldFromImu, held.rotation()), 1e-9);
  }
  {  // moved while held (covered legs): the output follows, and light back glides from there
    auto t = covered(true, true);
    imu(*t, 12.1, 14.1);
    const auto hold = t->CoveredHold();
    ASSERT_TRUE(hold);
    const Eigen::Vector3d moved = hold->first.translation() + Eigen::Vector3d(0.04, 0, 0);
    t->MoveHeld(moved);
    EXPECT_LT((t->Output().worldFromImu.translation() - moved).norm(), 1e-12);
    EXPECT_LT((t->CoveredHold()->second.translation() - moved).norm(), 1e-12);
    EXPECT_LT((t->CoveredHold()->first.translation() - hold->first.translation()).norm(), 1e-12);  // the start stays
    LighthouseDirect::Seed seed;
    seed.base = 1; seed.calibrated = true; seed.time = 14.1;
    seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);  // where it was covered
    ASSERT_TRUE(A::Core(*t).SeedPose(seed));
    A::UpdateOutput(*t);
    // light back where it was covered: the plain hold would have been right
    EXPECT_TRUE(logged(*t, "hold ended (light back, correction 4.0 cm (0.0 cm up) 1.0 deg, plain hold 0.0 cm)"));
    EXPECT_LT((t->Output().worldFromImu.translation() - moved).norm(), 1e-9);
    EXPECT_FALSE(t->CoveredHold());
    t->MoveHeld(hold->first.translation());  // not held: does nothing
    EXPECT_LT((t->Output().worldFromImu.translation() - moved).norm(), 1e-9);
  }
  {  // moved over 5 cm in one step (a late pickup, a pivot changing): the output glides there, as light coming back does
    auto t = covered(true, true);
    imu(*t, 12.1, 14.1);
    const Eigen::Vector3d start = t->CoveredHold()->first.translation(), moved = start + Eigen::Vector3d(0.2, 0, 0);
    t->MoveHeld(moved);
    EXPECT_LT((t->Output().worldFromImu.translation() - start).norm(), 1e-12);  // no jump
    EXPECT_LT((t->CoveredHold()->second.translation() - moved).norm(), 1e-12);
    imu(*t, 14.1, 14.2);
    const double gone = (t->Output().worldFromImu.translation() - start).norm();
    EXPECT_GT(gone, 0.02);
    EXPECT_LT(gone, 0.15);
    t->MoveHeld(moved);  // the session moves it each update; no step, nothing new to glide
    imu(*t, 14.2, 15.2);
    EXPECT_LT((t->Output().worldFromImu.translation() - moved).norm(), 1e-3);
  }
  {  // light back 20 cm away while it lies at rest: the stillness of the hold doesn't pin the old pose
    auto t = covered(true, true);
    imu(*t, 12.1, 14.1, 0, 0);  // at rest past the 0.5 s settle
    const Eigen::Isometry3d held = t->Output().worldFromImu;
    for (int k = 0; k < 200; ++k) {  // 2 s of light (each reseed is light at that time), still
      LighthouseDirect::Seed seed;
      seed.base = 1; seed.calibrated = true; seed.time = 14.1 + 0.01 * k;
      seed.baseFromImu.translation() = Eigen::Vector3d(0.2, 0, -2);
      ASSERT_TRUE(A::Core(*t).SeedPose(seed));
      imu(*t, seed.time, seed.time + 0.01, 0, 0);
    }
    EXPECT_TRUE(logged(*t, "hold ended (light back, correction 20.0 cm"));
    EXPECT_GT((t->Output().worldFromImu.translation() - held.translation()).norm(), 0.15);
  }
  // At rest: the rotation stops, the gyro's bias is learnt, the pose is levelled.
  constexpr double kDeg = M_PI / 180;
  {  // 0.1 deg/s off the carried bias: learnt in 30 s at rest; then shaken (not at rest) it barely turns
    auto t = covered(true, true, 60);
    A::UpdateOutput(*t);
    const Eigen::Isometry3d start = t->Output().worldFromImu;
    imu(*t, 12.1, 42.1, 0, 0.1 * kDeg);
    const Eigen::Isometry3d rested = t->Output().worldFromImu;
    EXPECT_LT(angle(rested, start.rotation()), 0.1 * kDeg);
    imu(*t, 42.1, 52.1, 0, 0.1 * kDeg, 0.5);
    EXPECT_LT(angle(t->Output().worldFromImu, rested.rotation()), 0.1 * kDeg);  // 1 deg unlearnt
    t->SetHoldDark(false, 0);
    std::string ended;
    for (const auto& line : t->TakeLogs()) if (line.find("hold ended") != std::string::npos) ended = line;
    const auto at = ended.find(", rested ");
    ASSERT_NE(at, std::string::npos) << ended;
    EXPECT_NEAR(std::stod(ended.substr(at + 9)), 29.5, 0.5) << ended;  // the 30 s at rest less the 0.5 s settle
  }
  {  // 0.28 deg/s off: learnt only up to 0.2 deg/s
    auto t = covered(true, true, 60);
    imu(*t, 12.1, 42.1, 0, 0.28 * kDeg);
    const Eigen::Isometry3d rested = t->Output().worldFromImu;
    imu(*t, 42.1, 52.1, 0, 0.28 * kDeg, 0.5);
    EXPECT_NEAR(angle(t->Output().worldFromImu, rested.rotation()), 0.8 * kDeg, 0.05 * kDeg);
    t->SetHoldDark(false, 0);
    EXPECT_TRUE(logged(*t, "bias moved 0.20 deg/s"));
  }
  {  // the floor: a steady 0.2 deg/s turn reads as rest (2 deg in 10 s, hardly any shown)
    auto t = covered(true, true, 60);
    A::UpdateOutput(*t);
    const Eigen::Isometry3d start = t->Output().worldFromImu;
    imu(*t, 12.1, 22.1, 0, 0.2 * kDeg);
    EXPECT_LT(angle(t->Output().worldFromImu, start.rotation()), 0.2 * kDeg);
  }
  {  // a 0.5 deg/s turn after rest leaves it: most of the 4 deg shows
    auto t = covered(true, true, 60);
    imu(*t, 12.1, 17.1, 0, 0);
    const Eigen::Isometry3d rested = t->Output().worldFromImu;
    imu(*t, 17.1, 25.1);
    EXPECT_NEAR(angle(t->Output().worldFromImu, rested.rotation()), 4 * kDeg, 0.5 * kDeg);
  }
  {  // 5 deg off level at rest: levelled to the accelerometer within 15 s, the heading kept (once the room's level is settled)
    for (double r = 100; r < 175; r += 0.01) { room.Advance(r); room.RefineOriginTilt(1, {0.0, 0.0}, 1e-6, r); }
    ASSERT_TRUE(room.LevelSettled());
    auto t = covered(true, true, 60);
    A::UpdateOutput(*t);
    const Eigen::Matrix3d start = t->Output().worldFromImu.rotation();
    const Eigen::Vector3d up = start.transpose() * (Eigen::AngleAxisd(5 * kDeg, Eigen::Vector3d::UnitX()) * Eigen::Vector3d::UnitY());
    imu(*t, 12.1, 27.1, 0, 0, 0, 9.81 * up);
    const Eigen::Matrix3d end = t->Output().worldFromImu.rotation();
    EXPECT_LT(std::acos(std::min(1.0, (end * up).y())), 0.5 * kDeg);
    const Eigen::Quaterniond change(end * start.transpose());
    EXPECT_LT(2 * std::abs(std::atan2(change.y(), change.w())), 0.01 * kDeg);  // no turn about world up
  }
  // The slide (slideCoveredDevices; the room's level is settled from here on). 1 kHz, the accelerometer
  // reading gravity plus `a` (world) in the held pose's frame, turning at `w` about the IMU's x (0: at rest).
  auto slid = [&](DeviceTracker& t, double from, double to, Eigen::Vector3d a = Eigen::Vector3d::Zero(), double w = 0) -> Eigen::Vector3d {
    for (int k = 1; from + 0.001 * k <= to + 1e-9; ++k) {
      ImuSample s;
      s.time = from + 0.001 * k;
      s.gyro = {kBias + w, 0, 0};
      const Eigen::Vector3d f = t.CoveredHold()->second.linear().transpose() * (a + Eigen::Vector3d(0, 9.81, 0));
      s.accel = {f.x(), f.y(), f.z()};
      t.OnImu(s);
      if (k % 10 == 0) A::UpdateOutput(t);
    }
    return t.CoveredHold()->second.translation();
  };
  auto slider = [&]() {
    auto t = covered(true, true, 60);
    t->SetHoldDark(true, 60, true);
    return t;
  };
  constexpr double kW = 0.05;  // rad/s: moving, not at rest
  const Eigen::Vector3d push(0.2, 0, 0);
  {  // only after a rest of 4 s or more: none at the start, none after 2 s
    auto t = slider();
    const Eigen::Vector3d p0 = t->CoveredHold()->first.translation();
    EXPECT_LT((slid(*t, 12.1, 13.1, push, kW) - p0).norm(), 1e-12);
    slid(*t, 13.1, 15.1);
    EXPECT_LT((slid(*t, 15.1, 16.1, push, kW) - p0).norm(), 1e-12);
    EXPECT_FALSE(logged(*t, "sliding"));
    t->SetHoldDark(true, 60, false);  // and not unless listed
    slid(*t, 16.1, 21.1);
    EXPECT_LT((slid(*t, 21.1, 22.1, push, kW) - p0).norm(), 1e-12);
  }
  {  // after 5 s at rest, pushed 1 s then coasting: cut off at 1.5 s, at 0.1 + 0.1 m, flat
    auto t = slider();
    const Eigen::Vector3d p0 = slid(*t, 12.1, 17.1);
    slid(*t, 17.1, 18.1, push, kW);
    const Eigen::Vector3d end = slid(*t, 18.1, 20.1, Eigen::Vector3d::Zero(), kW);
    EXPECT_TRUE(logged(*t, "slide ended (time limit) after 1.5 s, moved 20.0 cm, pulled back 0.0 cm"));
    EXPECT_NEAR(end.x() - p0.x(), 0.2, 0.002);
    EXPECT_NEAR(end.y(), p0.y(), 1e-9);
  }
  {  // pushed hard: at most 0.3 m in a slide, 0.5 m from where it was covered, sideways or up
    auto t = slider();
    const Eigen::Vector3d p0 = slid(*t, 12.1, 17.1);
    EXPECT_NEAR((slid(*t, 17.1, 19.1, Eigen::Vector3d(2, 5, 0), kW) - p0).norm(), 0.3, 1e-9);
    slid(*t, 19.1, 27.1);  // the 0.5 s mean and the turn settle first: rest from ~22 s
    EXPECT_NEAR((slid(*t, 27.1, 29.1, Eigen::Vector3d(2, 0, 0), kW) - p0).norm(), 0.5, 1e-9);
  }
  {  // never while the session moves it (covered legs): one writer of the held position
    auto t = slider();
    slid(*t, 12.1, 17.1);
    const Eigen::Vector3d at = slid(*t, 17.1, 17.2, push, kW);
    t->MoveHeld(at);
    EXPECT_LT((slid(*t, 17.2, 18.2, push, kW) - at).norm(), 1e-12);
  }
  {  // rest before 1.5 s: pulled back by half the velocity left times the slide's time, gliding
    auto t = slider();
    const Eigen::Vector3d p0 = slid(*t, 12.1, 17.1);
    slid(*t, 17.1, 17.4, push);  // 0.9 cm, 0.06 m/s left
    // at rest ~0.56 s later (the 0.5 s settle): 4.3 cm out, 0.06 m/s x 0.86 s / 2 = 2.6 cm back
    const Eigen::Vector3d rested = slid(*t, 17.4, 19.4);
    EXPECT_TRUE(logged(*t, "slide ended (rest)"));
    EXPECT_NEAR(rested.x() - p0.x(), 0.017, 0.004);
    EXPECT_LT((t->Output().worldFromImu.translation() - rested).norm(), 0.005);  // glided there
  }
  // Rest while held: the ICM-20602's unfiltered noise (0.37 deg/s, 3.3 mg per axis) at 1 kHz,
  // 20 s covered: at rest, a 0.5 deg/s turn, or sliding 10 cm back and forth each second (no turn).
  auto rested = [&](double rate, double slide) {
    auto t = covered(true, true, 60);
    std::mt19937 rng(7);
    std::normal_distribution<double> gyro(0, 0.37 * kDeg), accel(0, 3.3e-3 * 9.80665);
    for (int k = 1; k <= 20000; ++k) {
      ImuSample s;
      s.time = 12.1 + 0.001 * k;
      const double a = -0.05 * M_PI * M_PI * std::sin(M_PI * (s.time - 12.1)) * slide;  // x = 5 cm sin(pi t)
      s.gyro = {kBias + gyro(rng), gyro(rng), rate + gyro(rng)};
      s.accel = {a + accel(rng), 9.81 + accel(rng), accel(rng)};
      t->OnImu(s);
    }
    t->SetHoldDark(false, 0);
    std::string ended;
    for (const auto& line : t->TakeLogs()) if (line.find("hold ended") != std::string::npos) ended = line;
    const auto at = ended.find(", rested ");
    EXPECT_NE(at, std::string::npos) << ended;
    if (!slide) EXPECT_NE(ended.find("accel noise 3.3 mg"), std::string::npos) << ended;  // the noise, per axis
    return at == std::string::npos ? -1 : std::stod(ended.substr(at + 9)) / 20;
  };
  EXPECT_GE(rested(0, 0), 0.8);  // 5-6% before: the 20 ms mean and its 0.04 m/s/s
  EXPECT_EQ(rested(0.5 * kDeg, 0), 0);
  EXPECT_EQ(rested(0, 1), 0);
}

// Covered legs: a covered knee or foot swings around the joint above it.
TEST(DeviceRecovery, ACoveredHoldEndsInAnotherRoom) {
  using A = DeviceTrackerTestAccess;
  TrackedObjectModel model;
  model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                  {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
  model.normals.assign(6, {0, 0, 1});
  for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
  RoomMap room;
  room.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
  DeviceTracker tracker("LHR-COVERED", model, &room);
  tracker.OnBaseConfig(Config(1), {});
  tracker.SetHoldDark(true, 60);
  LighthouseDirect::Seed seed;
  seed.base = 1; seed.calibrated = true; seed.time = 10.0;
  seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);
  ASSERT_TRUE(A::Core(tracker).SeedPose(seed));
  A::Check(tracker, 11.9);
  A::UpdateOutput(tracker);
  A::Check(tracker, 12.1);
  A::UpdateOutput(tracker);
  ASSERT_TRUE(tracker.CoveredHold().has_value());
  ASSERT_TRUE(tracker.Output().valid);
  room.ForgetAll();
  A::UpdateOutput(tracker);
  EXPECT_FALSE(tracker.CoveredHold().has_value());
  EXPECT_FALSE(tracker.Output().valid);
}

TEST(CoveredLegs, SwingsAroundThePivot) {
  const Eigen::Vector3d knee(0, 0.4, 0), foot(0, 0, 0.1);  // a 41 cm shin: a 90 deg swing moves it 58 cm
  const Eigen::Matrix3d r0 = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Matrix3d bent = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix() * r0;
  // the shin turned 90 deg about the knee's x axis: the foot on that arc
  const Eigen::Vector3d p = CoveredLegPosition(foot, knee, knee, r0, bent);
  EXPECT_LT((p - (knee + Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()) * (foot - knee))).norm(), 1e-12);
  // the knee carried 20 cm, no turn: the foot comes along
  const Eigen::Vector3d shift(0.2, 0, -0.1);
  EXPECT_LT((CoveredLegPosition(foot, knee, knee + shift, r0, r0) - (foot + shift)).norm(), 1e-12);
  // a 180 deg swing of a 1 m leg (2 m away) stops 65 cm from where it was covered
  const Eigen::Vector3d low(0, -1, 0);
  const Eigen::Vector3d clamped = CoveredLegPosition(low, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), r0,
                                                     Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix() * r0);
  EXPECT_NEAR((clamped - low).norm(), 0.65, 1e-12);
  EXPECT_GT(clamped.y(), low.y());  // towards where the swing went
  // the cap is on the swing only: a shoulder carried 0.5 m up while a 30 cm upper arm is raised 90 deg
  const Eigen::Vector3d shoulder(0, 0, 0), elbow(0, -0.3, 0), up(0, 0.5, 0);
  const Eigen::Matrix3d raised = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix() * r0;
  EXPECT_LT((CoveredLegPosition(elbow, shoulder, shoulder + up, r0, raised) - Eigen::Vector3d(0, 0.5, -0.3)).norm(), 1e-12);
  // a pivot picked up late, after the shin turned 90 deg: MoveCoveredLeg starts from the pose at pickup
  // (legStart), so the foot stays put; from the hold's start it would jump to p
  EXPECT_LT((CoveredLegPosition(foot, knee, knee, bent, bent) - foot).norm(), 1e-12);
}

// Which pivot: a foot prefers its knee tracker, and only the waist and an estimated knee need the waist.
TEST(CoveredLegs, PivotChoice) {
  const PivotCandidate none, lit{true, false, false}, heldStill{true, true, false}, heldMoved{true, true, true};
  const auto foot = BodyRole::LeftFoot, knee = BodyRole::RightKnee;
  const auto choice = [](BodyRole role, PivotCandidate waist, PivotCandidate knee) {
    return CoveredPivotChoice(role, {.waist = waist, .knee = knee});
  };
  // a foot follows its lit knee under a held waist; a held knee that the waist moves serves too
  EXPECT_EQ(choice(foot, heldStill, lit), CoveredPivot::Knee);
  EXPECT_EQ(choice(foot, none, lit), CoveredPivot::Knee);
  EXPECT_EQ(choice(foot, lit, heldMoved), CoveredPivot::Knee);
  // a held knee nothing moves: the waist's estimated knee, or the plain hold under a held waist
  EXPECT_EQ(choice(foot, lit, heldStill), CoveredPivot::EstimatedKnee);
  EXPECT_EQ(choice(foot, heldStill, heldStill), CoveredPivot::None);
  // a waist covered and lit again mid-hold: the knee lets go (the pickup cleared) and picks up again late
  EXPECT_EQ(choice(knee, lit, none), CoveredPivot::Waist);
  EXPECT_EQ(choice(knee, heldStill, none), CoveredPivot::None);
  EXPECT_EQ(choice(knee, none, none), CoveredPivot::None);
  EXPECT_EQ(choice(knee, lit, lit), CoveredPivot::Waist);  // a knee has no knee
  // a knee that comes back mid-hold takes over from the estimated one
  EXPECT_EQ(choice(foot, lit, none), CoveredPivot::EstimatedKnee);
  EXPECT_EQ(choice(foot, lit, lit), CoveredPivot::Knee);
  // either way the new pickup starts from the pose at that moment: no jump (SwingsAroundThePivot)

  // the upper body: the chest hangs off the head; the waist off the chest tracker, or nothing
  EXPECT_EQ(CoveredPivotChoice(BodyRole::Chest, {.head = lit}), CoveredPivot::Head);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::Chest, {}), CoveredPivot::None);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::Waist, {.head = lit, .chest = heldMoved}), CoveredPivot::LowerBack);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::Waist, {.head = lit, .chest = heldStill}), CoveredPivot::Pelvis);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::Waist, {.head = lit}), CoveredPivot::Pelvis);  // no chest tracker: not off the head
  EXPECT_EQ(CoveredPivotChoice(BodyRole::Waist, {}), CoveredPivot::Pelvis);  // turns around its own middle
  // an elbow: a shoulder on the chest frame, else the head's; either needs the headset for the neck
  EXPECT_EQ(CoveredPivotChoice(BodyRole::LeftElbow, {.head = lit, .chest = lit}), CoveredPivot::ChestShoulder);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::LeftElbow, {.head = lit, .chest = heldStill}), CoveredPivot::HeadShoulder);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::RightElbow, {.chest = lit}), CoveredPivot::None);
  // a hand: its elbow tracker; a controller also an estimated elbow (with the headset); a wrist tracker nothing else
  EXPECT_EQ(CoveredPivotChoice(BodyRole::LeftHand, {.elbow = heldMoved}), CoveredPivot::Elbow);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::LeftHand, {.head = lit, .chest = lit, .elbow = heldStill}, true), CoveredPivot::ChestElbow);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::RightHand, {.head = lit}, true), CoveredPivot::HeadElbow);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::RightHand, {.chest = lit}, true), CoveredPivot::None);
  EXPECT_EQ(CoveredPivotChoice(BodyRole::RightHand, {.head = lit, .chest = lit}), CoveredPivot::None);
}

// A pivot fixed to its reference: rigid on the chest tracker, or carried by the reference's translation only.
TEST(CoveredLegs, CarriedPoint) {
  const auto pose = [](const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {
    Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
    p.linear() = R;
    p.translation() = t;
    return p;
  };
  // the chest tips 60 deg about the lower back point: that point stays put
  const Eigen::Vector3d back(0, 1.0, 0.05);
  const Eigen::Isometry3d chest0 = pose(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0, 1.4, 0));
  const Eigen::AngleAxisd tip(M_PI / 3, Eigen::Vector3d::UnitX());
  const Eigen::Isometry3d tipped = pose(tip.toRotationMatrix(), back + tip * (chest0.translation() - back));
  EXPECT_LT((CarriedPoint(back, chest0, tipped, true) - back).norm(), 1e-12);
  // the headset turns 90 deg about the head point: a point on it stays put
  const Eigen::Vector3d headPoint(0.3, 1.6, -0.2);
  const Eigen::AngleAxisd turn(M_PI / 2, Eigen::Vector3d::UnitY());
  EXPECT_LT((CarriedPoint(headPoint, pose(Eigen::Matrix3d::Identity(), headPoint), pose(turn.toRotationMatrix(), headPoint), true) - headPoint).norm(), 1e-12);
  // translation only: turning doesn't move it, moving does
  const Eigen::Vector3d shoulder(0.175, 1.4, 0), shift(0.1, -0.2, 0.3);
  EXPECT_LT((CarriedPoint(shoulder, chest0, pose(turn.toRotationMatrix(), chest0.translation() + shift), false) - (shoulder + shift)).norm(), 1e-12);
}

// The left shoulder is on the left (the head's -x) and below the neck base, from the chest frame or the head's.
TEST(CoveredLegs, ShoulderPoint) {
  const Eigen::Vector3d neck(0, 1.5, 0);
  // the head turned 90 deg left (yaw) and nodded 20 deg: its -x in world
  const Eigen::Matrix3d head = (Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(-0.35, Eigen::Vector3d::UnitX())).toRotationMatrix();
  const Eigen::Vector3d leftward = -head.col(0);
  const Eigen::Vector3d fromHead = ShoulderPoint(neck, -head.col(1), -head.col(2), true);
  EXPECT_NEAR((fromHead - neck).dot(leftward), 0.175, 1e-9);
  EXPECT_LT(fromHead.y(), neck.y());
  EXPECT_LT(ShoulderPoint(neck, -head.col(1), -head.col(2), false).dot(leftward), neck.dot(leftward));
  // a chest tracker strapped on turned 90 deg and upside down: only its mounting normal (its head -z) and where it
  // is count; the normal tilted 15 deg, off perpendicular to down
  const Eigen::Vector3d chest(0, 1.25, 0);
  const Eigen::Matrix3d strapped = (Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(0.26, Eigen::Vector3d::UnitX()) *
                                    Eigen::AngleAxisd(M_PI / 2 + M_PI, Eigen::Vector3d::UnitZ())).toRotationMatrix();
  const Eigen::Vector3d fromChest = ShoulderPoint(neck, chest - neck, -strapped.col(2), true, 1, kChestShoulder);
  const Eigen::Vector3d facingLeft = -(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()) * Eigen::Vector3d::UnitX());  // the body faces -x
  EXPECT_NEAR((fromChest - neck).dot(facingLeft), kChestShoulder.side, 1e-9);
  EXPECT_NEAR(fromChest.y(), neck.y() - kChestShoulder.down, 1e-9);
  EXPECT_NEAR((fromChest - neck).dot(Eigen::Vector3d(-1, 0, 0)), kChestShoulder.forward, 1e-9);  // forward is the body's front
  // scaled about the neck base by the body height
  EXPECT_LT((ShoulderPoint(neck, chest - neck, -strapped.col(2), true, 0.9, kChestShoulder) - (neck + 0.9 * (fromChest - neck))).norm(), 1e-12);
}

// The accelerometer's estimate of a covered device: still, it stays; a shift that ends at rest is followed.
TEST(CoveredImu, ShiftThenRest) {
  CoveredImu::Start st;
  st.x[18] = 9.80665;
  st.x[25] = st.x[26] = st.x[27] = 1;
  CoveredImu imu;
  imu.Begin(st);
  // 1 kHz: 1 s still, a 0.35 s push at 2 m/s^2 along x then 0.35 s braking (0.245 m), then 2 s still. Gentler than
  // 1.5 m/s^2 off gravity reads as rest (zvRes: what calibration leaves at rest), as only a perfectly smooth push would.
  double t = 0;
  const auto run = [&](double seconds, double ax) {
    for (const double end = t + seconds; t < end; t += 0.001) imu.Step(t, Eigen::Vector3d(ax, 9.80665, 0), Eigen::Vector3d::Zero(), 0);
  };
  run(1, 0);
  EXPECT_LT(imu.Pose().translation().norm(), 0.005);
  run(0.35, 2);
  run(0.35, -2);
  run(2, 0);
  // followed, if short: the soft rest (zvSoft) bleeds some speed off as the braking slows (0.18 m)
  EXPECT_GT(imu.Pose().translation().x(), 0.12);
  EXPECT_LT(imu.Pose().translation().x(), 0.3);
  EXPECT_LT(std::abs(imu.Pose().translation().y()) + std::abs(imu.Pose().translation().z()), 0.02);
}

// A foot off its hip (no knee tracker), lying in bed along +x: the hip at the origin, a straight 0.8 m leg.
TEST(CoveredLegs, LegFromTheHip) {
  const Eigen::Vector3d hip(0, 0, 0), thigh0(0.4, 0, 0), shin0(0.4, 0, 0);
  const auto turn = [](double deg) { return Eigen::AngleAxisd(deg * M_PI / 180, Eigen::Vector3d::UnitZ()).toRotationMatrix(); };
  // still: the foot stays put
  EXPECT_LT((CoveredLegFromHip(hip, thigh0, shin0, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(), 0) - Eigen::Vector3d(0.8, 0, 0)).norm(), 1e-12);
  // a straight leg lifted 30 deg from the hip: the foot rises with it, not around a knee fixed to the pelvis
  const Eigen::Vector3d lifted = CoveredLegFromHip(hip, thigh0, shin0, turn(30), turn(30), 0);
  EXPECT_NEAR(lifted.x(), 0.8 * std::cos(M_PI / 6), 1e-12);
  EXPECT_NEAR(lifted.y(), 0.8 * std::sin(M_PI / 6), 1e-12);
  // a knee drawn up: the shin tips its foot end down 40 deg; the foot stays on the bed and slides towards the hip
  const Eigen::Vector3d bent = CoveredLegFromHip(hip, thigh0, shin0, turn(-40), turn(-40), 0);
  EXPECT_NEAR(bent.y(), 0, 1e-12);
  EXPECT_LT(bent.x(), 0.8 - 0.05);
  // the knee keeps the thigh's length
  const Eigen::Vector3d knee = bent - turn(-40) * shin0;
  EXPECT_NEAR(knee.norm(), 0.4, 1e-12);
  EXPECT_GT(knee.y(), 0.2);
  // the hip carried (the pelvis moved): the leg moves with it
  EXPECT_LT((CoveredLegFromHip(Eigen::Vector3d(0, 0, 0.3), thigh0, shin0, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(), 0) - Eigen::Vector3d(0.8, 0, 0.3)).norm(), 1e-12);
}

// A foot under its knee tracker stays on the floor: at its covered height and its distance from the knee.
TEST(CoveredLegs, FootOnTheFloor) {
  // lying down: the knee 0.2 m over the bed, the foot on it 0.4 m out, L = 0.447 m
  const Eigen::Vector3d knee(0, 0.2, 0), foot(0.4, 0, 0);
  const double L = (knee - foot).norm();
  // the knee raised 20 cm with L = 0.45 m: the foot stays at y0, 0.403 m out, towards the hip
  const Eigen::Vector3d raised = CoveredFootOnFloor(Eigen::Vector3d(0.4, 0.1, 0), Eigen::Vector3d(0.4, 0.1, 0), Eigen::Vector3d(0, 0.2, 0), 0, 0.45);
  EXPECT_NEAR(raised.y(), 0, 1e-12);
  EXPECT_NEAR(raised.x(), std::sqrt(0.45 * 0.45 - 0.2 * 0.2), 1e-12);
  // the knee out of reach (|h| >= L): the fallback, CoveredLegPosition's clamped estimate, as it is
  const Eigen::Vector3d estimate(0.3, 0.25, 0.1);
  EXPECT_EQ(CoveredFootOnFloor(estimate, estimate, Eigen::Vector3d(0, 0.5, 0), 0, 0.45), estimate);
  EXPECT_EQ(CoveredFootOnFloor(estimate, estimate, Eigen::Vector3d(0, -0.45, 0), 0, 0.45), estimate);
  // a pure ankle pitch (the foot turned 30 deg in the leg's plane, the knee still): the swing would move it 23 cm,
  // the floor rule leaves it in place
  const Eigen::Matrix3d pitched = Eigen::AngleAxisd(30 * M_PI / 180, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d swung = CoveredLegPosition(foot, knee, knee, Eigen::Matrix3d::Identity(), pitched);
  EXPECT_GT((swung - foot).norm(), 0.2);
  EXPECT_LT((CoveredFootOnFloor(swung, swung, knee, 0, L) - foot).norm(), 1e-9);
  // a knee that comes back mid-hold after an estimated swing lifted the foot 15 cm: back at y0
  const Eigen::Vector3d lifted = foot + Eigen::Vector3d(0, 0.15, 0);
  EXPECT_NEAR(CoveredFootOnFloor(lifted, lifted, knee, 0, L).y(), 0, 1e-12);
  // the shin turned 120 deg (a heel pulled to the buttock): the 65 cm clamp would put the foot on the knee's +x side,
  // the unclamped swing, as MoveCoveredBody passes it, keeps it on the -x side
  const Eigen::Vector3d knee2(0, 0.2, 0), foot2(0.5, 0, 0);
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity(), bent = Eigen::AngleAxisd(2 * M_PI / 3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d clamped = CoveredLegPosition(foot2, knee2, knee2, I, bent);
  const Eigen::Vector3d unclamped = CoveredLegPosition(foot2, knee2, knee2, I, bent, INFINITY);
  EXPECT_LT((unclamped - Eigen::Vector3d(-0.0768, 0.733, 0)).norm(), 1e-3);
  EXPECT_LT((clamped - Eigen::Vector3d(0.098, 0.511, 0)).norm(), 1e-3);
  EXPECT_LT(CoveredFootOnFloor(unclamped, clamped, knee2, 0, (knee2 - foot2).norm()).x(), -0.4);
}

TEST(CoveredLegs, Roles) {
  EXPECT_STREQ(BodyRoleName(BodyRole::RightHand), "right hand");
  for (int r = int(BodyRole::None); r <= int(BodyRole::RightHand); ++r)
    EXPECT_EQ(BodyRoleFromName(BodyRoleName(BodyRole(r))), r == 0 ? BodyRole::None : BodyRole(r));
  EXPECT_EQ(BodyRoleFromName("Left foot"), BodyRole::None);
}

// Two connected trackers with one role: the owner keeps it while connected, else the first connected (ties: the
// lower serial); a loser is listed with the winner.
TEST(CoveredLegs, ResolveBodyRoles) {
  const auto L = BodyRole::LeftFoot;
  std::map<BodyRole, std::string> owners;
  auto r = ResolveBodyRoles({{"LHR-B", L}}, owners);  // B connected first
  EXPECT_EQ(r.roles, (std::map<std::string, BodyRole>{{"LHR-B", L}}));
  r = ResolveBodyRoles({{"LHR-A", L}, {"LHR-B", L}}, owners);  // A joins: B keeps it
  EXPECT_EQ(r.roles, (std::map<std::string, BodyRole>{{"LHR-B", L}}));
  EXPECT_EQ(r.unusedBy, (std::map<std::string, std::string>{{"LHR-A", "LHR-B"}}));
  r = ResolveBodyRoles({{"LHR-A", L}}, owners);  // B gone: A takes it
  EXPECT_EQ(r.roles, (std::map<std::string, BodyRole>{{"LHR-A", L}}));
  EXPECT_TRUE(r.unusedBy.empty());
  r = ResolveBodyRoles({{"LHR-A", L}, {"LHR-B", L}}, owners);  // B back: A keeps it
  EXPECT_EQ(r.roles, (std::map<std::string, BodyRole>{{"LHR-A", L}}));
  owners.clear();
  r = ResolveBodyRoles({{"LHR-B", L}, {"LHR-A", L}, {"LHR-C", BodyRole::Chest}, {"LHR-D", BodyRole::None}}, owners);
  EXPECT_EQ(r.roles, (std::map<std::string, BodyRole>{{"LHR-A", L}, {"LHR-C", BodyRole::Chest}}));  // at once: the lower serial
  EXPECT_EQ(r.unusedBy, (std::map<std::string, std::string>{{"LHR-B", "LHR-A"}}));
}

// A pivot on the headset follows only what a body can do: a walk is carried, a glitch in the headset's pose isn't,
// and a slow drift stops at 1 m.
TEST(CoveredLegs, HeadCarryLeavesOutGlitches) {
  using V = Eigen::Vector3d;
  HeadCarry c;
  double t = 0;
  V head(0, 1.6, 0);
  CarryHead(c, head, t);
  for (int i = 0; i < 100; ++i) CarryHead(c, head += V(0.005, 0, 0), t += 0.01);  // 0.5 m at 0.5 m/s
  EXPECT_LT((c.carry - V(0.5, 0, 0)).norm(), 1e-9);
  CarryHead(c, head += V(0, 3, 0), t += 0.01);  // the pose jumps 3 m up
  EXPECT_LT((c.carry - V(0.5, 0, 0)).norm(), 1e-9);
  CarryHead(c, head, t += 0.01);  // and stays there: nothing more is carried
  EXPECT_LT((c.carry - V(0.5, 0, 0)).norm(), 1e-9);
  for (int i = 0; i < 400; ++i) CarryHead(c, head += V(0, 0, -0.005), t += 0.01);  // drifts 2 m
  EXPECT_NEAR(c.carry.norm(), 1.0, 1e-9);
}

// A host headset under SteamVR: a calibration tool's offset sc learnt from one of our devices gives the headset's
// session pose back from its raw one.
TEST(CoveredLegs, HostHeadRoundTrip) {
  const auto pose = [](double x, double y, double z, double angle, const Eigen::Vector3d& axis) {
    return Eigen::Isometry3d(Eigen::Translation3d(x, y, z) * Eigen::AngleAxisd(angle, axis.normalized()));
  };
  const Eigen::Isometry3d sc = pose(0.3, -0.1, 1.2, 0.7, {0.1, 1, 0.2}), rawFromWorld = pose(-1, 0.2, 0.5, -0.4, {0.3, 0.2, 1});
  const Eigen::Isometry3d device = pose(0.5, 1.0, -0.2, 1.1, {1, 0.5, 0}), head = pose(0.1, 1.7, 0.3, 2.0, {0, 1, 0.3});
  const Eigen::Isometry3d learnt = SpaceOffset(sc * rawFromWorld * device, rawFromWorld, device);
  EXPECT_TRUE(learnt.isApprox(sc, 1e-9));
  EXPECT_TRUE(HostHead(learnt, rawFromWorld, sc * rawFromWorld * head).isApprox(head, 1e-9));
}

// A sweep can arrive too late or provide no usable measurements after sensor filtering.
// Only a well-lit update that the pose filter actually rejects should trigger early recovery.
TEST(DeviceRecovery, SkippedLightIsNotRefusedLight) {
  TrackedObjectModel model;
  model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                  {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
  model.normals.assign(6, {0, 0, 1});
  for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
  RoomMap room;
  DeviceTracker tracker("LHR-SWITCHING", model, &room);
  BaseConfig base;
  base.valid = true; base.serial = 1; base.cal.assign(14, 0.0);
  tracker.OnBaseConfig(base, {});
  LighthouseDirect::Seed seed;
  seed.base = 1; seed.calibrated = true; seed.time = 10.0;
  seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).SeedPose(seed));
  auto frame = [](double t, int axis) {
    OpticalFrame f;
    f.baseSerial = 1; f.axis = axis; f.syncTime = t; f.leftSyncIsReal = f.rightSyncIsReal = true;
    for (int i = 0; i < 6; ++i) f.samples.push_back({i, axis, t + 0.004, 0.5, 1e-5});
    return f;
  };
  auto restarted = [&] {
    bool r = false;
    for (const auto& line : tracker.TakeLogs()) r |= line.find("none fits the pose") != std::string::npos;
    return r;
  };
  for (int i = 0; i < 12; ++i) DeviceTrackerTestAccess::Frame(tracker, frame(9.7 + 0.008 * i, i & 1));  // late
  DeviceTrackerTestAccess::Check(tracker, 10.6);
  EXPECT_TRUE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_FALSE(restarted());
  for (int i = 0; i < 12; ++i) {
    auto duplicateHits = frame(10.62 + 0.008 * i, i & 1);
    const auto hits = duplicateHits.samples;
    duplicateHits.samples.insert(duplicateHits.samples.end(), hits.begin(), hits.end());
    DeviceTrackerTestAccess::Frame(tracker, duplicateHits);
  }
  DeviceTrackerTestAccess::Check(tracker, 10.8);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_FALSE(restarted());
  for (int i = 0; i < 7; ++i) DeviceTrackerTestAccess::Frame(tracker, frame(10.82 + 0.008 * i, i & 1));
  auto unsynced = frame(10.89, 1);
  unsynced.rightSyncIsReal = false;
  DeviceTrackerTestAccess::Frame(tracker, unsynced);
  DeviceTrackerTestAccess::Check(tracker, 10.9);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_FALSE(restarted());

  auto matchingFrame = [&](double time) {
    auto good = frame(time, 0);
    for (auto& sample : good.samples) {
      const auto& p = model.points[sample.sensor];
      sample.angle = lh::model::Lh1Angle(0, p[0], p[1], p[2] - 2, base.cal.data());
    }
    return good;
  };
  DeviceTrackerTestAccess::Frame(tracker, matchingFrame(10.95));
  const double fix = DeviceTrackerTestAccess::Core(tracker).LastOpticalTime();
  ASSERT_GT(fix, seed.time);
  for (int i = 0; i < 7; ++i) DeviceTrackerTestAccess::Frame(tracker, frame(10.97 + 0.008 * i, i & 1));
  auto weak = matchingFrame(11.04);
  weak.samples.resize(1);
  DeviceTrackerTestAccess::Frame(tracker, weak);
  EXPECT_DOUBLE_EQ(DeviceTrackerTestAccess::Core(tracker).LastOpticalTime(), fix);
  DeviceTrackerTestAccess::Check(tracker, fix + 0.51);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_FALSE(restarted());
  DeviceTrackerTestAccess::Frame(tracker, frame(fix + 0.52, 0));
  DeviceTrackerTestAccess::Check(tracker, fix + 0.53);
  ASSERT_FALSE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_TRUE(restarted());

  seed.time = 12.0;
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).SeedPose(seed));
  for (int i = 0; i < 8; ++i) DeviceTrackerTestAccess::Frame(tracker, frame(12.01 + 0.008 * i, i & 1));
  DeviceTrackerTestAccess::Check(tracker, 12.5);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_FALSE(restarted());
  DeviceTrackerTestAccess::Check(tracker, 12.51);
  EXPECT_FALSE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_TRUE(restarted());
}

// Three synthetic located bases share a frame so all optical angles can be generated
// exactly. Exercise real optical updates; inject only the already-counted rejection
// streak to isolate the room-sync recovery decision from the rejection thresholds.
class SupportedPoseRecovery : public testing::Test {
 protected:
  TrackedObjectModel model;
  RoomMap room;
  std::unique_ptr<DeviceTracker> tracker;

  void SetUp() override {
    model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                    {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
    model.normals.assign(6, {0, 0, 1});
    for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
    room.OnBaseSeen(Config(1), {});
    ASSERT_TRUE(room.EstablishOrigin(1, {0, 0}, 1e-7));
    for (uint32_t base : {2u, 3u}) {
      room.OnBaseSeen(Config(base), {});
      room.ApplySolved(base, Eigen::Isometry3d::Identity(), 1e-7, 1e-7, 150, 1e-4);
    }
    tracker = std::make_unique<DeviceTracker>("synthetic", model, &room);
    Seed();
  }

  void Seed() {
    for (uint32_t base : {1u, 2u, 3u}) tracker->OnBaseConfig(Config(base), {});
    auto& core = DeviceTrackerTestAccess::Core(*tracker);
    LighthouseDirect::Seed seed;
    seed.base = 1; seed.time = 10; seed.calibrated = true;
    seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);
    ASSERT_TRUE(core.SeedPose(seed));
    for (uint32_t base : {2u, 3u}) ASSERT_TRUE(core.AddKnownAltBase(base, Eigen::Isometry3d::Identity(), 4e-4, 1e-5));
    DeviceTrackerTestAccess::Now(*tracker, 10);
  }

  OpticalFrame Frame(uint32_t base, double time, int sensors = 6) {
    OpticalFrame frame;
    frame.baseSerial = base; frame.syncTime = time;
    frame.axis = int(std::round(time * 120)) & 1;
    frame.leftSyncIsReal = frame.rightSyncIsReal = true;
    const auto config = Config(base);
    for (int i = 0; i < sensors; ++i) {
      const auto& p = model.points[i];
      frame.samples.push_back({i, frame.axis, time + 0.004, lh::model::Lh1Angle(frame.axis, p[0], p[1], p[2] - 2, config.cal.data()), 1e-5});
    }
    return frame;
  }

  void Feed(uint32_t base, double time, int sensors = 6) {
    DeviceTrackerTestAccess::Now(*tracker, time + 0.005);
    DeviceTrackerTestAccess::Frame(*tracker, Frame(base, time, sensors));
  }
  void Support(int frames = 3, int sensors = 6) {
    for (int i = 0; i < frames; ++i) {
      Feed(1, 10.01 + i * 0.02, sensors);
      Feed(2, 10.02 + i * 0.02, sensors);
    }
  }
  void ExpectRecovery() {
    EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);
    EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 3u);
    DeviceTrackerTestAccess::Check(*tracker, 10.2);
    EXPECT_FALSE(DeviceTrackerTestAccess::Core(*tracker).Bootstrapped());
  }
};

TEST_F(SupportedPoseRecovery, SustainedOpticalAgreementPreventsResetAndRoomContradictions) {
  Support();
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  for (int i = 0; i < 6; ++i) EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);
  DeviceTrackerTestAccess::Check(*tracker, 10.1);
  EXPECT_TRUE(DeviceTrackerTestAccess::Core(*tracker).Bootstrapped());
  EXPECT_TRUE(tracker->TakeContradictions().empty());
}

TEST_F(SupportedPoseRecovery, OneSupportingBaseDoesNotVetoWrongBootstrapRecovery) {
  for (int i = 0; i < 3; ++i) Feed(1, 10.01 + i * 0.02);
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 1);
  ExpectRecovery();
}

TEST_F(SupportedPoseRecovery, OneGlimpseAndSparseFramesDoNotVetoRecovery) {
  Support(1);
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
  Support(3, 2);
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
  ExpectRecovery();
}

TEST_F(SupportedPoseRecovery, RepeatedAcceptedUpdatesCountButDuplicateTimestampsDoNot) {
  for (int i = 0; i < 3; ++i) {
    Feed(1, 10.01, 4);
    Feed(2, 10.02, 4);
  }
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
  Feed(1, 10.03, 4); Feed(2, 10.04, 4);
  Feed(1, 10.05, 4); Feed(2, 10.06, 4);
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
}

TEST_F(SupportedPoseRecovery, SupportingBasesMustAgreeWithTheRoom) {
  Support();
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(*tracker).SetKnownAltBase(2, Pose(0.1, 0, 0, 0), 4e-4, 1e-5));
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 1);
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);  // also corrects base 2's relationship
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 1);  // its old light cannot support the correction
}

TEST_F(SupportedPoseRecovery, OneSweepAxisDoesNotEstablishSupport) {
  for (int i = 0; i < 5; ++i) {
    auto a = Frame(1, 10.01 + i * 0.02), b = Frame(2, 10.02 + i * 0.02);
    for (auto* f : {&a, &b}) {
      f->axis = 0;
      for (auto& sample : f->samples) {
        sample.axis = 0;
        const auto& p = model.points[sample.sensor];
        sample.angle = lh::model::Lh1Angle(0, p[0], p[1], p[2] - 2, Config(f->baseSerial).cal.data());
      }
      DeviceTrackerTestAccess::Now(*tracker, f->syncTime + 0.005);
      DeviceTrackerTestAccess::Frame(*tracker, *f);
    }
  }
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
  ExpectRecovery();
}

TEST_F(SupportedPoseRecovery, SupportExpiresAndRecoveryResumes) {
  Support();
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);
  DeviceTrackerTestAccess::Now(*tracker, 10.7);
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 3u);
}

TEST_F(SupportedPoseRecovery, ResetAndBackwardsTimeCannotReuseOldSupport) {
  Support();
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  DeviceTrackerTestAccess::Now(*tracker, 1);
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
  DeviceTrackerTestAccess::Reset(*tracker);
  Seed();
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
  ExpectRecovery();
}

TEST_F(SupportedPoseRecovery, PrimaryHandoverCannotReuseOldSupport) {
  Support();
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  LighthouseDirect::Seed seed;
  seed.base = 2; seed.time = 10.1; seed.calibrated = true;
  seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(*tracker).SeedPose(seed));
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
}

TEST_F(SupportedPoseRecovery, RelearningAndReplacedBasesCannotSupplyOldVotes) {
  Support();
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  room.Bump(2, "synthetic move");
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 1);
  room.ApplySolved(2, Eigen::Isometry3d::Identity(), 1e-7, 1e-7, 150, 1e-4);
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 1);
}

TEST_F(SupportedPoseRecovery, RelearningDisagreeingBaseStillTakesItsNewRoomPlacement) {
  Support();
  room.Bump(3, "synthetic move");
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);
  const auto moved = Pose(0.1, 0, 0, 0);
  room.ApplySolved(3, moved, 1e-7, 1e-7, 150, 1e-4);
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);
  bool matched = false;
  for (const auto& estimate : DeviceTrackerTestAccess::Core(*tracker).AltEstimates())
    if (estimate.serial == 3) matched = estimate.altFromPrimary.isApprox(moved.inverse(), 1e-6);
  EXPECT_TRUE(matched);
}

TEST_F(SupportedPoseRecovery, OpticalOnlyTrackingUsesTwoOpticalBases) {
  tracker->SetImuDisabled(true);
  Support();
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);
}

TEST_F(SupportedPoseRecovery, AcceptedEvidenceCountsFacingAndRetainedRows) {
  auto& core = DeviceTrackerTestAccess::Core(*tracker);
  LighthouseDirect::RecoveryEvidence evidence;
  ASSERT_TRUE(core.OnFrame(Frame(1, 10.01), &evidence));
  EXPECT_EQ(evidence.acceptedRows, 6);
  EXPECT_EQ(evidence.rejectedRows, 0);
  // Give one optical row a large residual with a tightly known pose.
  auto& filter = DeviceTrackerTestAccess::Filter(*tracker);
  filter.P *= 1e-4;
  auto outlier = Frame(1, 10.03);
  outlier.samples[0].angle += 0.02;
  ASSERT_TRUE(core.OnFrame(outlier, &evidence));
  EXPECT_EQ(evidence.acceptedRows, 5);
  EXPECT_EQ(evidence.rejectedRows, 0);

  for (int i = 2; i < 6; ++i) model.normals[i] = {0, 0, -1};
  tracker = std::make_unique<DeviceTracker>("synthetic", model, &room);
  Seed();
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(*tracker).OnFrame(Frame(1, 10.01), &evidence));
  EXPECT_EQ(evidence.acceptedRows, 2);
  Support();
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
}

TEST_F(SupportedPoseRecovery, SkippedAndRejectedFramesHaveNoAcceptedEvidence) {
  auto& core = DeviceTrackerTestAccess::Core(*tracker);
  LighthouseDirect::RecoveryEvidence evidence;
  ASSERT_TRUE(core.OnFrame(Frame(1, 10.01), &evidence));
  ASSERT_GT(evidence.acceptedRows, 0);
  auto unsynced = Frame(1, 10.02);
  unsynced.rightSyncIsReal = false;
  EXPECT_FALSE(core.OnFrame(unsynced, &evidence));
  EXPECT_EQ(evidence.acceptedRows, 0);
  EXPECT_EQ(evidence.rejectedRows, 0);
  auto bad = Frame(1, 10.03);
  for (auto& sample : bad.samples) sample.angle += 0.5;
  EXPECT_FALSE(core.OnFrame(bad, &evidence));
  EXPECT_EQ(evidence.acceptedRows, 0);
  EXPECT_GE(evidence.rejectedRows, 4);
}

TEST_F(SupportedPoseRecovery, OneBadFrameDoesNotDiscardRecentAcceptedSupport) {
  Support();
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  auto bad = Frame(2, 10.08);
  for (auto& sample : bad.samples) sample.angle += 0.5;
  DeviceTrackerTestAccess::Now(*tracker, 10.09);
  DeviceTrackerTestAccess::Frame(*tracker, bad);
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  DeviceTrackerTestAccess::Now(*tracker, 10.7);
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 0);
}

TEST_F(SupportedPoseRecovery, NonOriginSupportingPairUnderFiveMmEachCounts) {
  // Primary (2) and alt (3) are both solved non-origin bases with 4 mm sigma each;
  // their combined variance exceeds 3 * 0.005^2, but each base is individually < 5 mm.
  const double var4mm = 3 * 0.004 * 0.004;
  room.ApplySolved(2, Eigen::Isometry3d::Identity(), var4mm, 1e-7, 150, 1e-4);
  room.ApplySolved(3, Eigen::Isometry3d::Identity(), var4mm, 1e-7, 150, 1e-4);
  tracker = std::make_unique<DeviceTracker>("synthetic", model, &room);
  for (uint32_t base : {1u, 2u, 3u}) tracker->OnBaseConfig(Config(base), {});
  auto& core = DeviceTrackerTestAccess::Core(*tracker);
  LighthouseDirect::Seed seed;
  seed.base = 2; seed.time = 10; seed.calibrated = true;
  seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);
  ASSERT_TRUE(core.SeedPose(seed));
  for (uint32_t base : {3u, 1u}) ASSERT_TRUE(core.AddKnownAltBase(base, Eigen::Isometry3d::Identity(), 4e-4, 1e-5));
  for (int i = 0; i < 3; ++i) {
    Feed(2, 10.01 + i * 0.02, 3);
    Feed(3, 10.02 + i * 0.02, 3);
  }
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 1), 2);
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 1), 0u);
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 1), 0u);
}

TEST_F(SupportedPoseRecovery, RoutineRoomSyncNudgeKeepsRecentOpticalSupport) {
  Support(3, 3);
  ASSERT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
  // A 1.5 cm nudge triggers routine SyncRoom apply (> 1 cm), but is within the 5 cm
  // large-correction threshold and must not wipe out recent support in the same pass.
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(*tracker).SetKnownAltBase(2, Pose(0.015, 0, 0, 0), 4e-4, 1e-5));
  EXPECT_EQ(DeviceTrackerTestAccess::RejectedAlt(*tracker, 3), 0u);
  EXPECT_EQ(DeviceTrackerTestAccess::Fitting(*tracker, 3), 2);
}

// Walking into another room switched the room under a controller tracking on the first room's base, with the new
// room's base lit (as its alternate base): it stayed "acquiring" for good.
TEST(DeviceRecovery, APrimaryBaseTheRoomDoesNotPlaceIsLeftForOneItDoes) {
  TrackedObjectModel model;
  model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                  {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
  model.normals.assign(6, {0, 0, 1});
  for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
  RoomMap room;
  room.OnBaseSeen(Config(2), {});
  ASSERT_TRUE(room.EstablishOrigin(2, {0.0, 0.0}, 1e-6));
  DeviceTracker tracker("LHR-WALKED", model, &room);
  for (uint32_t serial : {1u, 2u}) tracker.OnBaseConfig(Config(serial), {});
  LighthouseDirect::Seed seed;
  seed.base = 1; seed.calibrated = true; seed.time = 10.0;
  seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).SeedPose(seed));
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).AddKnownAltBase(2, Pose(3, 0, 0, 90), 1e-4, 1e-4));
  auto left = [&] {
    bool r = false;
    for (const auto& line : tracker.TakeLogs()) r |= line.find("has no place in the room") != std::string::npos;
    return r;
  };
  DeviceTrackerTestAccess::Check(tracker, 10.1);
  DeviceTrackerTestAccess::Check(tracker, 11.2);
  ASSERT_TRUE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped()) << "base 2 is not lit";
  EXPECT_FALSE(left());
  for (int i = 0; i < 6; ++i) DeviceTrackerTestAccess::Lit(tracker, 2, 11.0 + 0.04 * i);
  DeviceTrackerTestAccess::Check(tracker, 11.25);
  EXPECT_FALSE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_TRUE(left());
  EXPECT_EQ(DeviceTrackerTestAccess::Avoided(tracker), 1u);
}

TEST(DeviceRecovery, InUseWhileMovedLately) {
  TrackedObjectModel model;
  model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                  {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
  model.normals.assign(6, {0, 0, 1});
  for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
  RoomMap room;
  DeviceTracker tracker("LHR-WORN", model, &room);
  ImuSample s;
  s.accel = {0, 9.81, 0};
  for (int i = 0; i < 100; ++i) {
    s.time = 1.0 + 0.01 * i;
    s.accel[1] = 9.81 + 0.01 * ((i & 1) ? 1 : -1);
    DeviceTrackerTestAccess::Imu(tracker, s);
  }
  EXPECT_FALSE(tracker.InUse()) << "lying still since it was switched on";
  s.time = 2.5;
  s.accel = {0.5, 9.9, 0.2};
  DeviceTrackerTestAccess::Imu(tracker, s);
  EXPECT_TRUE(tracker.InUse());
  tracker.SetCharging(true);
  EXPECT_TRUE(tracker.InUse()) << "held on its charging cable";
  s.time = 13;
  s.accel = {0, 9.81, 0};
  DeviceTrackerTestAccess::Imu(tracker, s);
  EXPECT_FALSE(tracker.InUse()) << "put on its charger";
  tracker.SetCharging(false);
  EXPECT_TRUE(tracker.InUse());
  s.time = 200;
  s.accel = {0, 9.81, 0};
  DeviceTrackerTestAccess::Imu(tracker, s);
  EXPECT_FALSE(tracker.InUse()) << "put down for good";
}

TEST(DeviceRecovery, MovingOnlyWhileItMoves) {
  TrackedObjectModel model;
  model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                  {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
  model.normals.assign(6, {0, 0, 1});
  for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
  RoomMap room;
  DeviceTracker tracker("LHR-HANDLED", model, &room);
  ImuSample s;
  s.accel = {0, 9.81, 0};
  for (s.time = 1.0; s.time < 2.0; s.time += 0.01) DeviceTrackerTestAccess::Imu(tracker, s);
  EXPECT_FALSE(tracker.Moving());
  s.accel = {0.5, 9.9, 0.2};
  DeviceTrackerTestAccess::Imu(tracker, s);
  EXPECT_TRUE(tracker.Moving());
  s.accel = {0, 9.81, 0};
  for (; s.time < 6.0; s.time += 0.01) DeviceTrackerTestAccess::Imu(tracker, s);
  EXPECT_FALSE(tracker.Moving()) << "put down 4 s ago";
  EXPECT_TRUE(tracker.InUse());
}

TEST(DeviceRecovery, InvalidImuCalibrationIsNeverCarriedOver) {
  TrackedObjectModel model;
  model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                  {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
  model.normals.assign(6, {0, 0, 1});
  for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
  RoomMap room;
  DeviceTracker tracker("LHR-INVALID", model, &room);
  BaseConfig base;
  base.valid = true; base.serial = 1; base.cal.assign(14, 0.0);
  tracker.OnBaseConfig(base, {});
  {
    // ResetFilter() replaces the filter object, so never hold this reference across it.
    auto& core = DeviceTrackerTestAccess::Core(tracker);
    LighthouseDirect::Seed seed;
    seed.base = 1; seed.calibrated = true;
    ASSERT_TRUE(core.SeedPose(seed));
    ASSERT_TRUE(core.Bootstrapped());
    DeviceTrackerTestAccess::Filter(tracker).x[28] = 0.5;  // fails the stock 0.262 rad check
    ASSERT_FALSE(core.AdvanceInertial(2.0));  // nothing new to integrate in this fixture
    EXPECT_FALSE(core.Filter().CalibrationHealthy());
  }
  DeviceTrackerTestAccess::Check(tracker, 10.0);
  EXPECT_FALSE(DeviceTrackerTestAccess::Core(tracker).Bootstrapped());
  EXPECT_FALSE(DeviceTrackerTestAccess::HasCarry(tracker));
  bool health = false, discarded = false;
  for (const auto& line : tracker.TakeLogs()) {
    health |= line.find("IMU misalignment") != std::string::npos;
    discarded |= line.find("discarding rejected IMU calibration") != std::string::npos;
  }
  EXPECT_TRUE(health);
  EXPECT_TRUE(discarded);
  EXPECT_NE(DeviceTrackerTestAccess::Core(tracker).Filter().x[28], 0.5);  // reset, not rejected state
  DeviceTrackerTestAccess::Acquired(tracker);
}

TEST(RoomMap, PersistsRoomsConfigsAndOotxFrames) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-roommap-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  std::filesystem::remove(path);
  {
    RoomMap room;
    BaseDynamicState dynamic;
    dynamic.mode = 2;
    dynamic.sysUnlockCount = 7;
    room.OnBaseSeen(Config(0x11), dynamic);
    room.EstablishOrigin(0x11, {0.1, -0.2}, 1e-6);
    room.SetOotxFrame(0x11, {0, 1, 1, 0, 0xff, 1});
    ASSERT_TRUE(room.Save(path));
  }
  RoomMap loaded;
  ASSERT_TRUE(loaded.Load(path));
  ASSERT_EQ(loaded.KnownConfigs().count(0x11u), 1u);
  EXPECT_EQ(loaded.KnownConfigs().at(0x11u).second.mode, 2);
  EXPECT_EQ(loaded.OotxFrames().at(0x11u), (std::vector<uint8_t>{0, 1, 1, 0, 0xff, 1}));
  loaded.OnBaseSeen(Config(0x11), {});
  ASSERT_NE(loaded.Base(0x11), nullptr);
  EXPECT_TRUE(loaded.Base(0x11)->origin);
  // A different reset count marks the stored pose as uncertain (base may have moved).
  RoomMap second;
  ASSERT_TRUE(second.Load(path));
  BaseDynamicState moved;
  moved.sysUnlockCount = 8;
  second.OnBaseSeen(Config(0x11), moved);
  EXPECT_TRUE(second.Base(0x11)->origin);  // the origin itself is never relearned
  std::filesystem::remove(path);
}

namespace {
double testNow = 1e9;
double TestClock() { return testNow; }

// A room map file with two rooms, base 0x11 the origin of one and 0x22 of the other. Call with the test clock set.
std::string WriteTwoRooms() {
  const auto dir = std::filesystem::temp_directory_path();
  const auto pid = std::to_string(lh::platform::ProcessId());
  const auto a = (dir / ("lh-test-rooma-" + pid + ".json")).string(), b = (dir / ("lh-test-roomb-" + pid + ".json")).string();
  {
    RoomMap room;
    room.OnBaseSeen(Config(0x11), {});
    room.EstablishOrigin(0x11, {0.0, 0.0}, 1e-6);
    EXPECT_TRUE(room.Save(a));
    testNow += 10;
    RoomMap other;
    other.OnBaseSeen(Config(0x22), {});
    other.EstablishOrigin(0x22, {0.0, 0.0}, 1e-6);
    EXPECT_TRUE(other.Save(b));
  }
  auto ja = nlohmann::json::parse(ReadFile(a)), jb = nlohmann::json::parse(ReadFile(b));
  for (auto& r : jb["rooms"]) ja["rooms"].push_back(r);
  for (auto& c : jb["baseStations"]) ja["baseStations"].push_back(c);
  std::ofstream(a) << ja.dump();
  std::filesystem::remove(b);
  return a;
}
const Eigen::Vector3d kUpright(0.024, -1.0, -0.008), kMounted(0.128, -0.738, 0.663);
BaseDynamicState Gravity(const Eigen::Vector3d& g, bool cached = false) {
  BaseDynamicState d;
  d.accelDir = {float(g.x()), float(g.y()), float(g.z())};
  d.sysUnlockCount = 13;
  d.cached = cached;
  return d;
}
// Origin 1 upright and base 2 placed; the origin was remounted before the session that loads it.
std::string WriteRoomWithTurnedOrigin() {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-turned-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  RoomMap room;
  room.OnBaseSeen(Config(1), Gravity(kUpright));
  EXPECT_TRUE(room.EstablishOrigin(1, TiltFromUp(kUpright), 1e-6));
  room.Observe("dev", 1, 2, Pose(3, 0.5, -2, 40).inverse() * room.Base(1)->worldFromBase, 1e-5, 1e-6, 0.0);
  EXPECT_TRUE(room.Save(path));
  testNow += 10;
  return path;
}
size_t RoomCount(const RoomMap& room) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-count-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  EXPECT_TRUE(room.Save(path));
  const size_t count = nlohmann::json::parse(ReadFile(path))["rooms"].size();
  std::filesystem::remove(path);
  return count;
}
std::string TempRoomPath(const std::string& name) {
  return (std::filesystem::temp_directory_path() / ("lh-test-" + name + "-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
}
// b's rooms added to a's file, every origin's level settled.
std::string MergeRooms(const std::string& a, const std::string& b) {
  auto ja = nlohmann::json::parse(ReadFile(a)), jb = nlohmann::json::parse(ReadFile(b));
  for (auto& r : jb["rooms"]) ja["rooms"].push_back(r);
  for (auto& c : jb["baseStations"])
    if (std::ranges::none_of(ja["baseStations"], [&](const auto& mine) { return mine["serial"] == c["serial"]; }))
      ja["baseStations"].push_back(c);
  for (auto& r : ja["rooms"])
    for (auto& base : r["bases"])
      if (base.value("origin", false)) base["levelSamples"] = 30;
  std::ofstream(a) << ja.dump();
  std::filesystem::remove(b);
  return a;
}
// Room A: origin 1 and base 2. Room B: origin 3 and base 2, placed elsewhere in its frame.
std::string WriteRoomsSharingABase() {
  const auto a = TempRoomPath("share-a"), b = TempRoomPath("share-b");
  RoomMap room;
  room.OnBaseSeen(Config(1), {});
  EXPECT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
  room.OnBaseSeen(Config(2), {});
  room.ApplySolved(2, Pose(3, 0.5, -2, 40), 1e-6, 1e-7, 150, 1e-4);
  EXPECT_TRUE(room.Save(a));
  testNow += 10;
  RoomMap other;
  other.OnBaseSeen(Config(3), {});
  EXPECT_TRUE(other.EstablishOrigin(3, {0.0, 0.0}, 1e-6));
  other.OnBaseSeen(Config(2), {});
  other.ApplySolved(2, Pose(-1, 0.2, 4, -90), 1e-6, 1e-7, 150, 1e-4);
  EXPECT_TRUE(other.Save(b));
  return MergeRooms(a, b);
}
}  // namespace

// Two rooms, a base in each: walking from one into the other moves to it once the first room's
// base is out of sight, and back again (it stayed in the first room for good).
TEST(RoomMap, MovesToTheRoomWhoseBasesAreInView) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(a));
  room.OnBaseSeen(Config(0x11), {});
  ASSERT_NE(room.Active(), nullptr);
  const std::string first = room.Active()->id;
  testNow += 5;
  room.OnBaseSeen(Config(0x22), {});  // both in view: stay
  EXPECT_EQ(room.Active()->id, first);
  testNow += 60;
  room.OnBaseSeen(Config(0x22), {});  // only the second room's base for a minute
  ASSERT_NE(room.Base(0x22), nullptr);
  EXPECT_NE(room.Active()->id, first);
  testNow += 60;
  room.OnBaseSeen(Config(0x11), {});  // and back
  EXPECT_EQ(room.Active()->id, first);
  RoomMap::SetClockForTest(nullptr);
  std::filesystem::remove(a);
}

// A replay runs faster than the wall clock, by however much the machine allows: the room choice goes by the
// session's host time, or the same replay switched rooms at different moments.
TEST(RoomMap, ChoosesTheRoomByTheSessionsClock) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(a));
  double host = 500;
  room.SetClock(host);
  room.OnBaseSeen(Config(0x11), {});
  ASSERT_NE(room.Active(), nullptr);
  const std::string first = room.Active()->id;
  room.SetClock(host += 60);
  room.OnBaseSeen(Config(0x22), {});
  EXPECT_NE(room.Active()->id, first);
  room.SetClock(host += 60);
  room.OnBaseSeen(Config(0x11), {});
  EXPECT_EQ(room.Active()->id, first);
  RoomMap::SetClockForTest(nullptr);
  std::filesystem::remove(a);
}

// Walking into the other room, its base's light switches to it 2 s after the first room's light stops, long
// before the first room's OOTX is kVisibleFor old (18 s untracked), and back the same way.
TEST(RoomMap, MovesToTheOtherRoomOnceTheFirstRoomsLightIsGone) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(a));
  room.OnBaseSeen(Config(0x11), {});
  room.OnBaseLight(0x11);
  ASSERT_NE(room.Active(), nullptr);
  const std::string first = room.Active()->id;
  testNow += 1;
  room.OnBaseLight(0x22);
  EXPECT_EQ(room.Active()->id, first) << "the first room's light came 1 s ago";
  testNow += 1.5;
  room.OnBaseLight(0x22);
  EXPECT_NE(room.Active()->id, first);
  const std::string second = room.Active()->id;
  testNow += 0.5;
  room.OnBaseSeen(Config(0x11), {});
  EXPECT_EQ(room.Active()->id, second) << "an OOTX of the first room's base while the second's light comes";
  testNow += 0.5;
  room.OnBaseLight(0x11);
  EXPECT_EQ(room.Active()->id, second);
  testNow += 2.5;
  room.OnBaseLight(0x11);
  EXPECT_EQ(room.Active()->id, first);
  RoomMap::SetClockForTest(nullptr);
  std::filesystem::remove(a);
}

// A stored room whose origin was turned is replaced by a new one, empty until its origin is placed. The next light
// of the same base went straight back to the stale room.
TEST(RoomMap, LightDoesNotGoBackToAStaleRoom) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = WriteTwoRooms();
  testNow += 10;  // rooms are named by the time they were made
  RoomMap room;
  ASSERT_TRUE(room.Load(a));
  BaseDynamicState turned;
  turned.accelDir = {1, 0, 0};  // on its side: the stored room has it upright
  room.OnBaseSeen(Config(0x11), turned);
  ASSERT_NE(room.Active(), nullptr);
  const std::string fresh = room.Active()->id;
  ASSERT_TRUE(room.Active()->bases.empty()) << "the stored room was kept";
  room.OnBaseLight(0x11);
  EXPECT_EQ(room.Active()->id, fresh);
  room.EstablishOrigin(0x11, {0.0, 0.0}, 1e-6);
  room.OnBaseLight(0x11);
  EXPECT_EQ(room.Active()->id, fresh);
  RoomMap::SetClockForTest(nullptr);
  std::filesystem::remove(a);
}

// The pose the light last gave is the last room's too, and so is the accelerometer's estimate that runs from it:
// it would place a hold begun in the next room.
TEST(DeviceRecovery, TheLastLitPoseEndsInAnotherRoom) {
  using A = DeviceTrackerTestAccess;
  RoomMap::SetClockForTest(&TestClock);
  TrackedObjectModel model;
  model.points = {{{-0.08, -0.07, -0.02}}, {{0.08, -0.07, 0.02}}, {{-0.08, 0.07, 0.03}},
                  {{0.08, 0.07, -0.03}}, {{0, 0, 0.08}}, {{0.04, 0.01, -0.06}}};
  model.normals.assign(6, {0, 0, 1});
  for (int i = 0; i < 6; ++i) model.channelToIndex[i] = i;
  RoomMap room;
  room.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
  DeviceTracker tracker("LHR-COVERED", model, &room);
  tracker.OnBaseConfig(Config(1), {});
  tracker.SetHoldDark(true, 60);
  LighthouseDirect::Seed seed;
  seed.base = 1; seed.calibrated = true; seed.time = 10.0;
  seed.baseFromImu.translation() = Eigen::Vector3d(0, 0, -2);
  ASSERT_TRUE(A::Core(tracker).SeedPose(seed));
  A::Check(tracker, 10.0);
  A::UpdateOutput(tracker);
  A::Carry(tracker);
  A::Check(tracker, 10.3);
  A::UpdateOutput(tracker);
  ASSERT_FALSE(tracker.CoveredHold().has_value());
  ASSERT_TRUE(A::HasLastLit(tracker));
  ASSERT_TRUE(A::EstimatesCovered(tracker));
  const std::string last = room.Active()->id;
  room.ForgetAll();
  testNow += 2;
  room.OnBaseSeen(Config(1), {});
  ASSERT_TRUE(room.EstablishOrigin(1, {0.0, 0.0}, 1e-6));
  ASSERT_NE(room.Active(), nullptr);
  ASSERT_NE(room.Active()->id, last);
  A::UpdateOutput(tracker);
  EXPECT_FALSE(A::HasLastLit(tracker));
  EXPECT_FALSE(A::EstimatesCovered(tracker));
  RoomMap::SetClockForTest(nullptr);
}

// A SteamVR universe holding two rooms, one room's stations 20 deg off their accelerometers in it: they aren't
// tracked from there. Out of sight of the other room's stations, they start a room of their own, and the two
// rooms then switch like any stored rooms.
TEST(RoomMap, StationsTurnedInARoomAreLearnedInAnother) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-turned-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  BaseDynamicState level, turned;
  level.accelDir = {0.f, 1.f, 0.f};
  turned.accelDir = {0.f, 0.94f, 0.34f};  // 20 deg
  {
    RoomMap room;
    room.OnBaseSeen(Config(0x11), level);
    ASSERT_TRUE(room.EstablishOrigin(0x11, {0.0, 0.0}, 1e-6));
    room.OnBaseSeen(Config(0x22), turned);
    room.ApplySolved(0x22, Pose(3, 0.5, -2, 40), 1e-6, 1e-7, 150, 1e-4);
    ASSERT_NE(room.Base(0x22), nullptr) << "placed by this session's light";
    ASSERT_TRUE(room.Save(path));
  }
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(0x11), level);
  ASSERT_NE(room.Active(), nullptr);
  const std::string first = room.Active()->id;
  testNow += 1;
  room.OnBaseSeen(Config(0x22), turned);
  EXPECT_EQ(room.Active()->id, first);
  EXPECT_EQ(room.Base(0x22), nullptr);
  EXPECT_NE(room.Base(0x11), nullptr);
  bool said = false;
  for (const auto& line : room.TakeLogs()) said |= line.find("off its accelerometer") != std::string::npos;
  EXPECT_TRUE(said);
  testNow += 60;
  room.OnBaseSeen(Config(0x22), turned);
  ASSERT_NE(room.Active(), nullptr);
  EXPECT_NE(room.Active()->id, first);
  EXPECT_TRUE(room.Empty());
  ASSERT_TRUE(room.EstablishOrigin(0x22, TiltFromUp(Eigen::Vector3d(0, 0.94, 0.34).normalized()), 1e-6));
  const std::string second = room.Active()->id;
  testNow += 60;
  room.OnBaseSeen(Config(0x11), level);
  EXPECT_EQ(room.Active()->id, first);
  testNow += 60;
  room.OnBaseSeen(Config(0x22), turned);
  EXPECT_EQ(room.Active()->id, second);
  RoomMap::SetClockForTest(nullptr);
}

TEST(RoomMap, ADoorwayViewLeavesTheNextRoomsStationsInIt) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(a));
  std::filesystem::remove(a);
  room.OnBaseSeen(Config(0x11), {});
  ASSERT_NE(room.Active(), nullptr);
  const std::string first = room.Active()->id;
  testNow += 1;
  room.OnBaseSeen(Config(0x22), {});
  ASSERT_EQ(room.Active()->id, first);
  room.Observe("dev", 0x11, 0x22, Pose(4, 0.5, -2, 40).inverse(), 1e-5, 1e-6, 1.0);
  EXPECT_EQ(room.Base(0x22), nullptr);
  room.ApplySolved(0x22, Pose(4, 0.5, -2, 40), 1e-6, 1e-7, 150, 1e-4, -1, 3, 200, 2, 8);
  EXPECT_EQ(room.Base(0x22), nullptr);
  testNow += 60;
  room.OnBaseSeen(Config(0x22), {});
  ASSERT_NE(room.Active()->id, first);
  ASSERT_NE(room.Base(0x22), nullptr);
  EXPECT_TRUE(room.Base(0x22)->origin);
  EXPECT_EQ(room.Base(0x11), nullptr);
  RoomMap::SetClockForTest(nullptr);
}

TEST(RoomMap, AStationSeenWithThisRoomsForAMinuteJoinsIt) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(a));
  std::filesystem::remove(a);
  room.OnBaseSeen(Config(0x11), {});
  ASSERT_NE(room.Active(), nullptr);
  const std::string first = room.Active()->id;
  testNow += 1;
  room.OnBaseSeen(Config(0x22), {});
  ASSERT_EQ(room.Active()->id, first);
  room.ApplySolved(0x22, Pose(4, 0.5, -2, 40), 1e-6, 1e-7, 150, 1e-4, -1, 3, 200, 1, 90);
  EXPECT_EQ(room.Base(0x22), nullptr) << "from one device";
  room.ApplySolved(0x22, Pose(4, 0.5, -2, 40), 1e-6, 1e-7, 150, 1e-4, -1, 3, 200, 2, 90);
  ASSERT_NE(room.Base(0x22), nullptr);
  EXPECT_EQ(room.Active()->id, first);
  RoomMap::SetClockForTest(nullptr);
}

// A tracker left in the other room, lying still, kept that room's light coming: the room the player walked into
// was never used.
TEST(RoomMap, ADeviceNotInUseDoesNotHoldARoom) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(a));
  std::filesystem::remove(a);
  room.OnBaseSeen(Config(0x11), {});
  const std::string first = room.Active()->id;
  testNow += 1;
  room.OnBaseSeen(Config(0x22), {});
  for (int i = 0; i < 20; ++i) {
    testNow += 0.3;
    room.OnBaseLight(0x11, "left-behind", false);
    room.OnBaseLight(0x22, "headset", true);
  }
  ASSERT_NE(room.Active()->id, first);
  const std::string second = room.Active()->id;
  for (int i = 0; i < 20; ++i) {
    testNow += 0.3;
    room.OnBaseLight(0x11, "left-behind", false);
    room.OnBaseLight(0x22, "headset", true);
  }
  EXPECT_EQ(room.Active()->id, second);
  // One hand reaching into the other room doesn't take the room there.
  for (int i = 0; i < 20; ++i) {
    testNow += 0.3;
    room.OnBaseLight(0x11, "left hand", true);
    room.OnBaseLight(0x22, "headset", true);
    room.OnBaseLight(0x22, "right hand", true);
  }
  EXPECT_EQ(room.Active()->id, second);
  RoomMap::SetClockForTest(nullptr);
}

// A station seen from both rooms joins the second once seen with it for a while, and then tells the rooms apart
// for no one: it held whichever room was active.
TEST(RoomMap, AStationSeenFromBothRoomsHoldsNeither) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(a));
  std::filesystem::remove(a);
  room.OnBaseSeen(Config(0x11), {});
  const std::string first = room.Active()->id;
  room.OnBaseSeen(Config(0x33), {});
  room.ApplySolved(0x33, Pose(2, 2, 0, 0), 1e-6, 1e-7, 150, 1e-4);
  ASSERT_NE(room.Base(0x33), nullptr);
  for (int i = 0; i < 10; ++i) {
    testNow += 0.3;
    room.OnBaseLight(0x33, "headset", true);
    room.OnBaseLight(0x22, "headset", true);
  }
  EXPECT_EQ(room.Active()->id, first) << "one station of each room";
  for (int i = 0; i < 10; ++i) {
    testNow += 0.3;
    room.OnBaseLight(0x33, "headset", true);
    room.OnBaseLight(0x22, "headset", true);
    room.OnBaseLight(0x22, "right hand", true);
  }
  ASSERT_NE(room.Active()->id, first) << "the hand sees only the second room";
  room.ApplySolved(0x33, Pose(-2, 2, 0, 0), 1e-6, 1e-7, 150, 1e-4, -1, 3, 200, 3, 20);
  EXPECT_EQ(room.Base(0x33), nullptr) << "seen with this room's station a few times";
  room.ApplySolved(0x33, Pose(-2, 2, 0, 0), 1e-6, 1e-7, 150, 1e-4, -1, 2, 120, 2, 90);
  ASSERT_NE(room.Base(0x33), nullptr);
  const std::string second = room.Active()->id;
  for (int i = 0; i < 10; ++i) {
    testNow += 0.3;
    room.OnBaseLight(0x33, "headset", true);
    room.OnBaseLight(0x11, "headset", true);
  }
  EXPECT_EQ(room.Active()->id, first);
  for (int i = 0; i < 10; ++i) {
    testNow += 0.3;
    room.OnBaseLight(0x33, "headset", true);
    room.OnBaseLight(0x22, "headset", true);
  }
  EXPECT_EQ(room.Active()->id, second);
  RoomMap::SetClockForTest(nullptr);
}

// The level being glided in belongs to the room it was learned in, not to the room switched to.
TEST(RoomMap, SwitchingRoomsDropsTheLevelBeingGlidedIn) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(a));
  std::filesystem::remove(a);
  room.OnBaseSeen(Config(0x11), {});
  ASSERT_NE(room.Active(), nullptr);
  const std::string first = room.Active()->id;
  room.Advance(0);
  room.RefineOriginTilt(0x11, {0.10, 0.0}, 1e-6, 0);
  testNow += 60;
  room.OnBaseSeen(Config(0x22), {});
  ASSERT_NE(room.Active()->id, first);
  const Eigen::Matrix3d before = room.Base(0x22)->worldFromBase.rotation();
  double worst = 0;
  for (int i = 1; i < 100; ++i) {
    room.Advance(0.1 * i);
    room.RefineOriginTilt(0x22, {0.0, 0.0}, 1e-6, 0.1 * i);
    worst = std::max(worst, Eigen::AngleAxisd(before.transpose() * room.Base(0x22)->worldFromBase.rotation()).angle());
  }
  EXPECT_LT(worst, 1e-6);
  RoomMap::SetClockForTest(nullptr);
}

TEST(RoomMap, StaleRoomIsNotChosenAgainByItsOriginsLight) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = WriteRoomWithTurnedOrigin();
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(1), Gravity(kMounted));
  ASSERT_TRUE(room.Empty());
  const std::string fresh = room.Active()->id;
  for (int i = 0; i < 12; ++i) {
    testNow += 0.5;
    room.OnBaseLight(1);
  }
  EXPECT_EQ(room.Active()->id, fresh);
  EXPECT_TRUE(room.Empty());
  RoomMap::SetClockForTest(nullptr);
}

// Two stored rooms have base 1 as their origin, both saved while it stood upright.
TEST(RoomMap, EveryRoomOfTheTurnedOriginIsStale) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = WriteRoomWithTurnedOrigin();
  auto j = nlohmann::json::parse(ReadFile(path));
  auto older = j["rooms"][0];
  older["id"] = "room-older";
  older["updated"] = older["updated"].get<double>() - 1000;
  j["rooms"].push_back(older);
  std::ofstream(path) << j.dump();
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(1), Gravity(kMounted));
  ASSERT_TRUE(room.Empty());
  const std::string fresh = room.Active()->id;
  for (int i = 0; i < 12; ++i) {
    testNow += 0.5;
    room.OnBaseLight(1);
  }
  EXPECT_EQ(room.Active()->id, fresh);
  EXPECT_TRUE(room.Empty());
  RoomMap::SetClockForTest(nullptr);
}

// The origin's OOTX keeps coming before a device has made it the new room's origin.
TEST(RoomMap, TurnedOriginMakesOneNewRoom) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = WriteRoomWithTurnedOrigin();
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  for (int i = 0; i < 3; ++i) {
    room.OnBaseSeen(Config(1), Gravity(kMounted));
    testNow += 2;
  }
  EXPECT_TRUE(room.Empty());
  EXPECT_EQ(RoomCount(room), 2u);
  RoomMap::SetClockForTest(nullptr);
}

// Room B's origin was remounted. Its first OOTX comes at the doorway while room A's light still does, then
// B's light takes over: B is learned again, in one new room.
TEST(RoomMap, RoomChosenByLightIsCheckedForATurnedOrigin) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(0x11), {});
  room.OnBaseLight(0x11);
  const std::string first = room.Active()->id;
  testNow += 1;
  room.OnBaseLight(0x11);
  room.OnBaseSeen(Config(0x22), Gravity(kMounted));
  ASSERT_EQ(room.Active()->id, first);
  room.OnBaseLight(0x22);
  testNow += 2.5;
  room.OnBaseLight(0x22);
  ASSERT_NE(room.Active()->id, first);
  EXPECT_TRUE(room.Empty());
  testNow += 3;
  room.OnBaseSeen(Config(0x22), Gravity(kMounted));
  room.OnBaseLight(0x22);
  EXPECT_TRUE(room.Empty());
  EXPECT_EQ(RoomCount(room), 3u);
  RoomMap::SetClockForTest(nullptr);
}

TEST(RoomMap, TurnedOriginIsFoundAfterARecalledFirstSighting) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = WriteRoomWithTurnedOrigin();
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(1), Gravity(kUpright, true));
  ASSERT_FALSE(room.Empty());
  testNow += 3;
  room.OnBaseSeen(Config(1), Gravity(kMounted));
  EXPECT_TRUE(room.Empty());
  RoomMap::SetClockForTest(nullptr);
}

// In the second room, base 0x33 (in no stored room) lights the devices just before the room's own 0x22, for 5 s.
TEST(RoomMap, ABaseNoRoomHasDoesNotHoldUpTheChoiceByLight) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(0x11), {});
  room.OnBaseLight(0x11);
  const std::string first = room.Active()->id;
  testNow += 3;
  for (int i = 0; i < 250; ++i) {
    room.OnBaseLight(0x33);
    testNow += 0.005;
    room.OnBaseLight(0x22);
    testNow += 0.015;
  }
  EXPECT_NE(room.Active()->id, first);
  RoomMap::SetClockForTest(nullptr);
}

// Room A's level is being refined when the room changes; in room B the devices report B's stored level.
TEST(RoomMap, TheOtherRoomsLevelTargetIsNotAppliedAfterASwitch) {
  RoomMap::SetClockForTest(&TestClock);
  const auto a = TempRoomPath("level-a"), b = TempRoomPath("level-b");
  {
    RoomMap room;
    room.OnBaseSeen(Config(0x11), Gravity(kUpright));
    ASSERT_TRUE(room.EstablishOrigin(0x11, TiltFromUp(kUpright), 1e-6));
    ASSERT_TRUE(room.Save(a));
    testNow += 10;
    RoomMap other;
    other.OnBaseSeen(Config(0x22), Gravity(kMounted));
    ASSERT_TRUE(other.EstablishOrigin(0x22, TiltFromUp(kMounted), 1e-6));
    ASSERT_TRUE(other.Save(b));
  }
  RoomMap room;
  ASSERT_TRUE(room.Load(MergeRooms(a, b)));
  std::filesystem::remove(a);
  room.OnBaseSeen(Config(0x11), Gravity(kUpright));
  const std::string first = room.Active()->id;
  auto tilt = TiltFromUp(kUpright);
  tilt[0] += kRadiansPerDegree;
  double t = 100;
  for (; t < 120; t += 0.01) {
    room.Advance(t);
    room.RefineOriginTilt(0x11, tilt, 1e-6, t);
  }
  testNow += 30;
  room.OnBaseSeen(Config(0x22), Gravity(kMounted));
  ASSERT_NE(room.Active()->id, first);
  const Eigen::Isometry3d before = room.Base(0x22)->worldFromBase;
  for (; t < 180; t += 0.01) {
    room.Advance(t);
    room.RefineOriginTilt(0x22, TiltFromUp(kMounted), 1e-6, t);
  }
  EXPECT_LT(Eigen::AngleAxisd(before.rotation().transpose() * room.Base(0x22)->worldFromBase.rotation()).angle(),
            0.1 * kRadiansPerDegree);
  RoomMap::SetClockForTest(nullptr);
}

TEST(RoomMap, AGlideFromTheOtherRoomIsNotAppliedAfterASwitch) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = WriteRoomsSharingABase();
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(1), {});
  room.OnBaseSeen(Config(2), {});
  const std::string first = room.Active()->id;
  room.ApplySolved(2, Eigen::Translation3d(0.02, 0, 0) * Pose(3, 0.5, -2, 40), 1e-6, 1e-7, 150, 1e-4, 50);
  testNow += 30;
  room.OnBaseSeen(Config(3), {});
  ASSERT_NE(room.Active()->id, first);
  const Eigen::Isometry3d before = room.Base(2)->worldFromBase;
  for (double t = 100; t < 102; t += 0.01) room.Advance(t);
  EXPECT_LT((room.Base(2)->worldFromBase.translation() - before.translation()).norm(), 1e-6);
  RoomMap::SetClockForTest(nullptr);
}

TEST(RoomMap, AnOriginRelearnDoesNotCarryOverToTheOtherRoom) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = WriteRoomsSharingABase();
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(1), {});
  room.OnBaseSeen(Config(2), {});
  const std::string first = room.Active()->id;
  room.Bump(1, "test");
  ASSERT_TRUE(room.OriginRelearning());
  const uint64_t bumps = room.Bumps();
  testNow += 30;
  room.OnBaseSeen(Config(3), {});
  ASSERT_NE(room.Active()->id, first);
  EXPECT_NE(room.Bumps(), bumps) << "a solve under way is from the other room's keyframes";
  EXPECT_FALSE(room.OriginRelearning());
  const Eigen::Isometry3d before = room.Base(3)->worldFromBase;
  room.ApplyOriginSolved(Pose(1, 0, 0, 10), 1e-6, 50);
  EXPECT_TRUE(room.Base(3)->worldFromBase.isApprox(before, 1e-9));
  RoomMap::SetClockForTest(nullptr);
}

// The headset sees only a base no room has yet, for longer than its room's light counts; a tracker left in the
// other room decodes that room's OOTX.
TEST(RoomMap, AnotherRoomsOotxDoesNotStartAThirdRoom) {
  RoomMap::SetClockForTest(&TestClock);
  const auto path = WriteTwoRooms();
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  std::filesystem::remove(path);
  room.OnBaseSeen(Config(0x11), {});
  room.OnBaseLight(0x11, "headset", true);
  const std::string first = room.Active()->id;
  testNow += 3;
  room.OnBaseLight(0x33, "headset", true);
  room.OnBaseSeen(Config(0x22), {});
  EXPECT_EQ(room.Active()->id, first);
  EXPECT_EQ(RoomCount(room), 2u);
  RoomMap::SetClockForTest(nullptr);
}

struct ReplayResult {
  std::vector<SessionEvent> events;
  std::map<std::string, int> valid, total;
  SessionSnapshot last;
};

ReplayResult Replay(const std::string& roomPath, const std::string& capture = kCapture) {
  SessionOptions options;
  options.replayPath = capture + "/input.lhraw";
  options.replayRealtime = false;
  options.roomMapPath = roomPath;
  auto session = Session::Create(options);
  ReplayResult result;
  std::string error;
  const bool started = session->Start(&error);
  EXPECT_TRUE(started) << error;
  if (!started) return result;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  while (!session->Finished()) {
    if (std::chrono::steady_clock::now() > deadline) { ADD_FAILURE() << "replay timed out"; break; }
    for (auto& e : session->PollEvents()) result.events.push_back(e);
    const auto snap = session->Snapshot();
    for (const auto& d : snap.devices) {
      ++result.total[d.info.serial];
      result.valid[d.info.serial] += d.pose.valid;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  for (auto& e : session->PollEvents()) result.events.push_back(e);
  result.last = session->Snapshot();
  session->Stop();
  return result;
}

// What a host is handed while a controller is waved around and hidden: no frame-to-
// frame jump (stock: 19.7 cm when light came back) and no inertial fly-away while it
// is hidden (stock: 23.4 cm). captures/controller-moving-hidden, every pose at 100 Hz.
TEST(OutputStage, NoJumpsAndNoFlyAwayWhenHidden) {
  const std::string capture = TestCapture("controller-moving-hidden/input.lhraw");
  if (!std::filesystem::exists(capture)) GTEST_SKIP();
  const auto trace = (std::filesystem::temp_directory_path() / ("lh-test-trace-" + std::to_string(lh::platform::ProcessId()) + ".jsonl")).string();
  SessionOptions options;
  options.replayPath = capture;
  options.replayRealtime = false;
  options.roomMapPath = "";
  options.replayTracePath = trace;
  auto session = Session::Create(options);
  std::string error;
  ASSERT_TRUE(session->Start(&error)) << error;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  while (!session->Finished() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  session->Stop();
  session.reset();  // closes the trace (Windows can't remove an open file)
  struct P { double t; bool valid; std::string state; Eigen::Vector3d p; };
  std::map<std::string, std::vector<P>> per;
  std::ifstream in(trace);
  for (std::string line; std::getline(in, line);) {
    const auto j = nlohmann::json::parse(line);
    const auto& x = j["position"];
    per[j["serial"].get<std::string>()].push_back({j["t"].get<double>(), j["valid"].get<int>() != 0, j["state"].get<std::string>(),
                                                   Eigen::Vector3d(x[0].get<double>(), x[1].get<double>(), x[2].get<double>())});
  }
  in.close();
  std::filesystem::remove(trace);
  ASSERT_FALSE(per.empty());
  int coasting = 0, valid = 0;
  for (const auto& [serial, poses] : per) {
    double step = 0, drift = 0;
    std::optional<Eigen::Vector3d> anchor;
    for (size_t i = 1; i < poses.size(); ++i) {
      const auto &a = poses[i - 1], &b = poses[i];
      valid += b.valid;
      if (a.valid && b.valid && b.t - a.t < 0.02) step = std::max(step, (b.p - a.p).norm());
      if (b.valid && b.state == "coasting") {
        ++coasting;
        if (!anchor) anchor = a.p;
        drift = std::max(drift, (b.p - *anchor).norm());
      } else {
        anchor.reset();
      }
    }
    EXPECT_LT(step, 0.10) << serial << ": a host frame jumped";
    EXPECT_LT(drift, 0.05) << serial << ": flew away while hidden";
  }
  EXPECT_GT(valid, 1000);
  EXPECT_GT(coasting, 20) << "the capture should hide the controller";
}

bool HasEvent(const ReplayResult& r, const std::string& text) {
  for (const auto& e : r.events)
    if (e.text.find(text) != std::string::npos) return true;
  return false;
}

// The capture's two stations stored as two rooms' origins: the second stays the other room's for the whole recording.
TEST(SessionReplay, AnotherRoomsBaseDoesNotKeepTheRoomSolverBusy) {
#ifndef LH_TEST_USB
  GTEST_SKIP() << "replay built without USB/capture layer";
#endif
  if (!std::filesystem::exists(kCapture + "/input.lhraw")) GTEST_SKIP() << "no motion capture";
  const auto path = TempRoomPath("solve-rate");
  std::filesystem::remove(path);
  Replay(path);
  auto stored = nlohmann::json::parse(ReadFile(path));
  auto& rooms = stored["rooms"];
  ASSERT_EQ(rooms.size(), 2u);
  ASSERT_EQ(rooms[0]["bases"].size(), 2u);
  ASSERT_TRUE(rooms[0]["bases"][0]["origin"].get<bool>());
  auto other = rooms[0]["bases"][1];
  other["origin"] = true;
  other["levelSamples"] = 30;
  rooms[0]["bases"].erase(1);
  rooms[1]["bases"] = nlohmann::json::array({other});
  std::ofstream(path) << stored.dump();
  const auto replay = Replay(path);
  std::filesystem::remove(path);
  ASSERT_EQ(replay.last.roomId, rooms[0]["id"].get<std::string>());
  const auto theOther = std::ranges::find(replay.last.bases, other["serial"].get<uint32_t>(), &BaseStationState::id);
  ASSERT_NE(theOther, replay.last.bases.end());
  ASSERT_TRUE(theOther->seen);
  ASSERT_FALSE(theOther->known);
  const auto solves = std::ranges::count_if(replay.events, [](const SessionEvent& e) { return e.text.starts_with("room solve: moved"); });
  EXPECT_GT(solves, 5);
  EXPECT_LT(solves, 60);
}

// Recorded with the tracker and controller lying on the floor: one sensor on each
// reads ~2.3 mrad off (reflection), so the full-set bootstrap never converged
// and neither device tracked. Leaving the worst sensor out lets both bootstrap.
TEST(SessionReplay, BootstrapsDespiteOneBadSensor) {
#ifndef LH_TEST_USB
  GTEST_SKIP() << "replay built without USB/capture layer";
#else
  const std::string capture = TestCapture("floor-reflection");
  if (!std::filesystem::exists(capture + "/input.lhraw")) GTEST_SKIP() << "no floor capture";
  const auto room = (std::filesystem::temp_directory_path() / ("lh-test-floor-room-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  std::filesystem::remove(room);
  const auto r = Replay(room, capture);
  std::filesystem::remove(room);
  for (const char* serial : {"LHR-0AC3E7C8", "LHR-13DA81D1"}) {
    EXPECT_TRUE(HasEvent(r, std::string(serial) + ": ----- BOOTSTRAPPED")) << serial;
    EXPECT_GT(r.valid.count(serial) ? r.valid.at(serial) : 0, 0) << serial;
  }
#endif
}

#ifdef LH_TEST_USB
TEST(SessionReplay, TundraPowerButton) {
  const auto dir = std::filesystem::temp_directory_path() /
                   ("lh-tundra-button-" + std::to_string(lh::platform::ProcessId()));
  std::filesystem::create_directories(dir);
  usb::EndpointInfo ep;
  ep.kind = usb::EndpointKind::Wireless;
  ep.serial = "LHR-TUNDRA";
  ep.configJson = R"({"device_class":"generic_tracker","manufacturer":"Tundra Labs","model_number":"Tundra Tracker",
                      "lighthouse_config":{"modelPoints":[[0,0,0]],"modelNormals":[[0,1,0]]}})";

  for (bool release : {false, true}) {
    usb::RawCaptureWriter writer;
    ASSERT_TRUE(writer.Open((dir / "input.lhraw").string()));
    writer.WriteEndpoint(ep);
    // One Watchman slot carrying the system button, optionally followed by a release.
    uint8_t report[30] = {0x23, 0, 3, 0, 0xf1, 0x08};
    writer.WriteReport(1.0, ep.ep, true, report, sizeof(report));
    if (release) {
      report[5] = 0;
      writer.WriteReport(1.1, ep.ep, true, report, sizeof(report));
    }
    writer.Close();
    const auto result = Replay((dir / "room.json").string(), dir.string());
    ASSERT_EQ(result.last.devices.size(), 1u);
    const auto& device = result.last.devices.front();
    EXPECT_EQ(device.info.role, DeviceRole::Tracker);
    ASSERT_TRUE(device.input.has_value());
    EXPECT_EQ(device.input->systemClick, !release);
  }
  std::filesystem::remove_all(dir);
}
#endif

TEST(SessionReplay, ControllerPowerCycleStartsFreshTrackingEpoch) {
#ifndef LH_TEST_USB
  GTEST_SKIP() << "replay built without USB/capture layer";
#else
  if (!std::filesystem::exists(kCapture + "/input.lhraw")) GTEST_SKIP();
  const auto file = std::filesystem::temp_directory_path() / ("lh-reconnect-" + std::to_string(lh::platform::ProcessId()) + ".lhraw");
  usb::RawCaptureReader reader;
  ASSERT_TRUE(reader.Open(kCapture + "/input.lhraw"));
  std::vector<usb::EndpointInfo> endpoints;
  std::vector<usb::RawReport> reports;
  double start = 0;
  reader.ReadAll([&](const auto& ep) { if (ep.serial == "LHR-13DA81D1") endpoints.push_back(ep); },
                 [&](const auto& r) {
    bool wanted = false;
    for (const auto& ep : endpoints) wanted |= ep.ep == r.ep;
    if (!wanted) return;
    if (!start) start = r.hostTime;
    if (r.hostTime - start < 8.0) reports.push_back(r);
  });
  ASSERT_FALSE(reports.empty());
  {
    usb::RawCaptureWriter writer;
    ASSERT_TRUE(writer.Open(file.string()));
    for (const auto& ep : endpoints) writer.WriteEndpoint(ep);
    for (const auto& r : reports) writer.WriteReport(r.hostTime, r.ep, r.lastInBatch, r.data.data(), r.data.size());
    const uint8_t off = 0x26;
    writer.WriteReport(reports.back().hostTime + 0.1, reports.back().ep, true, &off, 1);
    // Same controller boots again with its old device timestamps. Only host time advances.
    for (const auto& r : reports) writer.WriteReport(r.hostTime + 12, r.ep, r.lastInBatch, r.data.data(), r.data.size());
    writer.Close();
  }
  SessionOptions options;
  options.replayPath = file.string(); options.replayRealtime = false;
  options.steamDatabasePath = kCapture + "/lighthousedb.json"; options.saveRoomMap = false;
  auto session = Session::Create(options);
  std::string error;
  ASSERT_TRUE(session->Start(&error)) << error;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
  while (!session->Finished() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  EXPECT_TRUE(session->Finished());
  int activations = 0, bootstraps = 0;
  for (const auto& e : session->PollEvents()) {
    if (e.serial != "LHR-13DA81D1") continue;
    activations += e.type == SessionEventType::DeviceActivated;
    bootstraps += e.text.find("BOOTSTRAPPED base") != std::string::npos;
  }
  const auto snapshot = session->Snapshot();
  ASSERT_EQ(snapshot.devices.size(), 1u);
  EXPECT_TRUE(snapshot.devices.front().pose.valid);
  EXPECT_EQ(activations, 2);
  EXPECT_EQ(bootstraps, 2);
  session->Stop();
  std::filesystem::remove(file);
#endif
}

TEST(SessionReplay, TracksBothDevicesInTheSharedRoom) {
#ifndef LH_TEST_USB
  GTEST_SKIP() << "replay built without USB/capture layer";
#endif
  if (!std::filesystem::exists(kCapture + "/input.lhraw")) GTEST_SKIP() << "no motion capture";
  const auto room = (std::filesystem::temp_directory_path() / ("lh-test-session-room-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  std::filesystem::remove(room);
  const auto first = Replay(room);
  // Roles come from the device JSON; receivers without tracking configs are hidden.
  ASSERT_EQ(first.last.devices.size(), 2u);
  std::map<std::string, const DeviceState*> devices;
  for (const auto& d : first.last.devices) devices[d.info.serial] = &d;
  ASSERT_TRUE(devices.count("LHR-0704E07A") && devices.count("LHR-13DA81D1"));
  EXPECT_EQ(devices["LHR-0704E07A"]->info.role, DeviceRole::Hmd);
  EXPECT_EQ(devices["LHR-13DA81D1"]->info.role, DeviceRole::Controller);
  EXPECT_TRUE(devices["LHR-13DA81D1"]->input.has_value());
  EXPECT_FALSE(devices["LHR-0704E07A"]->input.has_value());
  EXPECT_TRUE(devices["LHR-13DA81D1"]->info.batteryPercent.has_value());
  EXPECT_EQ(first.last.roomId, "steamvr-1770781428");
  // Both devices track in world space for nearly the whole recording and end tracking
  // with both bases in their filter.
  for (const auto& [serial, d] : devices) {
    EXPECT_EQ(d->pose.state, TrackingState::Tracking) << serial;
    EXPECT_TRUE(d->pose.valid) << serial;
    EXPECT_EQ(d->pose.bases.size(), 2u) << serial;
    EXPECT_GT(double(first.valid.at(serial)) / first.total.at(serial), 0.9) << serial;
  }
  // The second device identifies bases from the first device's OOTX frames; devices
  // that lose tracking re-acquire with their calibration carried over.
  EXPECT_TRUE(HasEvent(first, "identified base"));
  EXPECT_TRUE(HasEvent(first, "REACQUIRED base"));
  EXPECT_TRUE(HasEvent(first, "added base E236DC40 from the room map"));
  // Second run with the saved room map: the first device identifies its bases from
  // the persisted OOTX frames instead of waiting for a full decode.
  const auto second = Replay(room);
  bool identifiedBeforeAnyDecode = false;
  for (const auto& e : second.events) {
    if (e.text.find("identified base") != std::string::npos) { identifiedBeforeAnyDecode = true; break; }
    if (e.type == SessionEventType::BaseStationSeen) break;
  }
  EXPECT_TRUE(identifiedBeforeAnyDecode || HasEvent(second, "LHR-0704E07A: identified base"));
  std::filesystem::remove(room);
}

}  // namespace

namespace {
using namespace lh;
using namespace lh::runtime;

// Simulated room: exact LH1 angles for a real Knuckles model at known poses.
TEST(RoomSolver, RecoversPerturbedBaseFromSimulatedSweeps) {
  const auto config = ReadFile(kCapture + "/device-configs/device-1.json");
  if (config.empty()) GTEST_SKIP() << "no device config";
  TrackedObjectModel raw;
  ASSERT_TRUE(TrackedObjectModel::FromJson(config, &raw));
  auto model = std::make_shared<const TrackedObjectModel>(raw.InImuFrame());
  std::array<double, 14> calA{}, calB{};
  for (int i = 0; i < 14; ++i) { calA[size_t(i)] = 0.001 * (i % 5); calB[size_t(i)] = -0.0007 * (i % 3); }
  // Base A at the origin looking down -Z; base B 4 m away, facing back toward A's area.
  const Eigen::Isometry3d worldFromA = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d worldFromB = Eigen::Isometry3d::Identity();
  worldFromB.linear() = Eigen::AngleAxisd(std::numbers::pi * 0.9, Eigen::Vector3d::UnitY()).toRotationMatrix();
  worldFromB.translation() = Eigen::Vector3d(0.8, 0.2, -4.0);
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0, 5e-5);
  std::uniform_real_distribution<double> u(-1, 1);
  RoomSolveInput in;
  in.origin = 1;
  in.calibration[1] = calA;
  in.calibration[2] = calB;
  in.models["dev"] = model;
  in.known[1] = worldFromA;
  for (int k = 0; k < 40; ++k) {
    Eigen::Isometry3d worldFromDevice = Eigen::Isometry3d::Identity();
    worldFromDevice.translation() = Eigen::Vector3d(0.6 * u(rng), 0.4 * u(rng), -2.0 + 0.5 * u(rng));
    // Mostly turned so sensors face both bases (they sit on opposite sides).
    worldFromDevice.linear() = (Eigen::AngleAxisd(std::numbers::pi / 2 + 0.6 * u(rng), Eigen::Vector3d::UnitY()) *
                                Eigen::AngleAxisd(0.4 * u(rng), Eigen::Vector3d::UnitX())).toRotationMatrix();
    auto kf = std::make_shared<Keyframe>();
    kf->device = "dev";
    kf->time = k;
    kf->primary = 1;
    kf->primaryFromDevice = worldFromA.inverse() * worldFromDevice;
    for (auto [serial, worldFromBase, cal] : {std::tuple{1u, worldFromA, calA}, std::tuple{2u, worldFromB, calB}}) {
      for (size_t i = 0; i < model->points.size(); ++i) {
        const Eigen::Vector3d p = worldFromDevice * Eigen::Vector3d(model->points[i].data());
        const Eigen::Vector3d n = worldFromDevice.rotation() * Eigen::Vector3d(model->normals[i].data());
        const Eigen::Vector3d b = worldFromBase.inverse() * p;
        if (b.z() > -0.2 || -n.dot((p - worldFromBase.translation()).normalized()) < 0.5) continue;
        for (int axis = 0; axis < 2; ++axis) {
          KeySample s;
          s.sample.axis = axis;
          s.sample.time = k;
          s.sample.sensor = 0;
          for (const auto& [channel, index] : model->channelToIndex) if (size_t(index) == i) s.sample.sensor = channel;
          s.sample.angle = model::Lh1Angle(axis, b.x(), b.y(), b.z(), cal.data() + axis * model::kCalPerAxis) + noise(rng);
          s.point = Eigen::Vector3d(model->points[i].data());
          s.normal = Eigen::Vector3d(model->normals[i].data());
          kf->samples[serial].push_back(s);
        }
      }
    }
    if (kf->samples.size() == 2 && kf->samples[1].size() >= 8 && kf->samples[2].size() >= 8) in.keyframes.push_back(kf);
  }
  ASSERT_GE(in.keyframes.size(), 10u);
  // Start B 10 cm / 2 deg off: the solver must pull it back.
  Eigen::Isometry3d guess = worldFromB;
  guess.translation() += Eigen::Vector3d(0.06, -0.05, 0.06);
  guess.linear() = guess.linear() * Eigen::AngleAxisd(0.035, Eigen::Vector3d::UnitX()).toRotationMatrix();
  in.known[2] = guess;
  const auto out = SolveRoom(in);
  ASSERT_TRUE(out.ok) << out.summary;
  ASSERT_TRUE(out.bases.count(2));
  const auto& solved = out.bases.at(2).worldFromBase;
  EXPECT_LT((solved.translation() - worldFromB.translation()).norm(), 0.002) << out.summary;
  EXPECT_LT(Eigen::AngleAxisd(solved.rotation().transpose() * worldFromB.rotation()).angle(), 0.0005);
  EXPECT_LT(out.rms, 1e-4);
  EXPECT_GT(out.bases.at(2).positionVariance, 0);
  // The origin never moves.
  EXPECT_TRUE(out.bases.at(1).worldFromBase.isApprox(worldFromA));
  EXPECT_EQ(out.bases.at(2).linkedDevices, 1);
  EXPECT_EQ(out.bases.at(2).linkedSeconds, int(in.keyframes.size()));
  // Keyframes in which B is seen without A don't tie B to the room.
  RoomSolveInput apart = in;
  int alone = 0;
  for (auto& kf : apart.keyframes) {
    if (static_cast<int>(kf->time) % 2) continue;
    auto copy = std::make_shared<Keyframe>(*kf);
    copy->samples.erase(1);
    kf = copy;
    ++alone;
  }
  const auto outApart = SolveRoom(apart);
  ASSERT_TRUE(outApart.ok) << outApart.summary;
  ASSERT_TRUE(outApart.bases.count(2));
  EXPECT_EQ(outApart.bases.at(2).linkedSeconds, int(in.keyframes.size()) - alone);
  // A third base where A is, seen with B only.
  RoomSolveInput behind = in;
  behind.known[3] = worldFromA;
  behind.calibration[3] = calA;
  for (auto& kf : behind.keyframes) {
    if (static_cast<int>(kf->time) % 2) continue;
    auto copy = std::make_shared<Keyframe>(*kf);
    copy->samples[3] = std::move(copy->samples[1]);
    copy->samples.erase(1);
    copy->primary = 3;
    kf = copy;
  }
  // And with A once, by light that isn't the third base's: B's, on sensors facing away from it.
  auto stray = std::make_shared<Keyframe>(*in.keyframes[1]);
  stray->samples[3] = std::move(stray->samples[2]);
  stray->samples.erase(2);
  behind.keyframes.push_back(stray);
  // Two more bases in keyframes that no pose of theirs fits: one seen with A and B, one with B only.
  const auto withUnfitLight = [](const Keyframe& from, uint32_t base, uint32_t lightOf) {
    auto kf = std::make_shared<Keyframe>(from);
    auto& light = kf->samples[base] = kf->samples.at(lightOf);
    for (size_t n = 0; n < light.size(); ++n) light[n].sample.angle += (n / 2) % 2 ? 0.2 : -0.2;  // per sensor
    return kf;
  };
  behind.known[4] = worldFromA;
  behind.calibration[4] = calA;
  behind.known[5] = worldFromB;
  behind.calibration[5] = calB;
  for (size_t n : {1u, 3u, 5u}) {
    behind.keyframes.push_back(withUnfitLight(*in.keyframes[n], 4, 1));
    auto withB = withUnfitLight(*in.keyframes[n], 5, 2);
    withB->samples.erase(1);
    withB->primary = 2;
    withB->primaryFromDevice = worldFromB.inverse() * withB->primaryFromDevice;
    behind.keyframes.push_back(withB);
  }
  const auto outSettled = SolveRoom(behind);
  ASSERT_TRUE(outSettled.ok) << outSettled.summary;
  EXPECT_TRUE(outSettled.bases.contains(2));
  EXPECT_TRUE(outSettled.bases.contains(3));
  ASSERT_TRUE(outSettled.bases.contains(5));
  EXPECT_EQ(outSettled.bases.at(5).keyframes, 0);
  behind.relearning = {2};
  const auto outBehind = SolveRoom(behind);
  ASSERT_TRUE(outBehind.ok) << outBehind.summary;
  EXPECT_TRUE(outBehind.bases.contains(2));
  EXPECT_FALSE(outBehind.bases.contains(3));
  ASSERT_TRUE(outBehind.bases.contains(4));
  EXPECT_EQ(outBehind.bases.at(4).keyframes, 0);
  EXPECT_EQ(outBehind.bases.at(4).rejected, 3);
  EXPECT_FALSE(outBehind.bases.contains(5));
  // Only B's keyframes left: with A out of view the solve holds the known bases where they are.
  std::erase_if(behind.keyframes, [](const auto& kf) { return kf->samples.contains(1); });
  const auto outFar = SolveRoom(behind);
  ASSERT_TRUE(outFar.ok) << outFar.summary;
  EXPECT_TRUE(outFar.bases.contains(3));
}

TEST(RoomSolver, BasesBehindOneBeingRelearnedAreNotTied) {
  using Bases = std::set<uint32_t>;
  const std::vector<Bases> chain{{3, 4}, {2, 3}, {1, 2}};
  EXPECT_EQ(TiedBases(1, {}, chain), (Bases{1, 2, 3, 4}));
  EXPECT_EQ(TiedBases(1, {2}, chain), (Bases{1, 2}));
  EXPECT_EQ(TiedBases(1, {3}, chain), (Bases{1, 2, 3}));
  EXPECT_EQ(TiedBases(1, {2}, {{3, 4}, {2, 3}, {1, 2}, {1, 3}}), (Bases{1, 2, 3, 4}));
  EXPECT_EQ(TiedBases(1, {1}, {{1, 2}}), (Bases{1, 2}));
  EXPECT_EQ(TiedBases(1, {}, {{2, 3}}), (Bases{1}));
}

}  // namespace

namespace {
struct MsReplay {
  std::vector<SessionEvent> events;
  SessionSnapshot snapshot;
  std::vector<std::pair<double, bool>> valid;  // (t, valid) of one device, 100 Hz
};
MsReplay MsRun(const std::string& capture, const std::string& only, double to, bool mixedLight = false) {
  const auto trace = (std::filesystem::temp_directory_path() / ("lh-test-ms-" + std::to_string(lh::platform::ProcessId()) + ".jsonl")).string();
  SessionOptions options;
  options.replayPath = capture;
  options.replayRealtime = false;
  options.replayTo = to;
  options.mixedLight.enabled = mixedLight;
  if (!only.empty()) options.replayOnly = {only};
  options.saveRoomMap = false;
  options.roomMapPath = (std::filesystem::temp_directory_path() / ("lh-test-ms-room-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  options.replayTracePath = trace;
  auto session = Session::Create(options);
  MsReplay r;
  std::string error;
  EXPECT_TRUE(session->Start(&error)) << error;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  while (!session->Finished() && std::chrono::steady_clock::now() < deadline) {
    for (auto& e : session->PollEvents()) r.events.push_back(std::move(e));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  for (auto& e : session->PollEvents()) r.events.push_back(std::move(e));
  r.snapshot = session->Snapshot();
  session->Stop();
  session.reset();  // closes the trace (Windows can't remove an open file)
  {
    std::ifstream in(trace);
    for (std::string line; std::getline(in, line);) {
      const auto j = nlohmann::json::parse(line);
      r.valid.push_back({j["t"].get<double>(), j["valid"].get<int>() != 0});
    }
  }
  std::filesystem::remove(trace);
  return r;
}
bool MsHasEvent(const MsReplay& r, const std::string& text) {
  for (const auto& e : r.events) if (e.text.find(text) != std::string::npos) return true;
  return false;
}
}  // namespace

// lhbs multi-station mode, 2 stations at slots 0 and 1 of N = 4 (captures/ms-a): the
// layout is detected, both stations' OOTX decode (the slave's only on its own sweeping
// flashes) and the controller tracks from the start.
TEST(MultiStation, DetectsDecodesAndTracks) {
  const std::string capture = TestCapture("ms-a/input.lhraw");
  if (!std::filesystem::exists(capture)) GTEST_SKIP();
  const auto r = MsRun(capture, "LHR-13DA81D1", 40);
  EXPECT_TRUE(MsHasEvent(r, "multi-station layout detected"));
  std::set<std::string> seen;
  for (const auto& b : r.snapshot.bases) if (b.seen) seen.insert(b.serial);
  EXPECT_TRUE(seen.count("LHB-E236DC40"));
  EXPECT_TRUE(seen.count("LHB-A101B835"));
  ASSERT_FALSE(r.valid.empty());
  const double start = r.valid.front().first;
  int n = 0, ok = 0;
  for (const auto& [t, v] : r.valid) if (t - start > 5) { ++n; ok += v; }
  EXPECT_GT(ok, 0.95 * n) << ok << "/" << n;
}

// The 1.0 + 2.0 switch on in a room with no 2.0 station (lhbs multi-station, whose SteamVR
// database has a 2.0 station of another room): never in use, not even before the room is known,
// so multi-station detection and tracking are as with it off (DetectsDecodesAndTracks).
TEST(MixedLight, NeverInUseInARoomWithout2Point0Stations) {
  const std::string capture = TestCapture("ms-a/input.lhraw");
  if (!std::filesystem::exists(capture)) GTEST_SKIP();
  const auto r = MsRun(capture, "LHR-13DA81D1", 40, true);
  EXPECT_FALSE(MsHasEvent(r, "1.0 + 2.0 base stations together: in use"));
  EXPECT_TRUE(MsHasEvent(r, "multi-station layout detected"));
  ASSERT_FALSE(r.valid.empty());
  const double start = r.valid.front().first;
  int n = 0, ok = 0;
  for (const auto& [t, v] : r.valid) if (t - start > 5) { ++n; ok += v; }
  EXPECT_GT(ok, 0.95 * n) << ok << "/" << n;
}

// In a 2.0 room it's in use, and LH2 light alone (the recording's mode) tracks as before.
TEST(MixedLight, InUseWith2Point0StationsAndLh2LightStillTracks) {
  const std::string capture = TestCapture("lh2-one-controller/input.lhraw");
  if (!std::filesystem::exists(capture)) GTEST_SKIP();
  const auto r = MsRun(capture, "", 0, true);
  EXPECT_TRUE(MsHasEvent(r, "1.0 + 2.0 base stations together: in use"));
  ASSERT_FALSE(r.valid.empty());
  const double start = r.valid.front().first;
  int n = 0, ok = 0;
  for (const auto& [t, v] : r.valid) if (t - start > 10) { ++n; ok += v; }
  EXPECT_GT(ok, 0.97 * n) << ok << "/" << n;
}

// A stock 2-station room never switches to the multi-station layout.
TEST(MultiStation, StockRoomStaysStock) {
  const std::string capture = TestCapture("controller-moving-hidden/input.lhraw");
  if (!std::filesystem::exists(capture)) GTEST_SKIP();
  const auto r = MsRun(capture, "", 0);
  EXPECT_FALSE(MsHasEvent(r, "multi-station"));
  EXPECT_FALSE(r.valid.empty());
}

// N = 2, policy ALL (captures/ms-n2-all): the slave's OOTX arrives at the stock rate,
// and with either station blocked (60-75 s, 75-90 s) the device stays tracked: the
// primary switches to the visible base instead of drifting off with it (it ran off at
// 1.4 m/s before).
TEST(MultiStation, PolicyAllAndBlockedStations) {
  const std::string capture = TestCapture("ms-n2-all/input.lhraw");
  if (!std::filesystem::exists(capture)) GTEST_SKIP();
  const auto r = MsRun(capture, "LHR-13DA81D1", 0);
  EXPECT_TRUE(MsHasEvent(r, "policy ALL"));
  EXPECT_TRUE(MsHasEvent(r, "switching to base A101B835"));
  EXPECT_FALSE(MsHasEvent(r, "position out of bounds"));
  ASSERT_FALSE(r.valid.empty());
  const double start = r.valid.front().first;
  int n = 0, ok = 0;
  for (const auto& [t, v] : r.valid) if (t - start > 5) { ++n; ok += v; }
  EXPECT_GT(ok, 0.995 * n) << ok << "/" << n;
}

// Stations woken from standby (captures/ms-n2-startup): light starts ~49 s in, the
// master alone first (tracked by the stock path), the slave ~5 s later. Rotors spinning
// up must not wedge the multi timing reference, and the handover to the multi path must
// not lose the device.
TEST(MultiStation, WakeFromStandbyHandover) {
  const std::string capture = TestCapture("ms-n2-startup/input.lhraw");
  if (!std::filesystem::exists(capture)) GTEST_SKIP();
  const auto r = MsRun(capture, "LHR-13DA81D1", 0);
  // (Short stock IMU-alignment resets also happen in stock rooms; they recover in
  // < 0.1 s. What must not happen is an outage at the handover.)
  double detected = -1;
  for (const auto& e : r.events)
    if (detected < 0 && e.text.find("multi-station layout detected") != std::string::npos) detected = e.hostTime;
  ASSERT_GT(detected, 0);
  double gapStart = -1, worst = 0;
  for (const auto& [t, v] : r.valid) {
    if (t < detected) continue;
    if (!v && gapStart < 0) gapStart = t;
    if (v && gapStart >= 0) { worst = std::max(worst, t - gapStart); gapStart = -1; }
  }
  EXPECT_LT(worst, 0.3);
  std::set<std::string> seen;
  for (const auto& b : r.snapshot.bases) if (b.seen) seen.insert(b.serial);
  EXPECT_TRUE(seen.count("LHB-A101B835"));
}

// Regression on the bundled 2.0 recordings (tests/data/captures): every device tracks
// (>= 97 % valid after a 10 s warm-up) and never jumps 20 cm between host frames.
// lh2-one-controller: one Index controller, 31 s. lh2-five-devices: two controllers and
// three trackers in a four-base 2.0 room, the first 30 s.
class Lh2Regression : public ::testing::TestWithParam<const char*> {};
TEST_P(Lh2Regression, TracksEveryDeviceWithoutJumps) {
  const std::string capture = TestCapture(std::string(GetParam()) + "/input.lhraw");
  if (!std::filesystem::exists(capture)) GTEST_SKIP() << capture;
  const auto trace = (std::filesystem::temp_directory_path() / ("lh-test-lh2-" + std::to_string(lh::platform::ProcessId()) + ".jsonl")).string();
  SessionOptions options;
  options.replayPath = capture;
  options.replayRealtime = false;
  options.roomMapPath = "";
  options.replayTracePath = trace;
  auto session = Session::Create(options);
  std::string error;
  ASSERT_TRUE(session->Start(&error)) << error;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(180);
  while (!session->Finished() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  session->Stop();
  session.reset();
  struct P { double t; bool valid; Eigen::Vector3d p; };
  std::map<std::string, std::vector<P>> per;
  double t0 = -1;
  std::ifstream in(trace);
  for (std::string line; std::getline(in, line);) {
    const auto j = nlohmann::json::parse(line);
    const auto& x = j["position"];
    const double t = j["t"].get<double>();
    if (t0 < 0) t0 = t;
    if (t - t0 < 10) continue;
    per[j["serial"].get<std::string>()].push_back({t, j["valid"].get<int>() != 0,
                                                   Eigen::Vector3d(x[0].get<double>(), x[1].get<double>(), x[2].get<double>())});
  }
  in.close();
  std::filesystem::remove(trace);
  ASSERT_FALSE(per.empty());
  for (const auto& [serial, poses] : per) {
    int valid = 0;
    double step = 0;
    for (size_t i = 0; i < poses.size(); ++i) {
      valid += poses[i].valid;
      if (i && poses[i - 1].valid && poses[i].valid && poses[i].t - poses[i - 1].t < 0.05)
        step = std::max(step, (poses[i].p - poses[i - 1].p).norm());
    }
    EXPECT_GE(double(valid) / poses.size(), 0.97) << serial;
    EXPECT_LT(step, 0.20) << serial << ": a host frame jumped";
  }
}
INSTANTIATE_TEST_SUITE_P(Bundled, Lh2Regression, ::testing::Values("lh2-one-controller", "lh2-five-devices"));

namespace {
lh::MixedLightOptions MixedFromSettings(const std::string& text, bool cliOn = false) {
  const auto path = (std::filesystem::temp_directory_path() /
                     ("lh-test-mixed-settings-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  { std::ofstream(path) << text; }
  SessionOptions options;
  options.replayPath = "no-such-capture.lhraw";  // Start reads the settings, then fails to open it
  options.settingsPath = path;
  options.mixedLight.enabled = cliOn;
  auto session = Session::Create(options);
  std::string error;
  session->Start(&error);
  const auto mixed = session->MixedLight();
  session->Stop();
  session.reset();
  std::filesystem::remove(path);
  return mixed;
}
}  // namespace

TEST(MixedLight, SettingsFileTurnsItOnWithItsOptions) {
  const auto m = MixedFromSettings(R"({"mixedLight": {"enabled": true, "trackers": false, "scout": false}})");
  EXPECT_TRUE(m.enabled);
  EXPECT_TRUE(m.controllers);
  EXPECT_FALSE(m.trackers);
  EXPECT_FALSE(m.scout);
  EXPECT_FALSE(m.preferLh2) << "LH1 mode once the rotors are known, unless asked";
  EXPECT_TRUE(MixedFromSettings(R"({"mixedLight": {"enabled": true, "preferLh2": true}})").preferLh2);
}

TEST(MixedLight, SettingsFileAcceptsABool) {
  EXPECT_TRUE(MixedFromSettings(R"({"mixedLight": true})").enabled);
  EXPECT_FALSE(MixedFromSettings(R"({"mixedLight": false})").enabled);
  EXPECT_FALSE(MixedFromSettings(R"({})").enabled);
}

TEST(MixedLight, ABadValueLeavesItOff) {
  EXPECT_FALSE(MixedFromSettings(R"({"mixedLight": {"enabled": "yes"}})").enabled);
  EXPECT_FALSE(MixedFromSettings(R"({"mixedLight": 1})").enabled);
}

TEST(MixedLight, TheCommandLineWins) {
  EXPECT_TRUE(MixedFromSettings(R"({"mixedLight": false})", true).enabled);
}

// Per-device opt-out of the covered hold: settings.json "holdCoveredExcept", read, and saved only
// when non-empty or already there.
TEST(CoveredHold, ExceptListIsReadAndSaved) {
  const auto path = (std::filesystem::temp_directory_path() /
                     ("lh-test-hold-except-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  auto run = [&](const std::string& text, const std::function<void(Session&)>& change) {
    { std::ofstream(path) << text; }
    SessionOptions options;
    options.replayPath = "no-such-capture.lhraw";  // Start reads the settings, then fails to open it
    options.settingsPath = path;
    auto session = Session::Create(options);
    std::string error;
    session->Start(&error);
    change(*session);
    session->Stop();
    session.reset();
    std::ifstream in(path);
    return nlohmann::json::parse(in, nullptr, false);
  };
  // read: putting LHR-A back saves an empty list (it was there)
  auto j = run(R"({"holdCoveredExcept": ["LHR-A"]})", [](Session& s) { s.SetDeviceHoldCovered("LHR-A", true); });
  EXPECT_EQ(j.value("holdCoveredExcept", nlohmann::json(nullptr)), nlohmann::json::array());
  // not there and nothing left out: not written
  j = run(R"({"disabledDevices": []})", [](Session& s) { s.SetDeviceHoldCovered("LHR-B", true); });
  EXPECT_FALSE(j.contains("holdCoveredExcept"));
  j = run(R"({"disabledDevices": []})", [](Session& s) { s.SetDeviceHoldCovered("LHR-B", false); });
  EXPECT_EQ(j.value("holdCoveredExcept", nlohmann::json(nullptr)), nlohmann::json({"LHR-B"}));
  std::filesystem::remove(path);
}

// A listed tracker is never held: covered (its light hidden in a replay), it's lost; another one is held.
TEST(CoveredHold, ListedDeviceIsNeverHeld) {
  const std::string capture = TestCapture("lh2-five-devices/input.lhraw");
  if (!std::filesystem::exists(capture)) GTEST_SKIP();
  const auto path = (std::filesystem::temp_directory_path() /
                     ("lh-test-hold-listed-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  { std::ofstream(path) << R"({"holdCoveredExcept": ["LHR-002169E6"]})"; }
  SessionOptions options;
  options.replayPath = capture;
  options.replayRealtime = false;
  options.roomMapPath = "";
  options.settingsPath = path;
  options.replayHideLight = {{"LHR-002169E6", 8, 20}, {"LHR-69965007", 8, 20}};
  options.replayTo = 14;  // the holds start at ~10 s
  auto session = Session::Create(options);
  session->SetHoldCovered(true, false, 60, false, false);
  std::string error;
  ASSERT_TRUE(session->Start(&error)) << error;
  std::map<std::string, bool> held;
  bool listed = true;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  while (!session->Finished() && std::chrono::steady_clock::now() < deadline) {
    for (const auto& e : session->PollEvents())
      if (e.text.find("covered: holding") != std::string::npos) held[e.serial] = true;
    for (const auto& d : session->Snapshot().devices)
      if (d.info.serial == "LHR-002169E6") listed = d.info.holdCovered;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  for (const auto& e : session->PollEvents())
    if (e.text.find("covered: holding") != std::string::npos) held[e.serial] = true;
  session->Stop();
  std::filesystem::remove(path);
  EXPECT_FALSE(listed);
  EXPECT_FALSE(held["LHR-002169E6"]);
  EXPECT_TRUE(held["LHR-69965007"]);
}

// No lighthouse headset (a streamed headset under SteamVR): a covered chest swings around the neck of the host's headset
// (SetHostHead); without one, it gets the plain hold.
TEST(CoveredHold, HostHeadCarriesTheChest) {
  const std::string capture = TestCapture("lh2-five-devices/input.lhraw");   // trackers and controllers, no headset
  if (!std::filesystem::exists(capture)) GTEST_SKIP();
  const auto run = [&](bool hostHead) {
    SessionOptions options;
    options.replayPath = capture;
    options.replayRealtime = false;
    options.roomMapPath = "";
    options.settingsPath = "";
    options.replayHideLight = {{"LHR-69965007", 8, 20}};
    options.replayTo = 14;
    auto session = Session::Create(options);
    session->SetHoldCovered(true, false, 60, true, false);
    session->SetBodyRoles({{"LHR-69965007", BodyRole::Chest}});
    if (hostHead) session->SetHostHead(lh::Pose{{0, 1.7, 0}, {1, 0, 0, 0}});
    std::string error;
    EXPECT_TRUE(session->Start(&error)) << error;
    std::string log;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
    const auto poll = [&] {
      for (const auto& e : session->PollEvents())
        if (e.serial == "LHR-69965007") log += e.text + "\n";
    };
    while (!session->Finished() && std::chrono::steady_clock::now() < deadline) {
      poll();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    poll();
    session->Stop();
    return log;
  };
  const std::string with = run(true), without = run(false);
  EXPECT_NE(with.find("moving with the body around the neck"), std::string::npos) << with;
  EXPECT_NE(without.find("covered: holding"), std::string::npos) << without;
  EXPECT_EQ(without.find("moving with the body"), std::string::npos) << without;
}

// A room learned before device model scales were applied (no "modelScale") keeps its
// bases, unlocked and less certain, once: the solver refines them in the same room.
TEST(RoomMap, RoomLearnedWithoutModelScalesIsRefinedOnce) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-scale-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"rooms": [{"id": "room-1", "source": "lh", "updated": 1, "bases": [
          {"serial": 1, "origin": true, "observations": 0, "positionVariance": 0, "rotationVariance": 0,
           "pose": {"position": [0, 0, 0], "orientation": [1, 0, 0, 0]}},
          {"serial": 2, "observations": 500, "positionVariance": 1e-6, "rotationVariance": 1e-7,
           "pose": {"position": [3, 0.5, -2], "orientation": [1, 0, 0, 0]}}]}]})";
  }
  RoomMap room;
  ASSERT_TRUE(room.Load(path));
  room.OnBaseSeen(Config(1), {});
  room.OnBaseSeen(Config(2), {});
  ASSERT_NE(room.Base(2), nullptr);
  EXPECT_FALSE(RoomMap::Locked(*room.Base(2)));
  EXPECT_GE(room.Base(2)->positionVariance, 1e-4);
  EXPECT_LE(room.Base(2)->positionVariance, 0.02 * 0.02);  // still learned (40 keyframes, under 20 mm)
  EXPECT_GE(room.Base(2)->observations, lh::BaseStationState::kLearnedObservations);
  EXPECT_NEAR(room.Base(2)->worldFromBase.translation().x(), 3, 1e-9);  // kept, not reset
  EXPECT_TRUE(room.Base(1)->origin);
  bool said = false;
  for (const auto& line : room.TakeLogs()) said |= line.find("model scales") != std::string::npos;
  EXPECT_TRUE(said);
  ASSERT_TRUE(room.Save(path));
  std::ifstream in(path);
  EXPECT_EQ(nlohmann::json::parse(in).at("rooms")[0].at("modelScale"), lh::runtime::Room::kModelScale);
  in.close();  // Windows can't remove an open file
  RoomMap again;
  ASSERT_TRUE(again.Load(path));
  std::filesystem::remove(path);
  for (const auto& line : again.TakeLogs()) EXPECT_EQ(line.find("model scales"), std::string::npos);
}

// A leg measured standing straight, then placed covered: hip on the waist, shin from the foot tracker's turn.
TEST(BodyCalibration, MeasuresAndBendsALeg) {
  Eigen::Isometry3d waist = Eigen::Isometry3d::Identity();
  waist.translation() = Eigen::Vector3d(0, 1.0, 0);
  Eigen::Isometry3d foot = Eigen::Isometry3d::Identity();
  // the tracker on the ankle, turned on it: its shin axis is wherever up is in its frame
  foot.linear() = Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix();
  foot.translation() = Eigen::Vector3d(0.12, 0.08, 0);
  const auto leg = MeasureLeg(waist, foot);
  ASSERT_TRUE(leg);
  EXPECT_NEAR((foot.linear() * leg->shinAxis - Eigen::Vector3d::UnitY()).norm(), 0, 1e-9);
  EXPECT_NEAR(leg->thigh + leg->shin, 0.83, 0.01);
  // not standing: lying, the waist level with the feet
  Eigen::Isometry3d lying = waist;
  lying.translation().y() = 0.1;
  EXPECT_FALSE(MeasureLeg(lying, foot));
  // standing still: the foot stays where it is
  const Eigen::Vector3d still = CalibratedFoot(*leg, waist, foot.linear(), foot.translation(), 0);
  EXPECT_LT((still - foot.translation()).norm(), 0.01);
  // the shin turned 90 deg forward (knee drawn up, lying): the foot comes up and towards the hip, its bones kept
  const Eigen::Matrix3d bent = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix() * foot.linear();
  const Eigen::Vector3d moved = CalibratedFoot(*leg, waist, bent, foot.translation(), 0);
  const Eigen::Vector3d hip = waist * leg->hipInWaist, knee = moved + leg->shin * (bent * leg->shinAxis);
  EXPECT_NEAR((knee - hip).norm(), leg->thigh, 1e-6);
  EXPECT_GT((moved - foot.translation()).norm(), 0.1);
}

// Roles from where trackers sit, standing, facing -z (the headset's +x is the right).
TEST(BodyCalibration, GuessesRoles) {
  Eigen::Isometry3d head = Eigen::Isometry3d::Identity();
  head.translation() = Eigen::Vector3d(0, 1.65, 0);
  const std::vector<std::pair<std::string, Eigen::Vector3d>> trackers = {
      {"L", Eigen::Vector3d(-0.12, 0.08, 0)}, {"R", Eigen::Vector3d(0.13, 0.09, 0)}, {"W", Eigen::Vector3d(0, 0.98, 0.08)},
      {"C", Eigen::Vector3d(0, 1.30, 0.1)}};
  const auto roles = GuessRoles(head, trackers);
  EXPECT_EQ(roles.at("L"), BodyRole::LeftFoot);
  EXPECT_EQ(roles.at("R"), BodyRole::RightFoot);
  EXPECT_EQ(roles.at("W"), BodyRole::Waist);
  EXPECT_EQ(roles.at("C"), BodyRole::Chest);
  EXPECT_TRUE(GuessRoles(std::nullopt, trackers).empty());
}

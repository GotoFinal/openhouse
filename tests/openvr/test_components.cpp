#include "common/test_paths.hpp"
#include <array>
#include <atomic>
#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include "openvr/hand_skeleton.hpp"
#include "openvr/raw_alignment.hpp"
#include "openvr/steam_rooms.hpp"
#include "openvr/vrchat_calibration.hpp"
#include "runtime/room_map.hpp"
#include <fstream>
#include <set>
#include <sstream>
#include "openvr/room_publisher.hpp"
#ifdef _WIN32
#include <windows.h>
#undef SendMessage  // IVRMailbox::SendMessage, below
#elif defined(__linux__)
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif
#include "openvr/host_frame.hpp"
#include "openvr/haptic_routing.hpp"
#include "openvr/lost_hold.hpp"
#include "openvr/telemetry_server.hpp"
#include "openvr/watchdog.hpp"
#include "openvr/device_abi.hpp"
#include "openvr/stock_hmd.hpp"
#include "openvr/pairing_mailbox.hpp"
#include "lh/angles.hpp"
#include "lh/session.hpp"
#include <cstring>
#include <deque>
#include "common/net.hpp"
#include "lh/log_level.hpp"
#include <chrono>
#include <nlohmann/json.hpp>
#include <thread>
#include "platform/platform.hpp"
#include "transport/usb/haptics.hpp"
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>

TEST(Haptics, MatchesStockEncoding) {
  // Captured from stock on SteamVR Identify (duration 0, 200 Hz, amplitude 0.125):
  // ff 8f 08 00 f4 01 f4 01 01 00 ff.
  const auto identify = lh::usb::HapticReport(200, .125, 0);
  const std::array<uint8_t, 11> captured{0xff, 0x8f, 0x08, 0x00, 0xf4, 0x01, 0xf4, 0x01, 0x01, 0x00, 0xff};
  for (size_t i = 0; i < captured.size(); ++i) EXPECT_EQ(identify[i], captured[i]) << i;
  // 0x3f4e50, regular pulse: period 5 ms <= 7.998 ms, so on = a*(T/2 - 80us) + 80us.
  const auto r = lh::usb::HapticReport(200, .5, .1);
  EXPECT_NEAR(r[4] + 256 * r[5], 1290, 1);
  EXPECT_NEAR(r[6] + 256 * r[7], 3710, 1);
  EXPECT_EQ(r[8] + 256 * r[9], 20);
  const auto stop = lh::usb::HapticReport(0, 0, 0);
  EXPECT_EQ(stop[4] + stop[5] + stop[6] + stop[7] + stop[8] + stop[9], 0);
  const auto invalid = lh::usb::HapticReport(NAN, 1, 1);
  EXPECT_EQ(invalid[6] + invalid[7] + invalid[8] + invalid[9], 0);
  const auto bounded = lh::usb::HapticReport(1e9, 1e9, 1e9);  // stock caps at 300 us x 33333
  EXPECT_EQ(bounded[8] + 256 * bounded[9], 0x8235);
}

TEST(DeviceCommands, PowerOffWireFormat) {
  const auto report = lh::usb::PowerOffReport();
  EXPECT_EQ(report.size(), 64u);
  EXPECT_EQ(report[0], 0xff); EXPECT_EQ(report[1], 0x9f); EXPECT_EQ(report[2], 4);
  EXPECT_EQ(std::string(report.begin() + 3, report.begin() + 7), "off!");
  for (size_t i = 7; i < report.size(); ++i) EXPECT_EQ(report[i], 0);
}

// As stock and lighthouse_console send it to a quiet dongle: report ff, opcode a1, no data.
TEST(DeviceCommands, ReceiverKeepaliveWireFormat) {
  const auto report = lh::usb::ReceiverKeepaliveReport();
  EXPECT_EQ(report.size(), 64u);
  EXPECT_EQ(report[0], 0xff);
  EXPECT_EQ(report[1], 0xa1);
  for (size_t i = 2; i < report.size(); ++i) EXPECT_EQ(report[i], 0);
}

TEST(DeviceCommands, RoutesModernAndLegacyHapticsWithoutBroadcast) {
  vr::VREvent_t e{}; e.eventType = vr::VREvent_Input_HapticVibration;
  e.trackedDeviceIndex = vr::k_unTrackedDeviceIndexInvalid;
  e.data.hapticVibration.containerHandle = 100;
  e.data.hapticVibration.componentHandle = 200;
  EXPECT_TRUE(lh::openvr::MatchesHaptic(e, 2, 100, 200));
  e.data.hapticVibration.containerHandle = 0;
  EXPECT_TRUE(lh::openvr::MatchesHaptic(e, 2, 100, 200));
  e.data.hapticVibration.componentHandle = 0;
  EXPECT_FALSE(lh::openvr::MatchesHaptic(e, 2, 100, 200));
  e.trackedDeviceIndex = 2;
  EXPECT_TRUE(lh::openvr::MatchesHaptic(e, 2, 100, 200));
  EXPECT_FALSE(lh::openvr::MatchesHaptic(e, 3, 101, 201));
  e.data.hapticVibration.componentHandle = 999;
  EXPECT_FALSE(lh::openvr::MatchesHaptic(e, 2, 100, 200));
}

// Monado's steamvr_lh (ControllerDevice::set_output): the device Activate(n)'d gets
// container n + 1 from TrackedDeviceToPropertyContainer, but its haptic events carry
// container n and device index n - 1. The component handle is what identifies it.
TEST(DeviceCommands, RoutesMonadoHapticsByComponent) {
  vr::VREvent_t e{}; e.eventType = vr::VREvent_Input_HapticVibration;
  const uint32_t first = 1, second = 2;  // Activate(device_idx + 1)
  e.trackedDeviceIndex = second - 1;
  e.data.hapticVibration.containerHandle = second;      // Monado's container_handle
  e.data.hapticVibration.componentHandle = 0x2000000a;  // second's /output/haptic
  EXPECT_TRUE(lh::openvr::MatchesHaptic(e, second, second + 1, 0x2000000a));
  // the first device's container is the event's: it must still not vibrate
  EXPECT_FALSE(lh::openvr::MatchesHaptic(e, first, first + 1, 0x20000005));
  EXPECT_FALSE(lh::openvr::MatchesHaptic(e, first, second, 0x20000005));
}

namespace {
// Model-space (root-relative) joint positions and rotations, OpenVR's parent chain.
std::array<Eigen::Isometry3f, 26> Globals(const lh::openvr::HandSkeleton::Bones& b) {
  static constexpr int parent[26] = {-1,0,1,2,3,4,1,6,7,8,9,1,11,12,13,14,1,16,17,18,19,1,21,22,23,24};
  std::array<Eigen::Isometry3f, 26> g;
  for (int i = 0; i < 26; ++i) {
    Eigen::Isometry3f local = Eigen::Isometry3f::Identity();
    local.linear() = Eigen::Quaternionf(b[i].orientation.w, b[i].orientation.x, b[i].orientation.y, b[i].orientation.z).toRotationMatrix();
    local.translation() = Eigen::Vector3f(b[i].position.v[0], b[i].position.v[1], b[i].position.v[2]);
    g[i] = parent[i] < 0 ? local : g[parent[i]] * local;
  }
  return g;
}
float Deg(const vr::VRBoneTransform_t& b) { return 2 * std::acos(std::min(1.f, std::abs(b.orientation.w))) * 57.29578f; }
}  // namespace

TEST(Skeleton, ValidArticulationAndOpenVRLeftHand) {
  const char* file = std::getenv("LH_HAND_POSES");
  if (!file) GTEST_SKIP() << "set LH_HAND_POSES to Valve's installed vr_glove_right_poses.glb";
  lh::openvr::HandSkeleton right, left;
  std::string error;
  ASSERT_TRUE(right.Load(file, false, &error)) << error;
  ASSERT_TRUE(left.Load(file, true, &error)) << error;
  lh::ControllerInput input;
  const auto open = right.Evaluate(input, true);
  input.fingerIndex = .9; input.fingerMiddle = .8; input.fingerRing = .7; input.fingerPinky = .6;
  input.aTouch = true; input.bTouch = true;
  for (bool controller : {true, false}) {
    const auto r = right.Evaluate(input, controller), l = left.Evaluate(input, controller);
    const auto gr = Globals(r), gl = Globals(l);
    bool moved = false, thumb = false;
    for (int i = 0; i < 31; ++i) {
      const auto& q = r[i].orientation;
      EXPECT_NEAR(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z, 1, 1e-5);
      if (i > 6 && std::abs(q.z - open[i].orientation.z) > .01) moved = true;
      if (i >= 3 && i <= 4 && std::abs(q.z - open[i].orientation.z) > .01) thumb = true;
    }
    EXPECT_TRUE(moved);
    EXPECT_TRUE(thumb) << "a touched face button curls the thumb";
    for (int i = 0; i < 26; ++i) {
      // The hands are mirror images in model space...
      EXPECT_NEAR(gl[i].translation().x(), -gr[i].translation().x(), 1e-5) << i;
      EXPECT_NEAR(gl[i].translation().y(), gr[i].translation().y(), 1e-5) << i;
      EXPECT_NEAR(gl[i].translation().z(), gr[i].translation().z(), 1e-5) << i;
      // ...with OpenVR's bone frames: inside a finger the left bone has the right one's
      // rotation and the negated offset (Valve's reference left/right open hands).
      const bool inFinger = i >= 3 && i != 6 && i != 11 && i != 16 && i != 21;
      if (inFinger) {
        for (int k = 0; k < 3; ++k) EXPECT_NEAR(l[i].position.v[k], -r[i].position.v[k], 1e-5) << i;
        EXPECT_NEAR(std::abs(l[i].orientation.w * r[i].orientation.w + l[i].orientation.x * r[i].orientation.x +
                             l[i].orientation.y * r[i].orientation.y + l[i].orientation.z * r[i].orientation.z), 1, 1e-5) << i;
      }
    }
    // Aux bones sit on the fingertips they summarize.
    for (int f = 0; f < 5; ++f)
      EXPECT_LT((Eigen::Vector3f(l[26 + f].position.v) - gl[f == 0 ? 5 : 10 + (f - 1) * 5].translation()).norm(), 1e-5);
  }
  // Without the controller (all Monado reads): a full grip closes every finger into
  // a fist, the index included; with it, the fingers wrap the handle.
  input = {};
  input.fingerIndex = input.fingerMiddle = input.fingerRing = input.fingerPinky = 1;
  input.trigger = 1;
  const auto fist = right.Evaluate(input, false);
  const auto openHand = right.Evaluate(lh::ControllerInput{}, false);
  for (int f = 0; f < 4; ++f) {
    float bend = 0;
    for (int k = 7; k <= 9; ++k) bend += Deg(fist[size_t(k + 5 * f)]);
    EXPECT_GT(bend, 150) << "finger " << f << " closes";
    EXPECT_LT(bend, 300) << "finger " << f << " stays a fist";
  }
  EXPECT_GT(Deg(fist[8]), Deg(openHand[8]) + 40) << "the index closes all the way";
}

// The thumb has its own pose for what it rests on, as the stock Index hand: A, B,
// both, the stick (by deflection) and the pad (by position), in both motion ranges.
TEST(Skeleton, ThumbFollowsWhatItTouchesSmoothly) {
  const char* file = std::getenv("LH_HAND_POSES");
  if (!file) GTEST_SKIP() << "set LH_HAND_POSES to Valve's installed vr_glove_right_poses.glb";
  lh::openvr::HandSkeleton hand;
  std::string error;
  ASSERT_TRUE(hand.Load(file, false, &error)) << error;
  auto tip = [](const lh::openvr::HandSkeleton::Bones& b) { return Eigen::Vector3f(b[26].position.v); };
  for (bool controller : {true, false}) {
    std::vector<std::pair<std::string, lh::ControllerInput>> cases;
    lh::ControllerInput in;
    cases.push_back({"rest", in});
    in = {}; in.aClick = in.aTouch = true; cases.push_back({"A pressed", in});
    in = {}; in.bClick = in.bTouch = true; cases.push_back({"B pressed", in});
    in = {}; in.thumbstickTouch = true; cases.push_back({"stick", in});
    in.thumbstickX = 1; cases.push_back({"stick right", in});
    in = {}; in.trackpadTouch = true; in.trackpadY = 1; cases.push_back({"pad top", in});
    in.trackpadY = -1; cases.push_back({"pad bottom", in});
    std::vector<Eigen::Vector3f> tips;
    for (const auto& [name, input] : cases) tips.push_back(tip(hand.Evaluate(input, controller)));
    for (size_t i = 0; i < tips.size(); ++i)
      for (size_t k = i + 1; k < tips.size(); ++k) {
        if (!controller && (cases[i].first == "A pressed" || cases[i].first == "B pressed") &&
            (cases[k].first == "A pressed" || cases[k].first == "B pressed")) continue;  // both curl onto the buttons
        if (!controller && cases[i].first == "rest" && cases[k].first == "pad top") continue;  // stock: the pad's top is the rest pose
        EXPECT_GT((tips[i] - tips[k]).norm(), 0.002f) << (controller ? "with" : "without") << " controller: "
                                                      << cases[i].first << " vs " << cases[k].first;
      }
  }
  // Moving from the stick to the pad fades: no frame jumps the thumb tip by > 1 cm.
  lh::openvr::HandSkeleton live = hand;
  lh::ControllerInput in;
  in.thumbstickTouch = true;
  for (int i = 0; i < 100; ++i) live.Update(in, 0.005);
  for (bool controller : {true, false}) {
    lh::openvr::HandSkeleton step = live;
    lh::ControllerInput pad;
    pad.trackpadTouch = true; pad.trackpadY = -1;
    Eigen::Vector3f last = tip(step.Current(controller));
    float largest = 0;
    for (int i = 0; i < 200; ++i) {
      step.Update(pad, 0.005);
      const Eigen::Vector3f now = tip(step.Current(controller));
      largest = std::max(largest, (now - last).norm());
      last = now;
    }
    EXPECT_LT(largest, 0.01f) << (controller ? "with" : "without") << " controller";
    EXPECT_LT((last - tip(hand.Evaluate(pad, controller))).norm(), 1e-4f) << "settles on the pad pose";
  }
  live.Update(in, 0.005);
  EXPECT_FALSE(hand.Load("/nonexistent.glb", false, &error));
}

// lighthousedb.json still levels the room the way the stock driver last saw the origin (a
// base since moved: 40 deg off); our room is level (RoomMap::LevelOrigin). The host frame
// keeps SteamVR's origin and yaw but comes out level.
TEST(RawAlignment, TakesTheLevelFromOurRoomNotAStaleDatabase) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-rawalign-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.698, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 0, 0, 0], "variance": 0}}]}],
           "base_stations": [{"config": {"serialNumber": 1, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::RawAlignment alignment;
  std::string error;
  ASSERT_TRUE(alignment.Load(path, &error)) << error;
  std::filesystem::remove(path);
  // our room: the origin levelled by its accelerometer, which says it's upright
  lh::SessionSnapshot snapshot;
  lh::BaseStationState base;
  base.id = 1; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  ASSERT_TRUE(alignment.Update(snapshot));
  const Eigen::Isometry3d raw = alignment.RawFromWorld();
  EXPECT_NEAR((raw.rotation() * Eigen::Vector3d::UnitY()).y(), 1.0, 1e-9);  // level
  EXPECT_LT(raw.translation().norm(), 1e-9);                                 // SteamVR's origin
  // yaw: the smallest turn from SteamVR's frame, so a horizontal heading stays put
  const Eigen::Vector3d heading = raw.rotation() * Eigen::Vector3d::UnitX();
  EXPECT_NEAR(heading.y(), 0.0, 1e-9);
  EXPECT_EQ(alignment.RoomId(), "steamvr-77");
}

// A small disagreement with lighthousedb.json's level (the stock driver's estimate from Valve's
// accelerometers, maybe years old: 2 deg here; 1.4-1.9 deg in a user's universe, the view leaning
// one way facing forward and the other turned around). Until our room's level settles, SteamVR's
// frame is kept as it is; then it glides to our level about SteamVR's origin (the floor there
// stays) and is held: our room re-levelling afterwards changes nothing in the host frame.
TEST(RawAlignment, LevelsSmallDifferencesOnceOurLevelSettlesAndNeverDrifts) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-rawalign2-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.035, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 1, 2, 3], "variance": 0}}]}],
           "base_stations": [{"config": {"serialNumber": 1, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::RawAlignment alignment;
  std::string error;
  ASSERT_TRUE(alignment.Load(path, &error)) << error;
  std::filesystem::remove(path);
  lh::SessionSnapshot snapshot;
  lh::BaseStationState base;
  base.id = 1; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  const auto tilt = [&] { return std::acos(std::clamp((alignment.RawFromWorld().rotation() * Eigen::Vector3d::UnitY()).y(), -1.0, 1.0)); };
  ASSERT_TRUE(alignment.Update(snapshot));
  const Eigen::Isometry3d steam = alignment.RawFromWorld();
  EXPECT_GT(tilt(), 0.03) << "SteamVR's 2 deg tilt, while our level isn't known";
  EXPECT_LT(alignment.LevelTrimDegrees(), 0);
  const Eigen::Vector3d originInWorld = steam.inverse() * Eigen::Vector3d::Zero();
  // our level settles: the frame glides to it, never by more than 0.5 deg/s
  snapshot.levelSettled = true;
  double last = tilt();
  for (int i = 1; i <= 100; ++i) {
    snapshot.hostTime = 0.1 * i;
    ASSERT_TRUE(alignment.Update(snapshot));
    EXPECT_LE(std::abs(tilt() - last), 0.5 * 0.0175 * 0.1 + 1e-9);
    last = tilt();
  }
  EXPECT_NEAR(alignment.LevelTrimDegrees(), 2.0, 0.1);
  EXPECT_LT(tilt(), 1e-6) << "level";
  EXPECT_LT((alignment.RawFromWorld() * originInWorld).norm(), 1e-9) << "SteamVR's origin (the floor there) stays";
  const Eigen::Vector3d heading = alignment.RawFromWorld().rotation() * Eigen::Vector3d::UnitX();
  EXPECT_NEAR(std::atan2(-heading.z(), heading.x()), 0.0, 1e-3) << "SteamVR's heading kept";
  // then our room re-levels by 1 deg: the anchor's raw pose, and every device's, stay
  const Eigen::Isometry3d anchorRaw = alignment.RawFromWorld();
  const Eigen::Quaterniond turn(Eigen::AngleAxisd(0.017, Eigen::Vector3d::UnitX()));
  snapshot.bases[0].worldFromBase.orientation = {turn.w(), turn.x(), turn.y(), turn.z()};
  snapshot.hostTime += 0.1;
  ASSERT_TRUE(alignment.Update(snapshot));
  EXPECT_TRUE((alignment.RawFromWorld() * Eigen::Isometry3d(turn)).isApprox(anchorRaw, 1e-9));
}

// A room reset makes a new room with its own level: the frame is levelled to it again, not left with the
// trim decided against the old room (the view stayed tilted until SteamVR restarted).
TEST(RawAlignment, LevelsAgainAfterARoomReset) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-rawalign4-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.035, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 1, 2, 3], "variance": 0}}]}],
           "base_stations": [{"config": {"serialNumber": 1, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::RawAlignment alignment;
  std::string error;
  ASSERT_TRUE(alignment.Load(path, &error)) << error;
  std::filesystem::remove(path);
  lh::SessionSnapshot snapshot;
  snapshot.roomId = "room-a";
  lh::BaseStationState base;
  base.id = 1; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  snapshot.levelSettled = true;
  const auto tilt = [&] { return std::acos(std::clamp((alignment.RawFromWorld().rotation() * Eigen::Vector3d::UnitY()).y(), -1.0, 1.0)); };
  for (int i = 0; i <= 100; ++i) { snapshot.hostTime = 0.1 * i; ASSERT_TRUE(alignment.Update(snapshot)); }
  ASSERT_LT(tilt(), 1e-6);
  // reset: a new room, whose level puts the same base 1.5 deg differently; still learning its level
  snapshot.roomId = "room-b";
  snapshot.levelSettled = false;
  const Eigen::Quaterniond turn(Eigen::AngleAxisd(0.026, Eigen::Vector3d::UnitZ()));
  snapshot.bases[0].worldFromBase.orientation = {turn.w(), turn.x(), turn.y(), turn.z()};
  snapshot.hostTime += 0.1;
  ASSERT_TRUE(alignment.Update(snapshot));
  double last = tilt();
  for (int i = 0; i < 50; ++i) {
    snapshot.hostTime += 0.1;
    ASSERT_TRUE(alignment.Update(snapshot));
    EXPECT_LE(std::abs(tilt() - last), 0.5 * 0.0175 * 0.1 + 1e-9);
    last = tilt();
  }
  EXPECT_LT(tilt(), 1e-6) << "glided to the new room's level while it is learned";
  const Eigen::Quaterniond passing(Eigen::AngleAxisd(0.28, Eigen::Vector3d::UnitX()));
  snapshot.bases[0].worldFromBase.orientation = {passing.w(), passing.x(), passing.y(), passing.z()};
  for (int i = 0; i < 5; ++i) { snapshot.hostTime += 0.1; ASSERT_TRUE(alignment.Update(snapshot)); }
  snapshot.bases[0].worldFromBase.orientation = {turn.w(), turn.x(), turn.y(), turn.z()};
  snapshot.hostTime += 0.1;
  ASSERT_TRUE(alignment.Update(snapshot));
  EXPECT_LT(tilt(), 1e-6) << "a passing 16 deg level isn't followed";
  snapshot.levelSettled = true;
  for (int i = 0; i < 100; ++i) { snapshot.hostTime += 0.1; ASSERT_TRUE(alignment.Update(snapshot)); }
  EXPECT_LT(tilt(), 1e-6) << "levelled to the new room";
  EXPECT_EQ(alignment.LevelTrimDecisions(), 2);
}

// After a reset onto a level too far off to follow, the old room's trim doesn't stay: the frame is SteamVR's
// own, as a fresh session would have it, until the new level is decided.
TEST(RawAlignment, ARoomResetTooFarOffToFollowDropsTheOldTrim) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-rawalign6-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.035, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 1, 2, 3], "variance": 0}}]}],
           "base_stations": [{"config": {"serialNumber": 1, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::RawAlignment alignment, fresh;
  std::string error;
  ASSERT_TRUE(alignment.Load(path, &error)) << error;
  ASSERT_TRUE(fresh.Load(path, &error)) << error;
  std::filesystem::remove(path);
  lh::SessionSnapshot snapshot;
  snapshot.roomId = "room-a";
  lh::BaseStationState base;
  base.id = 1; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  snapshot.levelSettled = true;
  for (int i = 0; i <= 100; ++i) { snapshot.hostTime = 0.1 * i; ASSERT_TRUE(alignment.Update(snapshot)); }
  ASSERT_NEAR(alignment.LevelTrimDegrees(), 2.0, 0.1);

  snapshot.roomId = "room-b";
  snapshot.levelSettled = false;
  const Eigen::Quaterniond turn(Eigen::AngleAxisd(0.07, Eigen::Vector3d::UnitZ()));
  snapshot.bases[0].worldFromBase.orientation = {turn.w(), turn.x(), turn.y(), turn.z()};
  for (int i = 0; i < 300; ++i) { snapshot.hostTime += 0.1; ASSERT_TRUE(alignment.Update(snapshot)); }
  ASSERT_TRUE(fresh.Update(snapshot));
  EXPECT_TRUE(alignment.RawFromWorld().isApprox(fresh.RawFromWorld(), 1e-9));
}

// A level read at a passing moment (after a room reset: 16.5 deg, while the new room agreed with the old one to
// 0.4 deg) isn't glided to: a large trim waits for a second look that agrees.
TEST(RawAlignment, ALargeLevelIsTakenOnlyWhenASecondLookAgrees) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-rawalign5-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.0, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 1, 2, 3], "variance": 0}}]}],
           "base_stations": [{"config": {"serialNumber": 1, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::RawAlignment alignment;
  std::string error;
  ASSERT_TRUE(alignment.Load(path, &error)) << error;
  std::filesystem::remove(path);
  lh::SessionSnapshot snapshot;
  snapshot.roomId = "room-a";
  lh::BaseStationState base;
  base.id = 1; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  snapshot.levelSettled = true;
  const auto tilt = [&] { return std::acos(std::clamp((alignment.RawFromWorld().rotation() * Eigen::Vector3d::UnitY()).y(), -1.0, 1.0)); };
  for (int i = 0; i <= 50; ++i) { snapshot.hostTime = 0.1 * i; ASSERT_TRUE(alignment.Update(snapshot)); }
  ASSERT_LT(tilt(), 1e-6);
  // reset: the new room settles while, for a moment, its origin reads 16 deg off; then it agrees again
  snapshot.roomId = "room-b";
  const Eigen::Quaterniond off(Eigen::AngleAxisd(0.28, Eigen::Vector3d::UnitZ()));
  snapshot.bases[0].worldFromBase.orientation = {off.w(), off.x(), off.y(), off.z()};
  snapshot.hostTime += 0.1;
  ASSERT_TRUE(alignment.Update(snapshot));
  snapshot.bases[0].worldFromBase.orientation = {1, 0, 0, 0};
  double worst = 0;
  for (int i = 0; i < 300; ++i) {
    snapshot.hostTime += 0.1;
    ASSERT_TRUE(alignment.Update(snapshot));
    worst = std::max(worst, tilt());
  }
  EXPECT_LT(worst, 1e-6) << "never tilted toward the passing 16 deg";
  EXPECT_NEAR(alignment.LevelTrimDegrees(), 0.0, 1e-6);
  // a large difference that lasts is taken (a base moved since SteamVR saw it), once confirmed
  snapshot.roomId = "room-c";
  const Eigen::Quaterniond moved(Eigen::AngleAxisd(0.07, Eigen::Vector3d::UnitZ()));
  snapshot.bases[0].worldFromBase.orientation = {moved.w(), moved.x(), moved.y(), moved.z()};
  for (int i = 0; i < 300; ++i) { snapshot.hostTime += 0.1; ASSERT_TRUE(alignment.Update(snapshot)); }
  EXPECT_NEAR(alignment.LevelTrimDegrees(), 4.01, 0.05);
  EXPECT_LT(tilt(), 1e-6);
}

// Walking into another room of the same universe, whose stations were moved since SteamVR saw them: its
// anchor is 23 deg off SteamVR's level. Taken at once after the second look, not glided in after the new
// room's level settles.
TEST(RawAlignment, AnotherRoomGrosslyOffIsLevelledOnceASecondLookAgrees) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-rawalign6-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.0, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 1, 2, 3], "variance": 0}}]}],
           "base_stations": [{"config": {"serialNumber": 1, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::RawAlignment alignment;
  std::string error;
  ASSERT_TRUE(alignment.Load(path, &error)) << error;
  std::filesystem::remove(path);
  lh::SessionSnapshot snapshot;
  snapshot.roomId = "room-a";
  lh::BaseStationState base;
  base.id = 1; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  snapshot.levelSettled = true;
  const auto tilt = [&] { return std::acos(std::clamp((alignment.RawFromWorld().rotation() * Eigen::Vector3d::UnitY()).y(), -1.0, 1.0)); };
  for (int i = 0; i <= 50; ++i) { snapshot.hostTime = 0.1 * i; ASSERT_TRUE(alignment.Update(snapshot)); }
  ASSERT_LT(tilt(), 1e-6);
  EXPECT_LT(alignment.LevelFixDegrees(), 0);
  snapshot.roomId = "room-b";
  snapshot.levelSettled = false;
  const Eigen::Quaterniond off(Eigen::AngleAxisd(0.40, Eigen::Vector3d::UnitZ()));
  snapshot.bases[0].worldFromBase.orientation = {off.w(), off.x(), off.y(), off.z()};
  for (int i = 0; i < 50; ++i) { snapshot.hostTime += 0.1; ASSERT_TRUE(alignment.Update(snapshot)); }
  EXPECT_GT(tilt(), 0.39) << "until the second look";
  for (int i = 0; i < 60; ++i) { snapshot.hostTime += 0.1; ASSERT_TRUE(alignment.Update(snapshot)); }
  EXPECT_LT(tilt(), 1e-6) << "level, with the new room's own level still unsettled";
  EXPECT_NEAR(alignment.LevelFixDegrees(), 22.9, 0.1);
  snapshot.levelSettled = true;
  for (int i = 0; i < 300; ++i) { snapshot.hostTime += 0.1; ASSERT_TRUE(alignment.Update(snapshot)); }
  EXPECT_LT(tilt(), 1e-6) << "the trim decided after it finds nothing left";
  EXPECT_NEAR(alignment.LevelTrimDegrees(), 0.0, 1e-6);
}

// Walking back and forth between two rooms of a universe whose rooms need different levels: each room's is
// taken again at once, and a third room whose own level has settled is levelled after a one-second look.
TEST(RawAlignment, RoomsEnteredAgainKeepTheirLevel) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-rawalign8-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.0, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 1, 2, 3], "variance": 0}}]}],
           "base_stations": [{"config": {"serialNumber": 1, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::RawAlignment alignment;
  std::string error;
  ASSERT_TRUE(alignment.Load(path, &error)) << error;
  std::filesystem::remove(path);
  lh::SessionSnapshot snapshot;
  lh::BaseStationState base;
  base.id = 1; base.known = base.seen = base.origin = true;
  snapshot.bases.push_back(base);
  const auto tilt = [&] { return std::acos(std::clamp((alignment.RawFromWorld().rotation() * Eigen::Vector3d::UnitY()).y(), -1.0, 1.0)); };
  const auto enter = [&](const char* room, double angle, bool settled) {
    snapshot.roomId = room;
    snapshot.levelSettled = settled;
    const Eigen::Quaterniond q(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
    snapshot.bases[0].worldFromBase.orientation = {q.w(), q.x(), q.y(), q.z()};
  };
  const auto run = [&](double seconds) {
    for (int i = 0; i < int(seconds * 10 + 0.5); ++i) { snapshot.hostTime += 0.1; ASSERT_TRUE(alignment.Update(snapshot)); }
  };
  enter("room-a", 0.0, true);
  run(5);
  ASSERT_LT(tilt(), 1e-6);
  enter("room-b", 0.40, false);
  run(11);
  ASSERT_LT(tilt(), 1e-6);
  ASSERT_EQ(alignment.LevelFixDecisions(), 1);
  for (int walk = 0; walk < 2; ++walk) {
    enter("room-a", 0.0, true);
    run(0.1);
    EXPECT_LT(tilt(), 1e-6) << "back in room a, walk " << walk;
    run(5);
    enter("room-b", 0.40, false);
    run(0.1);
    EXPECT_LT(tilt(), 1e-6) << "back in room b, walk " << walk;
    run(5);
  }
  EXPECT_EQ(alignment.LevelFixDecisions(), 1);
  enter("room-c", -0.30, true);
  run(0.5);
  EXPECT_GT(tilt(), 0.2) << "before its second look";
  run(1);
  EXPECT_LT(tilt(), 1e-6);
  EXPECT_EQ(alignment.LevelFixDecisions(), 2);
}

// openhouse-level: the frame takes our room's level on the next update, before our level has settled;
// once it settles, the frame glides to the settled level and holds it.
TEST(RawAlignment, LevelNowTakesOurLevelAtOnce) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-rawalign7-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.035, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 1, 2, 3], "variance": 0}}]}],
           "base_stations": [{"config": {"serialNumber": 1, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::RawAlignment alignment;
  std::string error;
  ASSERT_TRUE(alignment.Load(path, &error)) << error;
  std::filesystem::remove(path);
  EXPECT_FALSE(alignment.LevelNow()) << "no anchor yet";
  lh::SessionSnapshot snapshot;
  lh::BaseStationState base;
  base.id = 1; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  const auto tilt = [&] { return std::acos(std::clamp((alignment.RawFromWorld().rotation() * Eigen::Vector3d::UnitY()).y(), -1.0, 1.0)); };
  ASSERT_TRUE(alignment.Update(snapshot));
  ASSERT_GT(tilt(), 0.03);
  const Eigen::Vector3d originInWorld = alignment.RawFromWorld().inverse() * Eigen::Vector3d::Zero();
  ASSERT_TRUE(alignment.LevelNow());
  snapshot.hostTime = 0.1;
  ASSERT_TRUE(alignment.Update(snapshot));
  EXPECT_LT(tilt(), 1e-6);
  EXPECT_LT((alignment.RawFromWorld() * originInWorld).norm(), 1e-9) << "about SteamVR's origin, like the trim";
  // our level settles 1 deg away from the accelerometer's
  snapshot.levelSettled = true;
  const Eigen::Quaterniond relevel(Eigen::AngleAxisd(0.0175, Eigen::Vector3d::UnitX()));
  snapshot.bases[0].worldFromBase.orientation = {relevel.w(), relevel.x(), relevel.y(), relevel.z()};
  for (int i = 2; i <= 300; ++i) { snapshot.hostTime = 0.1 * i; ASSERT_TRUE(alignment.Update(snapshot)); }
  EXPECT_LT(tilt(), 1e-6);
  EXPECT_EQ(alignment.LevelTrimDecisions(), 2);
  // pressed again with the level settled: held from then on
  ASSERT_TRUE(alignment.LevelNow());
  for (int i = 301; i <= 400; ++i) { snapshot.hostTime = 0.1 * i; ASSERT_TRUE(alignment.Update(snapshot)); }
  EXPECT_LT(tilt(), 1e-6);
  EXPECT_EQ(alignment.LevelTrimDecisions(), 3);
}

// A room whose level never settles still gets SteamVR's frame levelled, after a wait.
TEST(RawAlignment, LevelsAfterAWaitWhenOurLevelNeverSettles) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-rawalign3-" + std::to_string(lh::platform::ProcessId()) + ".json")).string();
  {
    std::ofstream f(path);
    f << R"({"known_universes": [{"id": "77", "tilt": {"pitch": 0.035, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 0, 0, 0], "variance": 0}}]}],
           "base_stations": [{"config": {"serialNumber": 1, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::RawAlignment alignment;
  std::string error;
  ASSERT_TRUE(alignment.Load(path, &error)) << error;
  std::filesystem::remove(path);
  lh::SessionSnapshot snapshot;
  lh::BaseStationState base;
  base.id = 1; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  for (int i = 0; i <= 1190; ++i) { snapshot.hostTime = 0.1 * i; ASSERT_TRUE(alignment.Update(snapshot)); }
  EXPECT_LT(alignment.LevelTrimDegrees(), 0) << "still waiting at 119 s";
  for (int i = 1191; i <= 1300; ++i) { snapshot.hostTime = 0.1 * i; ASSERT_TRUE(alignment.Update(snapshot)); }
  EXPECT_GT(alignment.LevelTrimDegrees(), 1.9);
  EXPECT_NEAR((alignment.RawFromWorld().rotation() * Eigen::Vector3d::UnitY()).y(), 1.0, 1e-9);
}

TEST(RawAlignment, PreservesHostFrameAcrossRoomRebuild) {
  const std::string file = TestCapture("session-20261016-142931Z-147083/lighthousedb.json");
  if (!std::filesystem::exists(file)) GTEST_SKIP();
  lh::openvr::RawAlignment alignment;
  std::string error;
  ASSERT_TRUE(alignment.Load(file, &error)) << error;
  lh::SessionSnapshot snapshot;
  lh::BaseStationState base;
  base.id = 0xA101B835; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  ASSERT_TRUE(alignment.Update(snapshot));
  const Eigen::Isometry3d original = alignment.RawFromWorld();
  snapshot.bases[0].worldFromBase.position = {1, 2, 3};
  ASSERT_TRUE(alignment.Update(snapshot));
  const auto fixed = alignment.RawFromWorld() * Eigen::Vector3d(1, 2, 3);
  EXPECT_LT((fixed - original.translation()).norm(), 1e-9);
  EXPECT_EQ(alignment.RoomId(), "steamvr-1770781428");
  snapshot.bases.clear();
  EXPECT_FALSE(alignment.Update(snapshot));
  EXPECT_TRUE(alignment.RoomId().empty());
}

#if defined(__linux__) || defined(_WIN32)
// What a reader (an alignment tool) sees: the room under its published name, same layout on
// Linux and Windows, with a live beat until the driver closes it.
TEST(RoomPublisher, PublishesTheRoomWhereReadersLookForIt) {
  lh::SessionSnapshot snapshot;
  snapshot.roomId = "room-test";
  lh::BaseStationState base;
  base.serial = "LHB-A101B835"; base.id = 0xA101B835; base.known = base.seen = base.origin = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  base.worldFromBase.position = {1, 2, 3};
  snapshot.bases.push_back(base);
  lh::openvr::RoomPublisher publisher;
  publisher.Publish(snapshot, Eigen::Isometry3d::Identity(), 0);
#ifdef _WIN32
  HANDLE mapping = OpenFileMappingA(FILE_MAP_READ, FALSE, OPENHOUSE_ROOM_WIN32_NAME);
  ASSERT_NE(mapping, nullptr);
  const auto* room = static_cast<const openhouse_room*>(MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, sizeof(openhouse_room)));
  const int pid = int(GetCurrentProcessId());
#else
  const std::string path = OPENHOUSE_ROOM_PATH_PREFIX + std::to_string(unsigned(getuid()));
  const int fd = shm_open(path.c_str(), O_RDONLY, 0);
  ASSERT_GE(fd, 0);
  void* m = mmap(nullptr, sizeof(openhouse_room), PROT_READ, MAP_SHARED, fd, 0);
  close(fd);
  ASSERT_NE(m, MAP_FAILED);
  const auto* room = static_cast<const openhouse_room*>(m);
  const int pid = int(getpid());
#endif
  ASSERT_NE(room, nullptr);
  EXPECT_EQ(room->magic, OPENHOUSE_ROOM_MAGIC);
  EXPECT_EQ(room->version, uint32_t(OPENHOUSE_ROOM_VERSION));
  EXPECT_EQ(room->pid, pid);
  EXPECT_EQ(room->seq % 2, 0u);
  EXPECT_GT(room->beat, 0);
  EXPECT_STREQ(room->room, "room-test");
  ASSERT_EQ(room->count, 1);
  EXPECT_STREQ(room->bases[0].serial, "LHB-A101B835");
  EXPECT_EQ(room->bases[0].origin, 1);
  EXPECT_DOUBLE_EQ(room->bases[0].p[2], 3);
  publisher.Close();
  EXPECT_EQ(room->beat, 0);  // still mapped here: readers see the driver left
#ifdef _WIN32
  UnmapViewOfFile(room);
  CloseHandle(mapping);
#else
  munmap(m, sizeof(openhouse_room));
#endif
}
#endif

TEST(RoomPublisher, SettlesAfterTheRoomStopsMovingAndBumpsTheEpochOnARealChange) {
  using lh::openvr::RoomSettle;
  RoomSettle s;
  Eigen::Isometry3d a = Eigen::Isometry3d::Identity(), b = Eigen::Isometry3d::Identity();
  b.translation() = Eigen::Vector3d(3, 0, 1);
  auto room = [&](double sigmaB) {
    return std::vector<RoomSettle::Base>{{"LHB-A", true, true, a, 0, false, true},
                                         {"LHB-B", true, true, b, sigmaB, false, sigmaB <= RoomSettle::kMaxSigma}};
  };
  double t = 0;
  EXPECT_FALSE(s.Update({{"LHB-A", true, true, a, 0, false, true}, {"LHB-B", true, false, b, 0, false, true}}, t));  // B not placed
  for (; t < 2.9; t += 0.25) EXPECT_FALSE(s.Update(room(0.001), t)) << t;
  for (; t < 8; t += 0.25) {  // B moves 2.4 cm per second: never still
    b.translation().x() += 0.006;
    EXPECT_FALSE(s.Update(room(0.001), t)) << t;
  }
  const double stop = t;
  for (; t < stop + 2.6; t += 0.25) EXPECT_FALSE(s.Update(room(0.001), t));
  bool settled = false;
  for (; t < stop + 4; t += 0.25) settled = s.Update(room(0.001), t);
  EXPECT_TRUE(settled);
  EXPECT_EQ(s.epoch(), 1u);
  // Jitter under 5 mm keeps it settled; an uncertain base unsettles it, the same room again keeps the epoch.
  b.translation().x() += 0.001;
  EXPECT_TRUE(s.Update(room(0.001), t += 0.25));
  EXPECT_FALSE(s.Update(room(0.02), t += 0.25));
  for (int i = 0; i < 16; ++i) settled = s.Update(room(0.001), t += 0.25);
  EXPECT_TRUE(settled);
  EXPECT_EQ(s.epoch(), 1u);
  // A base moved 5 cm: a new epoch once it is settled again.
  b.translation().z() += 0.05;
  EXPECT_FALSE(s.Update(room(0.001), t += 0.25));
  for (int i = 0; i < 16; ++i) settled = s.Update(room(0.001), t += 0.25);
  EXPECT_TRUE(settled);
  EXPECT_EQ(s.epoch(), 2u);
}

// A room that stopped moving isn't published as settled until its level has settled too (SteamVR's
// frame is levelled to it then): a tool aligning once it's settled never sees it tilt afterwards.
TEST(RoomPublisher, NotSettledUntilTheLevelIs) {
  lh::SessionSnapshot snapshot;
  snapshot.roomId = "room-test";
  lh::BaseStationState base;
  base.serial = "LHB-A101B835"; base.id = 0xA101B835; base.known = base.seen = base.origin = base.learned = true;
  base.worldFromBase.orientation = {1, 0, 0, 0};
  snapshot.bases.push_back(base);
  lh::openvr::RoomPublisher publisher;
  double t = 0;
  for (; t < 5; t += 0.25) publisher.Publish(snapshot, Eigen::Isometry3d::Identity(), t);
  EXPECT_FALSE(publisher.Settled()) << "still, but its level isn't settled";
  EXPECT_NE(publisher.TakeLog().find("waiting for its level"), std::string::npos);
  snapshot.levelSettled = true;
  publisher.Publish(snapshot, Eigen::Isometry3d::Identity(), t);
  EXPECT_TRUE(publisher.Settled());
  publisher.Close();
}

TEST(HostFrame, PinsTheOriginAcrossRelevelsAndSessions) {
  const std::string path = (std::filesystem::temp_directory_path() / "lh_hostframe_test.json").string();
  std::filesystem::remove(path);
  auto snapshot = [](double tiltDeg) {
    lh::SessionSnapshot s;
    s.roomId = "room-1";
    lh::BaseStationState o;
    o.serial = "LHB-00000001"; o.origin = o.known = o.seen = true;
    const Eigen::Quaterniond q(Eigen::AngleAxisd(tiltDeg * lh::kRadiansPerDegree, Eigen::Vector3d::UnitX()) *
                               Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitY()));
    o.worldFromBase.orientation = {q.w(), q.x(), q.y(), q.z()};
    o.worldFromBase.position = {0, 0, 0};
    s.bases.push_back(o);
    return s;
  };
  auto originInHost = [](const lh::SessionSnapshot& s, const Eigen::Isometry3d& rawFromWorld) {
    const auto& p = s.bases[0].worldFromBase;
    Eigen::Isometry3d w = Eigen::Isometry3d::Identity();
    w.linear() = Eigen::Quaterniond(p.orientation[0], p.orientation[1], p.orientation[2], p.orientation[3]).toRotationMatrix();
    return rawFromWorld * w;
  };
  Eigen::Isometry3d anchored;
  {
    lh::openvr::HostFrame h;
    h.Load(path);
    double t = 0;
    for (; t < 2.9; t += 0.25) { h.Update(snapshot(0), t); EXPECT_FALSE(h.Anchored()); }
    for (; t < 3.6; t += 0.25) h.Update(snapshot(0), t);
    ASSERT_TRUE(h.Anchored());
    anchored = originInHost(snapshot(0), h.Update(snapshot(0), t));
    // The room re-levels 2.5 deg inside: the host still sees the origin where it was,
    // heading the same way; and the host frame stays level (no tilt, only a turn about
    // the vertical): its tilt is the room's own, now the better level.
    const auto turned = snapshot(2.5);
    const Eigen::Isometry3d raw = h.Update(turned, t + 1);
    EXPECT_TRUE(originInHost(turned, raw).translation().isApprox(anchored.translation(), 1e-9));
    EXPECT_NEAR((raw.linear() * Eigen::Vector3d::UnitY()).y(), 1.0, 1e-12);
    const Eigen::Vector3d f0 = -anchored.linear().col(2), f1 = -originInHost(turned, raw).linear().col(2);
    EXPECT_NEAR(std::atan2(f0.x(), f0.z()), std::atan2(f1.x(), f1.z()), 1e-9);
    // However far off the anchor's tilt is (a remounted origin, re-levelled 51 deg),
    // the host frame stays level.
    const Eigen::Isometry3d tilted = h.Update(snapshot(51), t + 2);
    EXPECT_NEAR((tilted.linear() * Eigen::Vector3d::UnitY()).y(), 1.0, 1e-12);
  }
  // The next session: the room's level differs again; the origin is at once where it
  // was, heading the same way.
  lh::openvr::HostFrame again;
  again.Load(path);
  const auto other = snapshot(-1.7);
  EXPECT_TRUE(originInHost(other, again.Update(other, 0)).translation().isApprox(anchored.translation(), 1e-6));
  EXPECT_TRUE(again.Anchored());
  std::filesystem::remove(path);
}

// Without the controller (what Monado and xrizer show): a lifted thumb rises to the
// open hand's thumb instead of staying on the last button, and moving between buttons,
// with the moment of nothing touched in between, glides instead of snapping.
TEST(Skeleton, ThumbReleasesAndGlidesBetweenButtons) {
  const char* file = std::getenv("LH_HAND_POSES");
  if (!file) GTEST_SKIP() << "set LH_HAND_POSES to Valve's installed vr_glove_right_poses.glb";
  lh::openvr::HandSkeleton hand;
  std::string error;
  ASSERT_TRUE(hand.Load(file, false, &error)) << error;
  auto tip = [](const lh::openvr::HandSkeleton::Bones& b) { return Eigen::Vector3f(b[26].position.v); };
  const lh::ControllerInput none;
  lh::ControllerInput a, stick;
  a.aTouch = true;
  stick.thumbstickTouch = true; stick.thumbstickX = 1;
  const Eigen::Vector3f rest = tip(hand.Evaluate(none, false)), onA = tip(hand.Evaluate(a, false));
  ASSERT_GT((rest - onA).norm(), 0.01f);
  // Lifted, the thumb is the open hand's (raised), not the one lying on the controller.
  lh::ControllerInput pad;
  pad.trackpadTouch = true; pad.trackpadY = 1;  // stock: the pad's top is the thumb's resting pose
  EXPECT_GT((rest - tip(hand.Evaluate(pad, false))).norm(), 0.01f) << "lifted thumb doesn't rise";
  // On A, then lifted: raised within a second.
  for (int i = 0; i < 200; ++i) hand.Update(a, 0.005);
  EXPECT_LT((tip(hand.Current(false)) - onA).norm(), 1e-3f);
  for (int i = 0; i < 200; ++i) hand.Update(none, 0.005);
  EXPECT_LT((tip(hand.Current(false)) - rest).norm(), 2e-3f) << "the thumb stays on A after letting go";
  // A -> 30 ms of nothing -> the stick: no 5 ms step moves the tip by more than 1 cm.
  for (int i = 0; i < 200; ++i) hand.Update(a, 0.005);
  Eigen::Vector3f last = tip(hand.Current(false));
  float largest = 0;
  for (int i = 0; i < 200; ++i) {
    hand.Update(i < 6 ? none : stick, 0.005);
    const Eigen::Vector3f now = tip(hand.Current(false));
    largest = std::max(largest, (now - last).norm());
    last = now;
  }
  EXPECT_LT(largest, 0.01f) << "the thumb snapped";
  EXPECT_LT((last - tip(hand.Evaluate(stick, false))).norm(), 2e-3f) << "settles on the stick";
}

TEST(Telemetry, ServesHelloBacklogStateAndLogsOnLoopback) {
  lh::openvr::TelemetryServer server;
  const int port = 36840 + 100 + int(lh::platform::ProcessId() % 500);
  std::string error;
  ASSERT_TRUE(server.Start(port, "test-host", &error)) << error;
  server.Log(1.0, lh::LogLevel::Warn, "LHR-1", "before the client");
  lh::net::Socket s = lh::net::kInvalid;
  for (int i = 0; i < 50 && s == lh::net::kInvalid; ++i) {
    s = lh::net::ConnectLoopback(port);
    if (s == lh::net::kInvalid) std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_NE(s, lh::net::kInvalid);
  auto readLines = [&](int want) {
    std::vector<nlohmann::json> out;
    std::string buf;
    for (int i = 0; i < 200 && int(out.size()) < want; ++i) {
      char chunk[4096];
      const long n = lh::net::RecvSome(s, chunk, sizeof chunk);
      if (n > 0) buf.append(chunk, size_t(n));
      for (size_t nl; (nl = buf.find('\n')) != std::string::npos; buf.erase(0, nl + 1)) out.push_back(nlohmann::json::parse(buf.substr(0, nl)));
      if (int(out.size()) < want) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return out;
  };
  auto first = readLines(2);
  ASSERT_GE(first.size(), 2u);
  EXPECT_EQ(first[0]["type"], "hello");
  EXPECT_EQ(first[0]["host"], "test-host");
  EXPECT_EQ(first[1]["type"], "log");
  EXPECT_EQ(first[1]["level"], "WARN");
  EXPECT_EQ(first[1]["text"], "before the client");
  lh::SessionSnapshot snapshot;
  lh::BaseStationState base;
  base.serial = "LHB-D7B1AD76";
  base.seen = base.known = true;
  base.channel = "3";
  base.positionVariance = 0.017 * 0.017;
  base.sigma = 0.017;
  snapshot.bases.push_back(base);
  snapshot.roomId = "steamvr-1";
  // Doorman slots: a main with repeater 0 in use, and a repeater of it plugged in here too.
  std::vector<lh::Session::Receiver> receivers(2);
  receivers[0].serial = "OHDG-A/0"; receivers[0].slot = 0; receivers[0].lossPercent = 10;
  receivers[0].viaRepeaterPerSec = 40; receivers[0].viaRepeaterPercent = 4.4; receivers[0].lossAlonePercent = 15;
  receivers[1].serial = "OHDG-B/0"; receivers[1].slot = 0;
  std::vector<lh::DoormanRepeaterStatus> dongles(2);
  dongles[0].serial = "OHDG-A"; dongles[0].role = 0; dongles[0].mask = 1; dongles[0].netBase = 0x21436587;
  dongles[0].repeaters = {{0, true, 0.1, 60, 55}};
  dongles[1].serial = "OHDG-B"; dongles[1].role = 1; dongles[1].mainBase = 0x21436587; dongles[1].mainSerial = "OHDG-A";
  dongles[1].following = true; dongles[1].heardPerSec[2] = 100; dongles[1].heardRssi[2] = -62;
  server.PublishState(2.0, snapshot, {}, receivers, {false, 3, 0.005}, dongles);
  server.Log(2.1, lh::LogLevel::Debug, "", "[multi] chatter");
  auto next = readLines(2);
  ASSERT_GE(next.size(), 2u);
  EXPECT_EQ(next[0]["type"], "state");
  EXPECT_EQ(next[0]["room"]["epoch"], 3);
  EXPECT_FALSE(next[0]["room"]["settled"].get<bool>());
  EXPECT_NEAR(next[0]["bases"][0]["sigma"].get<double>(), 0.017, 1e-9);
  EXPECT_EQ(next[0]["bases"][0]["channel"], "3");
  const auto& rx = next[0]["receivers"];
  EXPECT_EQ(rx[0]["lossAlone"], 15);
  EXPECT_EQ(rx[0]["viaRepeater"], 40);
  EXPECT_FALSE(rx[1].contains("viaRepeater"));
  const auto& dj = next[0]["dongles"];
  ASSERT_EQ(dj.size(), 2u);
  EXPECT_EQ(dj[0]["serial"], "OHDG-A");
  EXPECT_EQ(dj[0]["role"], "main");
  EXPECT_EQ(dj[0]["netBase"], "21436587");
  EXPECT_EQ(dj[0]["repeaters"][0]["answersPerSec"], 55);
  EXPECT_EQ(dj[1]["role"], "repeater");
  EXPECT_EQ(dj[1]["main"], "OHDG-A");
  EXPECT_EQ(dj[1]["heard"], nlohmann::json::parse(R"([{"slot":2,"perSec":100.0,"rssi":-62}])"));
  EXPECT_EQ(next[1]["level"], "DEBUG");
  lh::net::Close(s);
  server.Stop();
}

TEST(LogLevels, ClassifiesAndParses) {
  EXPECT_EQ(lh::ClassifyLog("LHR-1: [multi] multi: base X at relative slot 3"), lh::LogLevel::Debug);
  EXPECT_EQ(lh::ClassifyLog("LHR-1: Resetting tracking: no optical samples for 2000ms"), lh::LogLevel::Warn);
  EXPECT_EQ(lh::ClassifyLog("cannot open capture /x"), lh::LogLevel::Error);
  EXPECT_EQ(lh::ClassifyLog("LHR-1 activated as tracker"), lh::LogLevel::Info);
  lh::LogLevel l = lh::LogLevel::Info;
  EXPECT_TRUE(lh::ParseLogLevel("DEBUG", &l));
  EXPECT_EQ(l, lh::LogLevel::Debug);
  EXPECT_TRUE(lh::ParseLogLevel("warning", &l));
  EXPECT_EQ(l, lh::LogLevel::Warn);
  EXPECT_FALSE(lh::ParseLogLevel("loud", &l));
  EXPECT_STREQ(lh::LogLevelName(lh::LogLevel::Error), "ERR");
}

// SteamVR's rooms: our room written into lighthousedb.json as a universe of its own,
// beside SteamVR's (kept as they were), placed where the host frame has its bases; never
// taken back as one of SteamVR's (import or alignment).
TEST(SteamRooms, WritesOurUniverseAndLeavesSteamVRsAlone) {
  const auto dir = std::filesystem::temp_directory_path() / ("lh-test-steamrooms-" + std::to_string(lh::platform::ProcessId()));
  std::filesystem::create_directories(dir);
  const std::string path = (dir / "lighthousedb.json").string();
  const std::string steamUniverse = R"({"id": "77", "tilt": {"pitch": 0.0, "roll": 0.0},
             "base_stations": [{"base_serial_number": 1,
               "target_pose": {"pose": [0, 0, 0, 1, 0, 0, 0], "target_serial_number": 0, "variance": 0}}]})";
  {
    std::ofstream f(path);
    f << R"({"revision": 4, "known_objects": [], "known_universes": [)" << steamUniverse << R"(],
           "base_stations": [{"config": {"serialNumber": 2, "baseCalibration": [0,0,0,0,0,0,0,0,0,0,0,0,0,0]},
             "dynamic_states": [{"dynamic_state": {"reset_count": 1}}]}]})";
  }
  lh::openvr::UniverseBase base;
  base.serial = 2;
  base.rawFromBase = Eigen::Translation3d(1, 2, 3) * Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitY());
  base.variance = 1e-6;
  std::string error;
  ASSERT_TRUE(lh::openvr::WriteUniverse(path, "1794426234", {base}, &error)) << error;
  base.rawFromBase = Eigen::Translation3d(1, 2, 4) * Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitY());
  ASSERT_TRUE(lh::openvr::WriteUniverse(path, "1794426234", {base}, &error)) << error;  // rewritten, not added
  EXPECT_FALSE(lh::openvr::WriteUniverse(path, "77", {base}, &error)) << "SteamVR's own universe is never rewritten";
  EXPECT_TRUE(std::filesystem::exists(path + ".openhouse-backup"));

  std::ifstream in(path);
  const auto j = nlohmann::json::parse(in);
  in.close();  // Windows can't remove an open file
  ASSERT_EQ(j.at("known_universes").size(), 2u);
  EXPECT_EQ(j.at("known_universes")[0], nlohmann::json::parse(steamUniverse));
  EXPECT_EQ(j.at("revision"), 6);
  // Read back the way the stock driver's format is read: the base where we had it.
  lh::runtime::RoomMap all;
  nlohmann::json ours = j;
  ours["known_universes"][1].erase("openhouse");
  ASSERT_TRUE(all.ImportSteamDatabase(ours.dump(), &error)) << error;
  lh::BaseConfig config; config.valid = true; config.serial = 2; config.cal.assign(14, 0.0);
  all.OnBaseSeen(config, {});
  ASSERT_NE(all.Base(2), nullptr);
  EXPECT_TRUE(all.Base(2)->worldFromBase.isApprox(base.rawFromBase, 1e-9));
  // Ours is neither imported nor aligned to.
  lh::runtime::RoomMap imported;
  std::ostringstream text; text << std::ifstream(path).rdbuf();
  ASSERT_TRUE(imported.ImportSteamDatabase(text.str(), &error)) << error;
  imported.OnBaseSeen(config, {});
  EXPECT_EQ(imported.Base(2), nullptr);
  const auto foreign = nlohmann::json::parse(lh::openvr::ForeignUniverses(text.str(), {"77", "1794426234"}));
  ASSERT_EQ(foreign.at("known_universes").size(), 1u);
  EXPECT_EQ(foreign.at("known_universes")[0].at("id"), "77");
  EXPECT_TRUE(nlohmann::json::parse(lh::openvr::ForeignUniverses(text.str(), {})).at("known_universes").empty());
  std::filesystem::remove_all(dir);
}

TEST(SteamRooms, ReadsChaperoneUniverses) {
  const auto path = (std::filesystem::temp_directory_path() / ("lh-test-vrchap-" + std::to_string(lh::platform::ProcessId()) + ".vrchap")).string();
  { std::ofstream f(path); f << R"({"universes": [{"universeID": "1770781428"}, {"universeID": 42}], "version": 5})"; }
  EXPECT_EQ(lh::openvr::ChaperoneUniverses(path), (std::set<std::string>{"1770781428", "42"}));
  std::filesystem::remove(path);
  EXPECT_TRUE(lh::openvr::ChaperoneUniverses(path).empty());
}

// A tracker or controller on a charging cable shows up on USB while off, so plugging it in doesn't
// start SteamVR; a headset (the Bigscreen Beyond is the same 28de:2300 as a Vive tracker) or a device SteamVR
// has no config for does. Configs as SteamVR caches them (config/lighthouse/<serial>/config.json).
TEST(Watchdog, APluggedInTrackerOrControllerIsCharging) {
  using lh::openvr::WiredPlugInWakes;
  EXPECT_FALSE(WiredPlugInWakes(R"({"device_class": "generic_tracker", "model_number": "VIVE Tracker 3.0 MV"})"));
  EXPECT_FALSE(WiredPlugInWakes(R"({"device_class": "controller", "model_number": "Knuckles Left"})"));
  EXPECT_TRUE(WiredPlugInWakes(R"({"manufacturer": "Bigscreen", "model_number": "Beyond", "device_class": "hmd"})"));
  EXPECT_TRUE(WiredPlugInWakes(""));                         // never seen by SteamVR
  EXPECT_TRUE(WiredPlugInWakes("{not json"));                // unreadable
  EXPECT_TRUE(WiredPlugInWakes(R"({"model_number": "x"})"));  // no class
  EXPECT_TRUE(WiredPlugInWakes(R"({"device_class": 3})"));
}

// SteamVR's pairing menu, as its page (pairing.js) talks to the "lighthouse_pairing" mailbox.
#undef SendMessage  // <windows.h> renames it (IVRMailbox was declared without it)
namespace {
struct FakeMailbox : lh::openvr::IVRMailbox {
  std::deque<std::string> inbox;
  std::vector<nlohmann::json> sent;
  int RegisterMailbox(const char*, uint64_t* handle, char* address, uint32_t size) override {
    *handle = 1;
    std::snprintf(address, size, "lighthouse_pairing/1");
    return 0;
  }
  int UndoRegisterMailbox(uint64_t) override { return 0; }
  int SendMessage(uint64_t, const char*, const char* message) override {
    sent.push_back(nlohmann::json::parse(message));
    return 0;
  }
  int ReadMessage(uint64_t, char* buffer, uint32_t size, uint32_t* needed) override {
    *needed = 0;
    if (inbox.empty()) return 1;
    *needed = uint32_t(inbox.front().size() + 1);
    if (*needed > size) return 1;
    std::memcpy(buffer, inbox.front().c_str(), *needed);
    inbox.pop_front();
    return 0;
  }
  std::vector<std::string> Results() const {
    std::vector<std::string> results;
    for (const auto& m : sent)
      if (m.value("type", "") == "pairing_result") results.push_back(m.value("result", ""));
    return results;
  }
};

struct FakeContext : vr::IVRDriverContext {
  lh::openvr::IVRMailbox* mailbox;
  explicit FakeContext(lh::openvr::IVRMailbox* m) : mailbox(m) {}
  void* GetGenericInterface(const char* version, vr::EVRInitError* error) override {
    if (error) *error = vr::VRInitError_None;
    return std::strcmp(version, lh::openvr::kMailboxVersion) == 0 ? mailbox : nullptr;
  }
  vr::DriverHandle_t GetDriverHandle() override { return 0; }
};

// Only the receivers and their pairing mode.
struct PairingSession : lh::Session {
  std::vector<Receiver> receivers;
  std::vector<std::pair<std::string, double>> pairing;  // SetPairing calls
  bool Start(std::string*) override { return true; }
  void Stop() override {}
  bool Running() const override { return true; }
  bool Finished() const override { return false; }
  lh::SessionSnapshot Snapshot() const override { return {}; }
  std::vector<lh::DeviceUpdate> Updates() const override { return {}; }
  double HostNow() const override { return 0; }
  std::vector<lh::SessionEvent> PollEvents() override { return {}; }
  void SetDeviceEnabled(const std::string&, bool) override {}
  void SetDeviceImuDisabled(const std::string&, bool) override {}
  void SetOutputTuning(double, double, bool) override {}
  void SetMixedLight(const lh::MixedLightOptions&) override {}
  std::vector<Receiver> Receivers() const override { return receivers; }
  bool SetReceiverName(const std::string&, const std::string&) override { return false; }
  bool SetPairing(const std::string& receiver, double seconds) override {
    pairing.emplace_back(receiver, seconds);
    return true;
  }
  bool HasBluetoothRadio() const override { return false; }
  bool SetBluetoothRadio(bool) override { return false; }
  std::optional<bool> BluetoothRadioOn() override { return std::nullopt; }
  bool SetCapture(const std::string&) override { return false; }
  bool Haptic(const std::string&, double, double, double) override { return false; }
  bool PowerOff(const std::string&) override { return false; }
  void ResetRoom() override {}
  bool ResetRoomInUse() override { return false; }
  uint64_t RoomResets() const override { return 0; }
  bool SaveRoom(std::string*) override { return true; }
};

std::string StartPairing(const std::string& receiver, double seconds) {
  return nlohmann::json{{"type", "start_pairing"}, {"returnAddress", "pairing_ui/page"}, {"serial", receiver},
                        {"timeoutSeconds", seconds}}
      .dump();
}
}  // namespace

// The page sends start_pairing again every 5 s while it waits. That keeps the pairing going,
// as in stock: the receiver is re-armed and nothing is answered. "canceled" would show the page
// a paired device (it takes it like "success"), and the restart then timed out.
TEST(PairingMailbox, SteamVRsKeepAliveKeepsThePairingGoing) {
  FakeMailbox mailbox;
  FakeContext context(&mailbox);
  PairingSession session;
  session.receivers = {{"DA9B68FD61", ""}};
  lh::openvr::PairingMailbox pairing;
  ASSERT_TRUE(pairing.Open(&context, nullptr));

  mailbox.inbox.push_back(StartPairing("DA9B68FD61", 10));
  pairing.Poll(session, "");
  mailbox.inbox.push_back(StartPairing("DA9B68FD61", 10));
  pairing.Poll(session, "");
  ASSERT_EQ(session.pairing.size(), 2u);  // re-armed
  EXPECT_EQ(session.pairing[1], std::make_pair(std::string("DA9B68FD61"), 10.0));
  EXPECT_TRUE(mailbox.Results().empty());

  session.receivers = {{"DA9B68FD61", "LHR-12CB1821"}};
  pairing.Poll(session, "");
  ASSERT_EQ(mailbox.Results(), std::vector<std::string>{"success"});
  EXPECT_EQ(mailbox.sent.back().value("connectedSerial", ""), "LHR-12CB1821");
}

// Each keep-alive moves the deadline; without one the pairing times out.
TEST(PairingMailbox, AKeepAliveMovesTheDeadline) {
  FakeMailbox mailbox;
  FakeContext context(&mailbox);
  PairingSession session;
  session.receivers = {{"DA9B68FD61", ""}};
  lh::openvr::PairingMailbox pairing;
  ASSERT_TRUE(pairing.Open(&context, nullptr));

  mailbox.inbox.push_back(StartPairing("DA9B68FD61", 0.05));
  mailbox.inbox.push_back(StartPairing("DA9B68FD61", 600));
  pairing.Poll(session, "");
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pairing.Poll(session, "");
  EXPECT_TRUE(mailbox.Results().empty());

  mailbox.inbox.push_back(nlohmann::json{{"type", "stop_pairing"}, {"returnAddress", "pairing_ui/page"},
                                         {"serial", "DA9B68FD61"}}.dump());
  pairing.Poll(session, "");
  EXPECT_EQ(session.pairing.back(), std::make_pair(std::string("DA9B68FD61"), 0.0));
  EXPECT_EQ(mailbox.Results(), std::vector<std::string>{"canceled"});

  mailbox.inbox.push_back(StartPairing("DA9B68FD61", 0.05));
  pairing.Poll(session, "");
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pairing.Poll(session, "");
  EXPECT_EQ(mailbox.Results(), (std::vector<std::string>{"canceled", "timeout"}));
}

// A keep-alive doesn't restart the pairing: a device that replaced the one on the receiver
// when the pairing started is still taken as paired.
TEST(PairingMailbox, AKeepAliveKeepsWhatWasOnTheReceiver) {
  FakeMailbox mailbox;
  FakeContext context(&mailbox);
  PairingSession session;
  session.receivers = {{"DA9B68FD61", "LHR-529CFBB5"}};
  lh::openvr::PairingMailbox pairing;
  ASSERT_TRUE(pairing.Open(&context, nullptr));

  mailbox.inbox.push_back(StartPairing("DA9B68FD61", 10));
  pairing.Poll(session, "");
  EXPECT_TRUE(mailbox.Results().empty());

  session.receivers = {{"DA9B68FD61", "LHR-12CB1821"}};
  mailbox.inbox.push_back(StartPairing("DA9B68FD61", 10));
  pairing.Poll(session, "");
  ASSERT_EQ(mailbox.Results(), std::vector<std::string>{"success"});
  EXPECT_EQ(mailbox.sent.back().value("connectedSerial", ""), "LHR-12CB1821");
}

namespace {
// One of our devices, with a pose to recognize.
struct PoseDevice : vr::ITrackedDeviceServerDriver {
  vr::DriverPose_t pose{};
  vr::EVRInitError Activate(uint32_t) override { return vr::VRInitError_None; }
  void Deactivate() override {}
  void EnterStandby() override {}
  void* GetComponent(const char*) override { return nullptr; }
  void DebugRequest(const char*, char* response, uint32_t size) override {
    if (size) response[0] = 0;
  }
  vr::DriverPose_t GetPose() override { return pose; }
};

// A pointer as another binary hands it over: the optimizer may not lean on what it was cast from
// (calling through a reinterpret_cast to an unrelated class is only well-defined across binaries).
template <class T>
T* Opaque(T* p) {
#if defined(__GNUC__)
  asm volatile("" : "+r"(p));
#endif
  return p;
}

// A device as MSVC builds it: slot 5 (GetPose) takes `this` first and the result pointer second.
struct MsvcBuiltDevice {
  void** vtable;
  vr::DriverPose_t pose;
};
vr::DriverPose_t* MsvcBuiltGetPose(MsvcBuiltDevice* self, vr::DriverPose_t* out) {
  *out = self->pose;
  return out;
}
}  // namespace

// Other drivers, built with MSVC, call GetPose on our devices: Bigscreen's eye tracking driver does
// on the headset, and a MinGW build's GetPose took its result buffer for the device and crashed
// vrserver. What the host is given must take the result pointer after `this`, as MSVC passes it.
TEST(DeviceAbi, GetPoseInTheHostsOrder) {
  PoseDevice device;
  device.pose.vecPosition[0] = 1.5;
  device.pose.poseIsValid = true;
  lh::openvr::DeviceForHost forHost(&device);
  vr::ITrackedDeviceServerDriver* host = Opaque(forHost.Host());
  if constexpr (lh::openvr::kMsvcGetPoseOrder) {
    // What MSVC code does for host->GetPose(): slot 5, `this` first, the result pointer second.
    using MsvcGetPose = vr::DriverPose_t* (*)(void* self, vr::DriverPose_t* out);
    void** vtable = *reinterpret_cast<void***>(host);
    vr::DriverPose_t out;
    std::memset(&out, 0xcc, sizeof out);  // an MSVC debug build's uninitialized stack
    vr::DriverPose_t* returned = reinterpret_cast<MsvcGetPose>(vtable[5])(host, &out);
    EXPECT_EQ(returned, &out);
    EXPECT_EQ(out.vecPosition[0], 1.5);
    EXPECT_TRUE(out.poseIsValid);
    // The other slots still reach the device.
    EXPECT_EQ(host->Activate(3), vr::VRInitError_None);
  } else {
    EXPECT_EQ(host, &device);  // same compiler as the host: the device itself
  }
}

// The stock headset we wrap is the stock driver's, built with MSVC: we call its GetPose its way.
TEST(DeviceAbi, GetPoseOfAnotherDriversDevice) {
  if constexpr (!lh::openvr::kMsvcGetPoseOrder) GTEST_SKIP() << "built with the host's compiler";
  void* vtable[6] = {nullptr, nullptr, nullptr, nullptr, nullptr, reinterpret_cast<void*>(&MsvcBuiltGetPose)};
  MsvcBuiltDevice device{vtable, {}};
  device.pose.vecPosition[2] = -0.25;
  device.pose.result = vr::TrackingResult_Running_OK;
  const vr::DriverPose_t pose = lh::openvr::GetPoseFromOtherDriver(
      Opaque(reinterpret_cast<vr::ITrackedDeviceServerDriver*>(&device)));
  EXPECT_EQ(pose.vecPosition[2], -0.25);
  EXPECT_EQ(pose.result, vr::TrackingResult_Running_OK);
}

// The headset's GetPose returns the pose our driver published for it once there is one (other
// drivers ask: Bigscreen's eye tracking; the stock driver's own is a placeholder), and never one
// from before an activation or after a deactivation.
TEST(PublishedPose, OnlyWhileActiveAndOnlyOncePublished) {
  lh::openvr::PublishedPose published;
  vr::DriverPose_t pose{};
  pose.qRotation = pose.qWorldFromDriverRotation = pose.qDriverFromHeadRotation = {1, 0, 0, 0};
  pose.vecPosition[1] = 1.7;
  pose.poseIsValid = true;
  pose.deviceIsConnected = true;
  const auto stock = [] {  // the stock driver's placeholder
    vr::DriverPose_t p{};
    p.vecPosition[2] = -2;
    p.result = vr::TrackingResult_Calibrating_InProgress;
    return p;
  };
  // What GetPose returns: ours (true) or the stock driver's (false).
  const auto ours = [&] {
    const vr::DriverPose_t p = published.Get(stock);
    EXPECT_EQ(p.poseIsValid, p.vecPosition[1] == 1.7);
    return p.vecPosition[1] == 1.7;
  };

  published.Publish(pose);  // not activated yet
  EXPECT_FALSE(ours());
  published.SetActive(true);
  EXPECT_FALSE(ours());  // nothing published since: the stock driver's
  published.Publish(pose);
  EXPECT_TRUE(ours());

  published.SetActive(false);  // deactivated: that pose isn't the device's any more
  EXPECT_FALSE(ours());
  published.Publish(pose);  // one late publish from our thread
  EXPECT_FALSE(ours());

  published.SetActive(true);  // activated again: nothing until we publish
  EXPECT_FALSE(ours());
}

// What other drivers get from the headset's GetPose: the same head pose, with qRotation the head's
// rotation (Bigscreen's eye tracking driver reads only that) and no head offset left to apply.
TEST(PublishedPose, InHeadFrameKeepsTheHeadPose) {
  using Eigen::Quaterniond;
  using Eigen::Vector3d;
  vr::DriverPose_t p{};
  const Quaterniond imu = Quaterniond(0.4, -0.3, 0.8, 0.2).normalized();
  const Quaterniond imuFromHead = Quaterniond(0.0, 0.0, 0.995134, 0.09853).normalized();  // a Beyond's
  const Vector3d position(0.3, 1.6, -0.4), offset(0.01, 0.05, 0.08), spin(0.5, -2.0, 0.25);  // spin: IMU frame
  p.qRotation = {imu.w(), imu.x(), imu.y(), imu.z()};
  p.qDriverFromHeadRotation = {imuFromHead.w(), imuFromHead.x(), imuFromHead.y(), imuFromHead.z()};
  p.qWorldFromDriverRotation = {1, 0, 0, 0};
  for (int i = 0; i < 3; ++i) {
    p.vecPosition[i] = position[i];
    p.vecDriverFromHeadTranslation[i] = offset[i];
    p.vecAngularVelocity[i] = spin[i];
  }
  p.poseIsValid = true;
  p.result = vr::TrackingResult_Running_OK;

  const vr::DriverPose_t h = lh::openvr::InHeadFrame(p);
  const Quaterniond head(h.qRotation.w, h.qRotation.x, h.qRotation.y, h.qRotation.z);
  EXPECT_LT(head.angularDistance(imu * imuFromHead), 1e-9);
  EXPECT_EQ(h.qDriverFromHeadRotation.w, 1);
  EXPECT_EQ(h.qDriverFromHeadRotation.x, 0);
  const Vector3d headPosition = position + imu * offset;
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(h.vecPosition[i], headPosition[i], 1e-12);
    EXPECT_EQ(h.vecDriverFromHeadTranslation[i], 0);
  }
  // The same spin, seen from the head frame; the head's origin moves with it.
  const Vector3d headSpin = imuFromHead.conjugate() * spin;
  const Vector3d swing = (imu * spin).cross(imu * offset);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(h.vecAngularVelocity[i], headSpin[i], 1e-12);
    EXPECT_NEAR(h.vecVelocity[i], swing[i], 1e-12);
  }
  EXPECT_TRUE(h.poseIsValid);
  EXPECT_EQ(h.result, vr::TrackingResult_Running_OK);
  // A nod (about the head's +X) turns qRotation about the head's +X, not the IMU's.
  const Quaterniond nod(Eigen::AngleAxisd(0.3, Vector3d::UnitX()));
  vr::DriverPose_t q = p;
  const Quaterniond nodded = imu * imuFromHead * nod * imuFromHead.conjugate();
  q.qRotation = {nodded.w(), nodded.x(), nodded.y(), nodded.z()};
  const vr::DriverPose_t hn = lh::openvr::InHeadFrame(q);
  const Quaterniond turn = head.conjugate() * Quaterniond(hn.qRotation.w, hn.qRotation.x, hn.qRotation.y, hn.qRotation.z);
  EXPECT_LT(turn.angularDistance(nod), 1e-9);
}

// The headset's GetPose asks the stock driver only until ours publishes, and never after cleanup:
// the stock driver's device may be gone by then, while other drivers' threads still call it.
TEST(PublishedPose, NeverAsksTheStockDriverAfterClose) {
  lh::openvr::PublishedPose published;
  int stockCalls = 0;
  const auto stock = [&stockCalls] {
    ++stockCalls;
    vr::DriverPose_t p{};
    p.result = vr::TrackingResult_Calibrating_InProgress;  // the stock driver's placeholder
    return p;
  };
  EXPECT_EQ(published.Get(stock).result, vr::TrackingResult_Calibrating_InProgress);
  EXPECT_EQ(stockCalls, 1);

  vr::DriverPose_t pose{};
  pose.qRotation = pose.qWorldFromDriverRotation = pose.qDriverFromHeadRotation = {1, 0, 0, 0};
  pose.poseIsValid = pose.deviceIsConnected = true;
  pose.result = vr::TrackingResult_Running_OK;
  published.SetActive(true);
  published.Publish(pose);
  EXPECT_TRUE(published.Get(stock).poseIsValid);
  EXPECT_EQ(stockCalls, 1);

  published.Close();
  const vr::DriverPose_t closed = published.Get(stock);
  EXPECT_FALSE(closed.poseIsValid);
  EXPECT_FALSE(closed.deviceIsConnected);
  EXPECT_EQ(closed.qRotation.w, 1);
  published.SetActive(true);  // a late activation doesn't open it again
  published.Publish(pose);
  EXPECT_FALSE(published.Get(stock).poseIsValid);
  EXPECT_EQ(stockCalls, 1);
}

// Cleanup closes it before the stock provider's Cleanup; a GetPose already inside the stock driver
// finishes first.
TEST(PublishedPose, CloseWaitsForACallInTheStockDriver) {
  lh::openvr::PublishedPose published;
  std::atomic<bool> inside{false}, left{false};
  std::thread caller([&] {
    published.Get([&] {
      inside = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      left = true;
      return vr::DriverPose_t{};
    });
  });
  while (!inside) std::this_thread::yield();
  published.Close();
  EXPECT_TRUE(left);
  caller.join();
}

// The open hand without the controller settles by how the controller is held, as stock's does (its
// rest pose blends hand_right_poses frames 0, 8 and 9 by the hand's tilt): turned palm up and palm
// down, the open hand differs, and held one way it settles over a fraction of a second, not at once.
TEST(Skeleton, OpenHandRestsByHowTheControllerIsHeld) {
  const char* file = std::getenv("LH_HAND_POSES");
  if (!file) GTEST_SKIP() << "set LH_HAND_POSES to Valve's installed vr_glove_right_poses.glb";
  lh::openvr::HandSkeleton h;
  std::string error;
  ASSERT_TRUE(h.Load(file, false, &error)) << error;
  if (!error.empty()) GTEST_SKIP() << error;   // no shared hand animations: no rest poses
  const lh::ControllerInput open{};
  const auto settled = [&](const Eigen::Quaterniond& q) {
    h.SetOrientation({q.w(), q.x(), q.y(), q.z()});
    for (int i = 0; i < 100; ++i) h.Update(open, 0.02);
    return h.Current(false);
  };
  const auto spread = [](const lh::openvr::HandSkeleton::Bones& a, const lh::openvr::HandSkeleton::Bones& b) {
    double worst = 0;
    for (int i = 1; i < 26; ++i) {
      const Eigen::Quaterniond qa(a[i].orientation.w, a[i].orientation.x, a[i].orientation.y, a[i].orientation.z);
      const Eigen::Quaterniond qb(b[i].orientation.w, b[i].orientation.x, b[i].orientation.y, b[i].orientation.z);
      worst = std::max(worst, qa.angularDistance(qb));
    }
    return worst * lh::kDegreesPerRadian;
  };
  const auto level = settled(Eigen::Quaterniond::Identity());
  const auto up = settled(Eigen::Quaterniond(Eigen::AngleAxisd(std::numbers::pi / 2, Eigen::Vector3d::UnitX())));
  const auto rolled = settled(Eigen::Quaterniond(Eigen::AngleAxisd(std::numbers::pi / 2, Eigen::Vector3d::UnitZ())));
  EXPECT_GT(spread(level, up), 2.0);
  EXPECT_GT(spread(level, rolled), 2.0);
  // One step after turning: still close to where it was (a spring, not a jump).
  h.SetOrientation({1, 0, 0, 0});
  h.Update(open, 0.011);
  EXPECT_LT(spread(h.Current(false), rolled), spread(level, rolled) * 0.7);
  for (const auto& b : rolled)
    for (float v : {b.orientation.w, b.orientation.x, b.orientation.y, b.orientation.z}) EXPECT_TRUE(std::isfinite(v));
}

// Stick drift holds the thumb on the stick only without a deadzone (the stock logic): past
// one, an untouched stick has to move further than it, radially.
TEST(HandSkeletonTest, ThumbOnStickHonoursDeadzone) {
  using H = lh::openvr::HandSkeleton;
  lh::ControllerInput in;
  EXPECT_FALSE(H::ThumbOnStick(in, 0));
  EXPECT_FALSE(H::ThumbOnStick(in, 0.2f));
  in.thumbstickX = 0.01;  // drift
  EXPECT_TRUE(H::ThumbOnStick(in, 0));
  EXPECT_FALSE(H::ThumbOnStick(in, 0.2f));
  in.thumbstickX = 0.15; in.thumbstickY = 0.15;  // 0.21 radially, each axis under 0.2
  EXPECT_TRUE(H::ThumbOnStick(in, 0.2f));
  EXPECT_FALSE(H::ThumbOnStick(in, 0.25f));
  in.thumbstickX = in.thumbstickY = 0;
  in.thumbstickTouch = true;  // the touch sensor always counts
  EXPECT_TRUE(H::ThumbOnStick(in, 0.5f));
  in.thumbstickTouch = false; in.thumbstickClick = true;
  EXPECT_TRUE(H::ThumbOnStick(in, 0.5f));
}

// The skeleton never runs without a deadzone: none set (or 0) still lifts a drifting thumb.
TEST(HandSkeletonTest, StickDeadzoneHasAMinimum) {
  lh::openvr::HandSkeleton hand;
  EXPECT_FLOAT_EQ(hand.StickDeadzone(), lh::openvr::HandSkeleton::kMinStickDeadzone);
  hand.SetStickDeadzone(0);
  EXPECT_FLOAT_EQ(hand.StickDeadzone(), lh::openvr::HandSkeleton::kMinStickDeadzone);
  hand.SetStickDeadzone(0.35f);
  EXPECT_FLOAT_EQ(hand.StickDeadzone(), 0.35f);
  hand.SetStickDeadzone(2);
  EXPECT_FLOAT_EQ(hand.StickDeadzone(), 0.95f);
}

// Pushed right, the thumb tip goes right (the hand's +x). It went left (reported live).
TEST(HandSkeletonTest, StickRightMovesThumbRight) {
  const char* file = std::getenv("LH_HAND_POSES");
  if (!file) GTEST_SKIP() << "set LH_HAND_POSES to Valve's installed vr_glove_right_poses.glb";
  lh::openvr::HandSkeleton hand;
  std::string error;
  ASSERT_TRUE(hand.Load(file, false, &error)) << error;
  auto tipX = [&](float x, bool controller) {
    lh::ControllerInput in;
    in.thumbstickTouch = true; in.thumbstickX = x;
    return hand.Evaluate(in, controller)[26].position.v[0];
  };
  for (bool controller : {true, false})
    EXPECT_GT(tipX(1, controller) - tipX(-1, controller), 0.005f) << (controller ? "with" : "without") << " controller";
}

// The experimental hand: open neighbours fan apart (the index one way, the pinky the other), a fist
// doesn't, a pointing index stays beside its curled neighbour; the stock hand doesn't splay at all.
TEST(HandSkeletonTest, ExperimentalFingersSplay) {
  const char* file = std::getenv("LH_HAND_POSES");
  if (!file) GTEST_SKIP() << "set LH_HAND_POSES to Valve's installed vr_glove_right_poses.glb";
  lh::openvr::HandSkeleton hand;
  std::string error;
  ASSERT_TRUE(hand.Load(file, false, &error)) << error;
  hand.SetExperimental(true);
  auto settle = [&](double i, double m, double r, double p) {
    lh::ControllerInput in;
    in.fingerIndex = i; in.fingerMiddle = m; in.fingerRing = r; in.fingerPinky = p;
    for (int k = 0; k < 400; ++k) hand.Update(in, 0.011);
  };
  settle(0, 0, 0, 0);
  EXPECT_LT(hand.Splay(0), -0.05f);
  EXPECT_GT(hand.Splay(3), 0.1f);
  settle(1, 1, 1, 1);
  for (int f = 0; f < 4; ++f) EXPECT_NEAR(hand.Splay(f), 0, 0.01) << f;
  settle(0, 1, 1, 1);
  EXPECT_GT(hand.Splay(0), -0.03f);  // pointing: straight
  // every bone stays a unit rotation, with and without the controller
  for (bool controller : {true, false})
    for (const auto& b : hand.Current(controller)) {
      const auto& q = b.orientation;
      EXPECT_NEAR(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z, 1, 1e-3);
    }
}

// settings.json "lostGraceMs": a lost controller or tracker stays valid on SteamVR that long (a wand
// that reacquires in 46 ms no longer blinks out), then is hidden; with 0 (the default) at once.
// Elsewhere, with "hideLostDevices" off, and the headset, it is always held.
TEST(LostHold, SteamVrHidesOnlyAfterTheGrace) {
  using lh::openvr::LostPoseValid;
  EXPECT_FALSE(LostPoseValid(false, true, 0.0, 0.0));  // off
  EXPECT_TRUE(LostPoseValid(false, true, 0.0, 0.15));
  EXPECT_TRUE(LostPoseValid(false, true, 0.1, 0.15));
  EXPECT_FALSE(LostPoseValid(false, true, 0.15, 0.15));
  EXPECT_TRUE(LostPoseValid(true, true, 5.0, 0.0));   // the headset
  EXPECT_TRUE(LostPoseValid(false, false, 5.0, 0.0));  // Monado, WiVRn, or hideLostDevices off
}

// Wired headsets are found from what the system knows of the USB devices, not by asking them.
TEST(StockHmd, FindsTheHeadsetAmongUsbDevices) {
  using lh::openvr::HeadsetIn;
  using Presence = lh::openvr::StockHmd::Presence;
  const auto device = [](uint16_t pid, const wchar_t* serial, const wchar_t* product) {
    lh::usb::HidEntry e;
    e.vid = 0x28de;
    e.pid = pid;
    e.serial = serial;
    e.product = product;
    return e;
  };
  std::string which;
  std::vector<std::string> maybe;
  EXPECT_EQ(HeadsetIn({}, &which, &maybe), Presence::No);
  // Dongles and a controller on a cable: no headset, nothing to ask.
  std::vector<lh::usb::HidEntry> devices = {device(0x2101, L"D0NGLE0001", L"Watchman Dongle"), device(0x2102, L"D0NGLE0002-1YX", L"Valve VR Radio"),
                                            device(0x2300, L"LHR-00000001", L"Valve Index Controller")};
  EXPECT_EQ(HeadsetIn(devices, &which, &maybe), Presence::No);
  EXPECT_TRUE(which.empty());
  EXPECT_TRUE(maybe.empty());
  // A Beyond calls itself a Tundra Tracker: its config tells. Listed once, however many interfaces it has.
  devices.push_back(device(0x2300, L"LHR-00000002", L"Tundra Tracker"));
  devices.push_back(device(0x2300, L"LHR-00000002", L"Tundra Tracker"));
  EXPECT_EQ(HeadsetIn(devices, &which, &maybe), Presence::Maybe);
  EXPECT_EQ(which, "28de:2300 Tundra Tracker");
  EXPECT_EQ(maybe, std::vector<std::string>{"LHR-00000002"});
  // No name or serial known: still a maybe, with nothing to look up.
  maybe.clear();
  EXPECT_EQ(HeadsetIn({device(0x2300, L"", L"")}, nullptr, &maybe), Presence::Maybe);
  EXPECT_TRUE(maybe.empty());
  devices.push_back(device(0x2000, L"LHR-00000003", L"Index HMD"));
  EXPECT_EQ(HeadsetIn(devices, &which, &maybe), Presence::Yes);
  EXPECT_EQ(which, "28de:2000 Index HMD");
  EXPECT_EQ(maybe, std::vector<std::string>{"LHR-00000002"});
  EXPECT_EQ(HeadsetIn(devices, nullptr, nullptr), Presence::Yes);
}

// VRChat's IK debug log, as it writes it: the moment the pose is confirmed, the slots, the real height.
TEST(VrchatCalibration, ReadsTheLog) {
  using namespace lh::openvr;
  VrchatCalibration c;
  EXPECT_FALSE(ParseVrchatLine("2026.12.18 19:03:11 Debug      -  [Behaviour] OnPlayerJoined", c));
  EXPECT_TRUE(ParseVrchatLine("2026.12.18 19:03:11 Debug      -  [VRCTrackingManager] [IK Debug Log] Calibrating trackers...", c));
  EXPECT_TRUE(c.calibrating);
  EXPECT_TRUE(ParseVrchatLine("2026.12.18 19:03:11 Debug      -  [VRCTrackingSteam] [IK Debug Log] [Steam] Avatar calibration for tracker: "
                              "LHR-1D16CE29 as 13 (primary)", c));
  EXPECT_TRUE(ParseVrchatLine("2026.12.18 19:03:11 Debug      -  [VRCTrackingSteam] [IK Debug Log] [Steam] Avatar calibration for tracker: "
                              "LHR-1417B19F as 11 (primary)", c));
  EXPECT_EQ(c.slots.at("LHR-1D16CE29"), 13);
  EXPECT_EQ(VrchatSlotRole(13), lh::BodyRole::Waist);
  EXPECT_EQ(VrchatSlotRole(11), lh::BodyRole::LeftFoot);
  EXPECT_EQ(VrchatSlotRole(12), lh::BodyRole::RightFoot);
  EXPECT_FALSE(VrchatSlotRole(20));
  EXPECT_TRUE(ParseVrchatLine("2026.12.18 19:03:11 Debug      -  [VRCTrackingManager] [IK Debug Log] Changed player height... "
                              "tracking scale:0.7169475 eye height:1.645867", c));
  EXPECT_NEAR(c.eyeHeight, 1.645867, 1e-6);
}

// The watcher: an old log is read from its end; a calibration's slots come out once they stop.
TEST(VrchatCalibration, FollowsTheNewestLog) {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / "lh_vrchat_log_test";
  fs::remove_all(dir);
  fs::create_directories(dir);
#ifdef _WIN32
  _putenv_s("USERPROFILE", (dir / "home").string().c_str());
  const fs::path logs = dir / "home" / "AppData" / "LocalLow" / "VRChat" / "VRChat";
#else
  setenv("HOME", (dir / "home").c_str(), 1);
  const fs::path logs = dir / "home" / ".local/share/Steam/steamapps/compatdata/438100/pfx/drive_c/users/steamuser/AppData/LocalLow/VRChat/VRChat";
#endif
  fs::create_directories(logs);
  {
    std::ofstream old(logs / "output_log_2026-12-18_18-54-07.txt");
    old << "x [IK Debug Log] Changed player height... tracking scale:1 eye height:1.70\n";
    old << "x [IK Debug Log] Calibrating trackers...\n";  // an old one: not this session's
  }
  lh::openvr::VrchatLogWatcher w;
  auto e = w.Poll(0);
  EXPECT_TRUE(w.Found());
  EXPECT_FALSE(e.calibrating);
  EXPECT_NEAR(e.eyeHeight, 1.70, 1e-9);
  {
    std::ofstream more(logs / "output_log_2026-12-18_18-54-07.txt", std::ios::app);
    more << "x [IK Debug Log] Calibrating trackers...\n";
    more << "x [IK Debug Log] [Steam] Avatar calibration for tracker: LHR-0AC3E7C8 as 12 (primary)\n";
  }
  e = w.Poll(1);
  EXPECT_TRUE(e.calibrating);
  EXPECT_FALSE(e.confirmed);
  EXPECT_TRUE(e.slots.empty());
  {
    // confirmed: the parts again, then tracking restored
    std::ofstream more(logs / "output_log_2026-12-18_18-54-07.txt", std::ios::app);
    more << "x [IK Debug Log] [Steam] Avatar calibration for tracker: LHR-0AC3E7C8 as 11 (primary)\n";
    more << "x [IK Debug Log] Restore tracking...\n";
  }
  e = w.Poll(2);
  EXPECT_TRUE(e.confirmed);
  EXPECT_EQ(e.slots.at("LHR-0AC3E7C8"), 11);
  fs::remove_all(dir);
}

#include <filesystem>
#include "common/i18n.hpp"
#include "common/ui_language.hpp"
#include "ui.hpp"
#include "driver_check.hpp"

#include "openvr_runtime.hpp"

#include <imgui.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <set>

#include "common/nordic_dfu.hpp"
#include "common/standing_height.hpp"
#include "common/tracker_names.hpp"
#include "common/ui_fonts.hpp"
#include "common/ui_scale.hpp"
#include "common/ui_theme.hpp"
#include "lh/bug_report.hpp"
#include "lh/version.hpp"
#include "platform/platform.hpp"

namespace openhouse::overlay {
namespace {
using json = nlohmann::json;
using viewer::Base;
using viewer::Device;
using viewer::Dongle;
using viewer::State;
using viewer::Receiver;

// Windows and Linux share the host monotonic clock with the live driver.
double HostClockSeconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The pixel font at 2x (default), 3x (titles) and 4x (big numbers): sharp only at whole multiples.

const ImVec4 kGood{0.36f, 0.80f, 0.45f, 1}, kWarn{1.00f, 0.78f, 0.30f, 1}, kBad{1.00f, 0.42f, 0.40f, 1},
    kInfo{0.45f, 0.70f, 1.00f, 1}, kOff{0.55f, 0.58f, 0.62f, 1}, kAccent{1.00f, 0.86f, 0.55f, 1};

std::filesystem::path SettingsPath() { return lh::platform::FsPath(lh::platform::ConfigDirectory()) / "overlay.json"; }

bool SelectableDeviceLabel(const char* label, bool selected, ImGuiSelectableFlags flags, ImVec2 size = {}) {
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  if (size.y == 0) size.y = ImGui::GetTextLineHeight();
  const ImVec2 end(pos.x + ImGui::GetContentRegionAvail().x, pos.y + size.y);
  const bool clicked = ImGui::Selectable("##device", selected, flags, size);
  if (ImGui::IsItemVisible()) {
    auto* draw = ImGui::GetWindowDrawList();
    draw->PushClipRect(pos, end, true);
    draw->AddText(pos, ImGui::GetColorU32(ImGuiCol_Text), label);
    draw->PopClipRect();
  }
  return clicked;
}

std::string Short(const std::string& serial) {
  const auto dash = serial.find('-');
  return dash == std::string::npos ? serial : serial.substr(dash + 1);
}

std::string DeviceName(const Device& d) {
  if (!d.name.empty()) return d.name;
  if (d.hand == "left_hand") return d.role == "controller" ? TR("Controller (left)") : TR("Tracker (left)");
  if (d.hand == "right_hand") return d.role == "controller" ? TR("Controller (right)") : TR("Tracker (right)");
  return d.role == "hmd" ? TR("Headset") : d.role == "controller" ? TR("Controller") : TR("Tracker");
}

std::string BaseName(const State& s, const std::string& serial) {
  for (const auto& b : s.bases)
    if (b.serial == serial && !b.channel.empty()) return lh::i18n::Fmt(TR("Channel %s (%s)"), b.channel.c_str(), Short(serial).c_str());
  return Short(serial);
}

// 1.0 stations have letter channels (b, c, A) or none; 2.0 ones numbers.
bool IsLh2(const Base& b) { return b.lh2; }

ImVec4 DeviceColor(const Device& d) {
  if (!d.connected || !d.enabled) return kOff;
  if (d.state == "tracking") return kGood;
  if (d.state == "coasting" || d.state == "acquiring") return kWarn;
  return kBad;
}

std::string DeviceStateText(const Device& d) {
  if (!d.connected) return TR("Off");
  if (!d.enabled) return TR("Disabled");
  if (d.holdLeft > 0) return TR("Estimated (covered)");
  if (d.state == "tracking") return TR("Tracking");
  if (d.state == "coasting") return TR("Coasting");
  if (d.state == "lost") return TR("Lost");
  if (d.state == "acquiring") return TR("Acquiring");
  return TR("No light");
}

ImVec4 BaseColor(const Base& b) {
  if (!b.seen) return kOff;
  return b.origin || b.learned ? kGood : kWarn;
}

std::string BaseStatus(const Base& b, double settleSigma) {
  char text[256];
  if (!b.seen && !b.placed) return TR("Not seen");
  if (b.origin) return TR("Origin");
  if (b.locked) return TR("Locked");
  if (!b.placed) return TR("Not placed");
  if (b.learned) { std::snprintf(text, sizeof text, TR("Placed (%.1f mm)"), b.sigma * 1000); return text; }
  std::snprintf(text, sizeof text, TR("Learning (%.0f mm, needs %.0f)"), b.sigma * 1000, settleSigma * 1000);
  return text;
}

void Dot(const ImVec4& color, float radius = 5) {
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float h = ImGui::GetTextLineHeight();
  ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + radius, p.y + h / 2), radius, ImGui::ColorConvertFloat4ToU32(color));
  ImGui::Dummy(ImVec2(radius * 2 + 4, h));
  ImGui::SameLine();
}

// A labelled value row in a two-column table.
void Row(const char* label, const char* fmt, ...) IM_FMTARGS(2);
void Row(const char* label, const char* fmt, ...) {
  ImGui::TableNextRow();
  ImGui::TableNextColumn();
  ImGui::TextDisabled("%s", label);
  ImGui::TableNextColumn();
  va_list args;
  va_start(args, fmt);
  ImGui::TextV(fmt, args);
  va_end(args);
}

// A page's title: large, with its icon before it.
void Title(const char* text, lh::ui::Icon icon) {
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  const float s = ImGui::GetTextLineHeight();
  const ImVec2 p = ImGui::GetCursorScreenPos();
  lh::ui::DrawIcon(ImGui::GetWindowDrawList(), icon, ImVec2(p.x + s / 2, p.y + s / 2), s * 0.85f, lh::ui::kAccent);
  ImGui::Dummy(ImVec2(s, s));
  ImGui::SameLine(0, s * 0.45f);
  ImGui::TextUnformatted(text);
  ImGui::PopFont();
  ImGui::Dummy(ImVec2(0, ImGui::GetStyle().ItemSpacing.y));
}


// A short tooltip on the last item, also when it's disabled.
void Tip(const char* text) {
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled | ImGuiHoveredFlags_DelayShort)) ImGui::SetTooltip("%s", text);
}

bool BeginFacts(const char* id) {
  return ImGui::BeginTable(id, 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg);
}

// A summary tile on the overview: a big number and what it counts.

bool Confirm(const char* id, const char* text) {
  bool yes = false;
  if (ImGui::BeginPopupModal(id, nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    ImGui::TextWrapped("%s", text);
    ImGui::Spacing();
    const float w = ImGui::GetFontSize() * 7, h = ImGui::GetFrameHeight() * 1.5f;
    if (ImGui::Button(TR("Yes"), ImVec2(w, h))) { yes = true; ImGui::CloseCurrentPopup(); }
    ImGui::SameLine();
    if (ImGui::Button(TR("Cancel"), ImVec2(w, h))) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
  }
  return yes;
}

json Settings(const State& s) {
  json j = json::parse(s.settingsJson, nullptr, false);
  return j.is_object() ? j : json::object();
}

// The headset's eye height above SteamVR's Room Setup floor and its up axis's vertical component, when a covered body
// uses a height, the room is trusted (200-202 aren't) and the headset is worn (a proximity sensor, or recent motion);
// else {0, 0}.
std::pair<double, double> WornHeadset(const json& st) {
  auto* sys = vr::VRSystem();
  auto* ch = vr::VRChaperone();
  if (!sys || !ch || !(st.value("moveCoveredBody", false) || st.value("moveCoveredArms", false)) || !st.contains("bodyHeightMeasuredCm"))
    return {0, 0};
  const auto c = ch->GetCalibrationState();
  if (c >= vr::ChaperoneCalibrationState_Error && c < vr::ChaperoneCalibrationState_Error_PlayAreaInvalid) return {0, 0};
  const auto lvl = sys->GetTrackedDeviceActivityLevel(vr::k_unTrackedDeviceIndex_Hmd);
  if (lvl != vr::k_EDeviceActivityLevel_UserInteraction &&
      (lvl != vr::k_EDeviceActivityLevel_UserInteraction_Timeout ||
       sys->GetBoolTrackedDeviceProperty(vr::k_unTrackedDeviceIndex_Hmd, vr::Prop_ContainsProximitySensor_Bool)))
    return {0, 0};
  vr::TrackedDevicePose_t pose{};
  sys->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0, &pose, 1);
  if (!pose.bPoseIsValid || pose.eTrackingResult != vr::TrackingResult_Running_OK) return {0, 0};
  return {pose.mDeviceToAbsoluteTracking.m[1][3], pose.mDeviceToAbsoluteTracking.m[1][1]};
}
}  // namespace

Ui::Ui(int port) : client_(port) {
  std::ifstream in(SettingsPath());
  const json j = json::parse(in, nullptr, false);
  if (j.is_object()) {
    detail_ = j.value("advanced", false) ? viewer::Detail::Advanced : viewer::Detail::Basic;
    logs_.Filter().debug = j.value("debugLog", false);
  }
  update_.Start();
  // OPENHOUSE_OVERLAY_PAGE (testing, with OPENHOUSE_OVERLAY_SNAPSHOT): the page shown first.
  if (const char* page = std::getenv("OPENHOUSE_OVERLAY_PAGE")) {
    const std::string p = page;
    if (p == "confirm") { offered_ = true; confirm_ = true; }  // the confirmation popup instead of the first one
    if (p == "estimation-intro") estimationIntro_ = true;
    if (p == "estimation-setup") setupStep_ = 0, setupOpen_ = true;
    // the VRChat step, with its data in, or still waiting past the minute
    if (p == "estimation-setup-vrchat") setupStep_ = 1, setupMode_ = 0, setupOpen_ = true;
    if (p == "estimation-setup-waiting") setupStep_ = 1, setupMode_ = 0, setupOpen_ = true, setupWaitFrom_ = 1;
    page_ = p.rfind("estimation", 0) == 0 ? Page::Estimation : p == "devices" ? Page::Devices : p == "bases" ? Page::Bases : p == "dongles" ? Page::Dongles : p == "map" ? Page::Map
          : p == "settings" ? Page::Settings : p == "debug" ? Page::Debug : p == "about" ? Page::About : Page::Overview;
  }
}

void Ui::SaveSettings() const {
  const json j = {{"advanced", detail_ == viewer::Detail::Advanced}, {"debugLog", const_cast<Ui*>(this)->logs_.Filter().debug}};
  std::error_code ec;
  std::filesystem::create_directories(SettingsPath().parent_path(), ec);
  std::ofstream(SettingsPath()) << j.dump(2) << "\n";
}

void Ui::SetUpImGui(float k) {
  ImGuiIO& io = ImGui::GetIO();
  io.IniFilename = nullptr;
  // Plain ImGui, with roomy frames: easy to hit with a laser pointer.
  ImGui::GetStyle() = ImGuiStyle();
  ImGui::StyleColorsDark();
  ImGuiStyle& style = ImGui::GetStyle();
  style.WindowRounding = 0;
  style.FramePadding = ImVec2(8, 6);
  style.ItemSpacing = ImVec2(10, 8);
  style.WindowPadding = ImVec2(12, 12);
  style.ScaleAllSizes(k);
  style.FontScaleMain = k;
  lh::ui::ApplyTheme(k);
  style.Colors[ImGuiCol_ChildBg] = lh::ui::CardColor();   // bordered panels are cards over the snow
}

// A wide, tall button: the main actions, easy to hit with a laser pointer.
static bool BigButton(const char* label, float width = 0) {
  return ImGui::Button(label, ImVec2(width, ImGui::GetFrameHeight() * 1.25f));
}

// The same, for what can't be undone (they ask first).
static bool DangerButton(const char* label, float width = 0) { return BigButton(label, width); }

void Ui::Toast(const std::string& text, bool error) {
  toast_ = text;
  toastError_ = error;
  toastUntil_ = now_ + 6;
}

void Ui::Send(const std::string& text, const std::string& what) {
  const uint64_t id = client_.SendCommand(text);
  if (!id) { Toast(TR("Not connected"), true); return; }
  pending_[id] = what;
}

void Ui::Poll(double now) {
  now_ = now;
  client_.Poll(now);
  PollBaseChannels();
  CheckInterference(client_.Current());
  CheckBaseWaking(client_.Current());
  CheckUsbFailsafe(client_.Current());
  for (const auto& r : client_.TakeReplies()) {
    const auto it = pending_.find(r.id);
    const std::string what = it == pending_.end() ? "command" : it->second;
    if (it != pending_.end()) pending_.erase(it);
    if (r.ok) Toast(what);
    else Toast(r.error.empty() ? lh::i18n::Fmt(TR("%s failed"), what.c_str()) : lh::i18n::Fmt(TR("%s failed: %s"), what.c_str(), r.error.c_str()), true);
  }
  if (inVR_) {
    // The covered body's height, measured standing: the worn headset's eye height, upright and still. The driver
    // publishes bodyHeightMeasuredCm, so an older one (which would refuse it) is never sent it.
    // shortcut: raise-only, so a high reading (tiptoe, a step, kneeling on a bed, a raised playspace offset) stays
    // until the slider fixes it; require two matching stands if users report it.
    static lh::StandingHeight standing;
    const json st = Settings(client_.Current());
    const auto [eye, up] = WornHeadset(st);
    if (const double e = standing.Add(now, eye, up); e > 0) {
      const double cm = e / 0.936 * 100;  // the usual eye height to stature ratio
      if (cm >= 145 && cm <= 220 && cm >= st.value("bodyHeightMeasuredCm", 0.0) + 2) {
        Send(json{{"cmd", "set"}, {"key", "bodyHeightMeasuredCm"}, {"value", std::lround(cm)}}.dump(), TR("Your height"));
        standing.Add(now, 0, 0);  // the next needs another 2 s still, by when the driver has republished it
      }
    }
  }
}

void Ui::Draw(float width, float height) {
  ImGui::SetNextWindowPos(ImVec2(0, 0));
  ImGui::SetNextWindowSize(ImVec2(width, height));
  ImGui::Begin("openhouse", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus |
                                         ImGuiWindowFlags_NoScrollbar);
  lh::ui::Snow(ImGui::GetWindowDrawList(), ImVec2(0, 0), ImVec2(width, height));
  CheckRepeaters(client_.Current());
  ReplacedBanner();
  const float statusHeight = ImGui::GetFrameHeightWithSpacing() + 4 * lh::ui::Scale();
  const float body = ImGui::GetContentRegionAvail().y - statusHeight;
  Sidebar(body);
  ImGui::SameLine();
  ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0, 0, 0, 0));
  ImGui::BeginChild("page", ImVec2(0, body), ImGuiChildFlags_None);
  ImGui::PopStyleColor();
  switch (page_) {
    case Page::Overview: Overview(); break;
    case Page::Devices: Devices(); break;
    case Page::Estimation: Estimation(); break;
    case Page::Bases: Bases(); break;
    case Page::Dongles: Dongles(); break;
    case Page::Map: Map(); break;
    case Page::Settings: SettingsPage(); break;
    case Page::Debug: Debug(); break;
    case Page::About: About(); break;
  }
  ImGui::EndChild();
  StatusBar();
  ReportPopup();
  NoticePopups();
  ImGui::End();
}

void Ui::Sidebar(float height) {
  // Wide enough for the logo and the name beside it.
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  const float name = ImGui::CalcTextSize(NOTR("openhouse")).x;
  ImGui::PopFont();
  const float logoSide = ImGui::GetFontSize() * 2.6f;
  float w = std::max(ImGui::GetFontSize() * 10, logoSide + name + ImGui::GetStyle().ItemSpacing.x + ImGui::GetStyle().WindowPadding.x * 2 + 4);
  // And for the room buttons' labels, which some languages make long.
  for (const char* label : {TR("Save last 5 minutes"), TR("Saving recording..."), TR("Record session"), TR("Stop recording"), TR("Reset room")})
    w = std::max(w, ImGui::CalcTextSize(label).x + (ImGui::GetStyle().FramePadding.x + ImGui::GetStyle().WindowPadding.x) * 2 + 2);
  // And the page names beside their icons (NavItem: icon at 0.9 em, up to 1.35 em wide, then 0.75 em).
  for (const char* label : {TR("Tracker estimation"), TR("Base stations")})
    w = std::max(w, ImGui::CalcTextSize(label).x + ImGui::GetFontSize() * 3.6f + ImGui::GetStyle().WindowPadding.x * 2);
  ImGui::BeginChild("sidebar", ImVec2(w, height), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar);
  if (logo_) {
    ImGui::Image(static_cast<ImTextureID>(logo_), ImVec2(logoSide, logoSide));
    ImGui::SameLine();
  }
  ImGui::BeginGroup();
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  ImGui::TextUnformatted(NOTR("openhouse"));
  ImGui::PopFont();
  ImGui::EndGroup();
  ImGui::TextDisabled("v%s", lh::kVersion);
  UpdateCard();
  FirmwareCard();
  ImGui::Spacing();
  ImGui::Separator();
  ImGui::Spacing();
  using lh::ui::Icon;
  struct Item { Page page; const char* label; Icon icon; };
  const Item items[] = {{Page::Overview, TR("Overview"), Icon::Overview},   {Page::Devices, TR("Devices"), Icon::Tracker},
                        {Page::Bases, TR("Base stations"), Icon::BaseStation}, {Page::Dongles, TR("Dongles"), Icon::Dongle},
                        {Page::Map, TR("Room map"), Icon::Map},           {Page::Estimation, TR("Tracker estimation"), Icon::Body},
                        {Page::Settings, TR("Settings"), Icon::Settings}, {Page::Debug, TR("Debug"), Icon::Debug},
                        {Page::About, TR("About"), Icon::About}};
  // Tall rows (easy to hit with a laser pointer), as tall as fits above the room actions.
  const float gap = 4 * lh::ui::Scale();
  const float bottom = ImGui::GetTextLineHeightWithSpacing() * 2.2f + ImGui::GetFrameHeight() * 1.25f * 3 +
                       ImGui::GetStyle().ItemSpacing.y * 5;
  const float room = ImGui::GetWindowHeight() - ImGui::GetCursorPosY() - bottom;
  const float rowHeight = std::clamp(room / float(std::size(items)) - gap, ImGui::GetFrameHeight(), ImGui::GetFrameHeight() * 1.3f);
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, gap));
  for (const auto& item : items)
    if (lh::ui::NavItem(item.label, item.icon, page_ == item.page, rowHeight)) page_ = item.page;
  ImGui::PopStyleVar();
  // Recording and the room reset, then the connection, at the bottom.
  const float line = ImGui::GetTextLineHeightWithSpacing();
  const float actions = ImGui::GetFrameHeight() * 1.25f * 3 + ImGui::GetStyle().ItemSpacing.y * 4;
  ImGui::SetCursorPosY(std::max(ImGui::GetCursorPosY(), ImGui::GetWindowHeight() - line * 2.2f - actions));
  RoomActions();
  ImGui::Separator();
  Dot(client_.Connected() ? kGood : kBad);
  ImGui::TextUnformatted(client_.Connected() ? TR("Connected") : TR("Not connected"));
  ImGui::EndChild();
}

void Ui::RoomActions() {
  const bool connected = client_.Connected();
  const json settings = connected ? Settings(client_.Current()) : json::object();
  const bool recording = settings.value("recording", false);
  const bool saving = settings.value("reportBusy", false);
  ImGui::BeginDisabled(!connected || saving || !settings.value("recentCapture", false));
  if (BigButton(saving ? TR("Saving recording...") : TR("Save last 5 minutes"), -1))
    Send(R"({"cmd":"saveRecent"})", "Save last 5 minutes");
  Tip(TR("Saves a bug report with the last 5 minutes of tracking data"));
  ImGui::EndDisabled();
  ImGui::BeginDisabled(!connected || (saving && !recording));
  if (recording) {
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.16f, 0.14f, 1));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.90f, 0.24f, 0.20f, 1));
  }
  if (BigButton(recording ? TR("Stop recording") : TR("Record session"), -1))
    Send(json{{"cmd", "record"}, {"on", !recording}}.dump(), recording ? TR("Stop recording") : TR("Record session"));
  if (recording) ImGui::PopStyleColor(2);
  Tip(recording ? TR("Stops and saves a bug report with the recording") : TR("Records the raw tracking data for a bug report"));
  ImGui::EndDisabled();
  ImGui::BeginDisabled(!connected);
  if (BigButton(TR("Reset room"), -1)) ImGui::OpenPopup(TR("Reset the room?"));
  Tip(TR("Relearns the base stations of the room in use; your other rooms are kept"));
  if (BigButton(TR("Reset all rooms"), -1)) ImGui::OpenPopup(TR("Reset all rooms?"));
  ImGui::EndDisabled();
  if (Confirm(TR("Reset the room?"), TR("The base stations of the room in use will be learned again. Other rooms are kept.")))
    Send(R"({"cmd":"resetRoom","all":false})", "Reset room");
  if (Confirm(TR("Reset all rooms?"), TR("Every room is forgotten and all base stations will be learned again.")))
    Send(R"({"cmd":"resetRoom"})", "Reset all rooms");
}

void Ui::CopyServerLog() {
  const std::string dir = SteamVRLogDirectory();
  std::string text;
  if (!dir.empty()) {
    std::ifstream in(std::filesystem::u8path(dir + "/vrserver.txt"), std::ios::binary);
    if (in) text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  if (text.empty()) {
    logCopyResult_ = TR("vrserver.txt not found");
  } else {
    ImGui::SetClipboardText(text.c_str());
    logCopyResult_ = TR("Copied vrserver.txt");
  }
  showLogCopy_ = true;
}

void Ui::ReportPopup() {
  if (showLogCopy_) { ImGui::OpenPopup(NOTR("vrserver logs")); showLogCopy_ = false; }
  if (ImGui::BeginPopupModal(NOTR("vrserver logs"), nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    ImGui::TextUnformatted(logCopyResult_.c_str());
    ImGui::Spacing();
    if (BigButton(TR("Close"), ImGui::GetFontSize() * 10)) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
  }
  // A new report from the driver (Stop recording, Save bug report): say where it is.
  if (client_.Connected() && client_.HaveState()) {
    const json r = Settings(client_.Current()).value("report", json::object());
    const uint64_t count = r.value("count", uint64_t(0));
    if (reportCount_ != UINT64_MAX && count > reportCount_) {
      reportPath_ = r.value("path", std::string());
      reportError_ = r.value("error", std::string());
      showReport_ = true;
    }
    reportCount_ = count;
  }
  if (showReport_) { ImGui::OpenPopup(TR("Bug report")); showReport_ = false; }
  if (ImGui::BeginPopupModal(TR("Bug report"), nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    if (reportPath_.empty()) {
      ImGui::TextColored(kBad, TR("Couldn't save the bug report"));
      if (!reportError_.empty()) ImGui::TextUnformatted(reportError_.c_str());
    } else {
      ImGui::TextUnformatted(TR("Saved to:"));
      ImGui::TextColored(kInfo, "%s", reportPath_.c_str());
    }
    ImGui::Spacing();
    const float w = ImGui::GetFontSize() * 10;
    if (!reportPath_.empty()) {
      if (BigButton(TR("Open folder"), w)) UpdateCheck::Open(reportPath_.substr(0, reportPath_.find_last_of("/\\")));
      ImGui::SameLine();
    }
    if (BigButton(TR("Close"), w)) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
  }
}

// A new release: a small card at the top of the sidebar, out of the pages' way.
void Ui::UpdateCard() {
  if (update_.Done() && update_.Newer()) OfferUpdate(update_.Latest());
  const NoticeState n = Notice();
  if (n.kind != NoticeKind::Newer || (n.handled && n.error.empty())) return;
  ImGui::Spacing();
  ImGui::TextColored(kAccent, TR("%s available"), n.tag.c_str());
  if (!n.error.empty()) ImGui::TextColored(kBad, "%s", n.error.c_str());
  const float ignore = ImGui::CalcTextSize(TR("Ignore")).x + ImGui::GetStyle().FramePadding.x * 2;
  if (ImGui::Button(TR("Update"), ImVec2(ImGui::GetContentRegionAvail().x - ignore - ImGui::GetStyle().ItemSpacing.x, 0)))
    confirm_ = true;
  ImGui::SameLine();
  if (ImGui::Button(TR("Ignore"), ImVec2(ignore, 0))) ActOnNotice(NoticeAction::Ignore);
}

// A dongle or device radio older than the installed openhouse's firmware: a card under the update one.
void Ui::FirmwareCard() {
  const NoticeState n = Notice();
  if (n.kind != NoticeKind::Firmware || (n.handled && n.error.empty())) return;
  ImGui::Spacing();
  ImGui::TextColored(kWarn, TR("Firmware update needed"));
  ImGui::PushTextWrapPos(0);
  ImGui::TextDisabled("%s", n.tag.c_str());
  ImGui::PopTextWrapPos();
  if (!n.error.empty()) ImGui::TextColored(kBad, "%s", n.error.c_str());
  const float ignore = ImGui::CalcTextSize(TR("Ignore")).x + ImGui::GetStyle().FramePadding.x * 2;
  if (ImGui::Button(TR("Update"), ImVec2(ImGui::GetContentRegionAvail().x - ignore - ImGui::GetStyle().ItemSpacing.x, 0)))
    confirm_ = true;
  ImGui::SameLine();
  if (ImGui::Button(TR("Ignore"), ImVec2(ignore, 0))) ActOnNotice(NoticeAction::Ignore);
}

// A SteamVR update replaced the driver: across the top, above the sidebar and the page (which
// get what's left, so nothing is covered).
void Ui::ReplacedBanner() {
  const NoticeState n = Notice();
  if (n.kind != NoticeKind::Replaced || (n.handled && n.error.empty())) return;
  ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.45f, 0.16f, 0.16f, 1));
  ImGui::BeginChild("replaced", ImVec2(0, 0), ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysUseWindowPadding);
  ImGui::PopStyleColor();
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted(TR("A SteamVR update replaced the openhouse driver"));
  if (!n.error.empty()) { ImGui::SameLine(); ImGui::TextColored(kBad, "%s", n.error.c_str()); }
  const float w = ImGui::GetFontSize() * 7, wide = ImGui::CalcTextSize(TR("Uninstall openhouse")).x + ImGui::GetStyle().FramePadding.x * 4;
  ImGui::SameLine(ImGui::GetContentRegionMax().x - w * 2 - wide - ImGui::GetStyle().ItemSpacing.x * 2);
  if (ImGui::Button(TR("Fix"), ImVec2(w, 0))) { uninstall_ = false; confirm_ = true; }
  ImGui::SameLine();
  if (ImGui::Button(TR("Uninstall openhouse"), ImVec2(wide, 0))) { uninstall_ = true; confirm_ = true; }
  ImGui::SameLine();
  if (ImGui::Button(TR("Ignore"), ImVec2(w, 0))) ActOnNotice(NoticeAction::Ignore);
  ImGui::EndChild();
}

// A new release, once a session when it's first known; and the confirmation before updating or
// fixing (VR shuts down).
void Ui::NoticePopups() {
  const NoticeState n = Notice();
  const bool replaced = n.kind == NoticeKind::Replaced;
  const float fs = ImGui::GetFontSize(), w = fs * 9;
  const ImVec2 center = ImGui::GetMainViewport()->GetCenter();
  if (n.kind == NoticeKind::Newer && !n.handled && !offered_) {
    offered_ = true;
    ImGui::OpenPopup(TR("Update available"));
  }
  if (confirm_) {
    confirm_ = false;
    ImGui::OpenPopup(TR("Confirm"));
  }
  ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
  if (ImGui::BeginPopupModal(TR("Update available"), nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoTitleBar)) {
    ImGui::PushFont(nullptr, lh::ui::kTitleSize);
    ImGui::Text(TR("openhouse %s is available"), n.tag.c_str());
    ImGui::PopFont();
    ImGui::Text(TR("You have v%s"), lh::kVersion);
    ImGui::Spacing();
    if (BigButton(TR("Update"), w)) { ImGui::CloseCurrentPopup(); confirm_ = true; }
    ImGui::SameLine();
    if (BigButton(TR("Ignore"), w)) { ActOnNotice(NoticeAction::Ignore); ImGui::CloseCurrentPopup(); }
    ImGui::EndPopup();
  }
  ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
  if (ImGui::BeginPopupModal(TR("Confirm"), nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoTitleBar)) {
    ImGui::PushFont(nullptr, lh::ui::kTitleSize);
    const bool remove = replaced && uninstall_;
    const bool firmware = n.kind == NoticeKind::Firmware;
    ImGui::TextUnformatted(remove ? TR("Uninstall openhouse?") : replaced ? TR("Fix openhouse?") : firmware ? TR("Update the firmware?")
                                                                                       : lh::i18n::Fmt(TR("Update openhouse to %s?"), n.tag.c_str()).c_str());
    ImGui::PopFont();
    if (firmware) {   // openhouse-updater: VR keeps running
      ImGui::TextDisabled(TR("The firmware updater opens on your desktop"));
    } else {
      ImGui::TextColored(kWarn, TR("VR will shut down. These will be closed:"));
      ImGui::TextUnformatted(ClosingText(inVR_).c_str());
    }
    if (remove) ImGui::TextDisabled(TR("Your room and settings are kept"));
    else if (!replaced && !firmware) ImGui::TextDisabled(TR("The changelog opens on your desktop"));
    ImGui::Spacing();
    if (BigButton(remove ? TR("Uninstall") : replaced ? TR("Fix") : TR("Update"), w)) {
      ActOnNotice(remove ? NoticeAction::Uninstall : NoticeAction::Update);
      ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (BigButton(TR("Cancel"), w)) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
  }
}

void Ui::StatusBar() {
  ImGui::Separator();
  bool any = false;
  if (!toast_.empty() && now_ < toastUntil_) {
    if (any) ImGui::SameLine(0, ImGui::GetFontSize() * 2);
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(toastError_ ? kBad : kGood, "%s", toast_.c_str());
    any = true;
  } else if (!pending_.empty()) {
    if (any) ImGui::SameLine(0, ImGui::GetFontSize() * 2);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("...");
    any = true;
  }
  if (!any) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("");
  }
  // The installer's menu (flashing, updates, tools), easy to find again: bottom right, as in the dongle manager.
  const float gap = ImGui::GetStyle().ItemSpacing.x;
  const char* instLabel = TR("Open openhouse installer");
  const float instW = ImGui::CalcTextSize(instLabel).x + ImGui::GetStyle().FramePadding.x * 2;
  const float w = instW + (inVR_ ? 0 : gap + lh::ui::LanguageComboWidth() + (drawScale_ ? gap + lh::ui::ScaleComboWidth() : 0));
  ImGui::SameLine(std::max(ImGui::GetCursorPosX(), ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x - w));
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.36f, 0.62f, 1));
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.24f, 0.44f, 0.74f, 1));
  if (ImGui::Button(instLabel)) {
    std::string error;
    if (!OpenInstaller(&error)) Toast(error, true);
  }
  ImGui::PopStyleColor(2);
  if (!inVR_) {
    ImGui::SameLine(0, gap);
    lh::ui::LanguageCombo();
    if (drawScale_) {
      ImGui::SameLine(0, gap);
      drawScale_();
    }
  }
}

// ---- pages ----

void Ui::Overview() {
  Title(TR("Overview"), lh::ui::Icon::Overview);
  if (!client_.Connected()) {
    ImGui::TextColored(kBad, TR("Not connected to the driver"));
    return;
  }
  const State& s = client_.Current();
  const json st = Settings(s);
  int seen = 0, placed = 0;
  for (const auto& b : s.bases) { seen += b.seen; placed += b.seen && (b.origin || b.learned); }

  // One line: room, runtime, driver, recording.
  if (seen == 0) ImGui::TextColored(kWarn, TR("Room: no base stations"));
  else ImGui::TextColored(s.room.settled ? kGood : kWarn, TR("Room: %s (%d / %d placed)"), s.room.settled ? TR("Ready") : TR("Learning"), placed, seen);
  // The next part on this line if it fits, else on the next one.
  const auto next = [](const std::string& text) {
    const float gap = ImGui::GetFontSize() * 2;
    if (ImGui::GetItemRectMax().x + gap + ImGui::CalcTextSize(text.c_str()).x <= ImGui::GetWindowPos().x + ImGui::GetContentRegionMax().x)
      ImGui::SameLine(0, gap);
    return text;
  };
  ImGui::TextUnformatted(next(lh::i18n::Fmt(TR("Runtime: %s"), st.value(NOTR("steamvr"), false) ? NOTR("SteamVR") : st.value(NOTR("host"), std::string("?")).c_str())).c_str());
  ImGui::TextUnformatted(next(lh::i18n::Fmt(TR("Driver: v%s"), client_.Version().empty() ? "?" : client_.Version().c_str())).c_str());
  if (st.value("recording", false)) ImGui::TextColored(kBad, "%s", next(TR("Recording")).c_str());
  BasePowerSummary(next);

  // Devices: what each one is doing.
  ImGui::SeparatorText(TR("Devices"));
  const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp;
  if (s.devices.empty()) ImGui::TextDisabled(TR("No devices"));
  else if (ImGui::BeginTable("devices", 6, flags)) {
    std::vector<const Device*> ordered;
    for (const auto& d : s.devices) ordered.push_back(&d);
    std::stable_sort(ordered.begin(), ordered.end(), [](const Device* a, const Device* b) { return (a->role == "hmd") > (b->role == "hmd"); });
    ImGui::TableSetupColumn(TR("Device"), 0, 2.2f);
    ImGui::TableSetupColumn(TR("Serial"), 0, 1.6f);
    ImGui::TableSetupColumn(TR("State"), 0, 1.2f);
    ImGui::TableSetupColumn(TR("Battery"), 0, 1.6f);
    ImGui::TableSetupColumn(TR("Bases"), 0, 0.8f);
    ImGui::TableSetupColumn(TR("Primary base"), 0, 1.8f);
    ImGui::TableHeadersRow();
    for (const Device* dp : ordered) {
      const Device& d = *dp;
      ImGui::PushID(d.serial.c_str());
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      if (SelectableDeviceLabel(DeviceName(d).c_str(), false, ImGuiSelectableFlags_SpanAllColumns)) {
        selectedDevice_ = d.serial;
        page_ = Page::Devices;
      }
      ImGui::TableNextColumn(); ImGui::TextUnformatted(d.serial.c_str());
      ImGui::TableNextColumn(); ImGui::TextColored(DeviceColor(d), "%s", DeviceStateText(d).c_str());
      ImGui::TableNextColumn();
      if (d.battery) {
        char text[24];
        std::snprintf(text, sizeof text, "%d%%%s", *d.battery, d.charging ? " +" : "");
        const ImVec4 c = *d.battery <= 15 ? kBad : *d.battery <= 35 ? kWarn : kGood;
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, c);
        ImGui::ProgressBar(*d.battery / 100.f, ImVec2(-1, 0), text);
        ImGui::PopStyleColor();
      } else {
        ImGui::TextDisabled("-");
      }
      ImGui::TableNextColumn();
      int lit = 0;
      for (const auto& c : d.coverage) lit += c.frames > 0;
      if (d.connected) ImGui::Text("%d", lit); else ImGui::TextDisabled("-");
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(d.primary.empty() ? "-" : BaseName(s, d.primary).c_str());
      ImGui::PopID();
    }
    ImGui::EndTable();
  }

  // Base stations: placement and who sees them.
  ImGui::SeparatorText(TR("Base stations"));
  if (s.bases.empty()) ImGui::TextDisabled(TR("No base stations"));
  else if (ImGui::BeginTable("bases", 5, flags)) {
    ImGui::TableSetupColumn(TR("Base station"), 0, 1.6f);
    ImGui::TableSetupColumn(TR("Serial"), 0, 1.6f);
    ImGui::TableSetupColumn(TR("Status"), 0, 2.6f);
    ImGui::TableSetupColumn(TR("Seen by"), 0, 0.9f);
    ImGui::TableSetupColumn(TR("Faults"), 0, 0.8f);
    ImGui::TableHeadersRow();
    for (const auto& b : s.bases) {
      ImGui::PushID(b.serial.c_str());
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      const std::string name = b.channel.empty() ? TR("Channel ?") : lh::i18n::Fmt(TR("Channel %s"), b.channel.c_str());
      if (ImGui::Selectable(name.c_str(), false, ImGuiSelectableFlags_SpanAllColumns)) {
        selectedBase_ = b.serial;
        page_ = Page::Bases;
      }
      ImGui::TableNextColumn(); ImGui::TextUnformatted(b.serial.c_str());
      ImGui::TableNextColumn(); ImGui::TextColored(BaseColor(b), "%s", BaseStatus(b, s.room.settleSigma).c_str());
      ImGui::TableNextColumn();
      int by = 0;
      for (const auto& d : s.devices)
        for (const auto& c : d.coverage) by += c.base == b.serial && c.frames > 0;
      ImGui::Text("%d", by);
      ImGui::TableNextColumn();
      if (b.faults) ImGui::TextColored(kBad, "0x%02x", b.faults); else ImGui::TextDisabled("-");
      ImGui::PopID();
    }
    ImGui::EndTable();
  }

  ImGui::Spacing();
  if (BigButton(TR("Copy vrserver logs"))) CopyServerLog();
}

void Ui::CancelTrackerName(uint64_t edit) {
  if (edit == renameEdit_) renameSerial_.clear();
}

void Ui::CommitTrackerName(std::string_view name, uint64_t edit) {
  if (renameSerial_.empty() || edit != renameEdit_) return;
  const std::string serial = std::move(renameSerial_);
  renameSerial_.clear();
  if (!client_.Connected() || renameConnection_ != client_.ConnectionGeneration()) {
    Toast(TR("Tracker name not saved: driver connection changed"), true);
    return;
  }
  name = lh::telemetry::TrimTrackerName(name);
  if (name.size() > lh::telemetry::kTrackerNameMaxBytes) {
    Toast(lh::i18n::Fmt(TR("Tracker name is too long (%d bytes at most)"), int(lh::telemetry::kTrackerNameMaxBytes)), true);
    return;
  }
  try {
    Send(json{{"cmd", "renameTracker"}, {"serial", serial}, {"name", name}}.dump(), TR("Tracker name"));
  } catch (const json::type_error&) {
    Toast(TR("Tracker name is not valid UTF-8"), true);
  }
}

void Ui::Devices() {
  Title(TR("Devices"), lh::ui::Icon::Tracker);
  const State& s = client_.Current();
  if (s.devices.empty()) { ImGui::TextDisabled(TR("No devices")); return; }
  const float listWidth = ImGui::GetFontSize() * 20;
  ImGui::BeginChild("device-list", ImVec2(listWidth, 0), ImGuiChildFlags_Borders);
  for (const auto& d : s.devices) {
    if (selectedDevice_.empty()) selectedDevice_ = d.serial;
    ImGui::PushID(d.serial.c_str());
    Dot(DeviceColor(d));
    const std::string label = DeviceName(d) + "\n" + d.serial;
    if (SelectableDeviceLabel(label.c_str(), selectedDevice_ == d.serial, ImGuiSelectableFlags_None, ImVec2(0, ImGui::GetTextLineHeight() * 2.2f)))
      selectedDevice_ = d.serial;
    ImGui::PopID();
  }
  ImGui::EndChild();
  ImGui::SameLine();
  ImGui::BeginChild("device", ImVec2(0, 0), ImGuiChildFlags_Borders);
  const Device* d = nullptr;
  for (const auto& x : s.devices) if (x.serial == selectedDevice_) d = &x;
  if (!d) { ImGui::TextDisabled(TR("No device selected")); ImGui::EndChild(); return; }
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  ImGui::TextUnformatted(DeviceName(*d).c_str());
  ImGui::PopFont();
  ImGui::TextDisabled("%s  %s", d->model.c_str(), d->serial.c_str());
  ImGui::Spacing();
  if (BeginFacts("facts")) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::TextDisabled(TR("State"));
    ImGui::TableNextColumn();
    ImGui::TextColored(DeviceColor(*d), "%s", DeviceStateText(*d).c_str());
    if (d->battery) Row(TR("Battery"), "%s", (d->charging ? lh::i18n::Fmt(TR("%d%% (charging)"), *d->battery) : lh::i18n::Fmt("%d%%", *d->battery)).c_str());
    else Row(TR("Battery"), "-");
    Row(TR("Primary base"), "%s", d->primary.empty() ? "-" : BaseName(s, d->primary).c_str());
    if (d->valid) {
      Row(TR("Position"), "%.3f  %.3f  %.3f m", d->p[0], d->p[1], d->p[2]);
      Row(TR("Speed"), "%.2f m/s", std::sqrt(d->v[0] * d->v[0] + d->v[1] * d->v[1] + d->v[2] * d->v[2]));
    }
    ImGui::EndTable();
  }
  if (d->role == "tracker") {
    if (BigButton(TR("Rename tracker"))) {
      renameSerial_ = d->serial;
      renameConnection_ = client_.ConnectionGeneration();
      ++renameEdit_;
      if (nameKeyboard_) {
        if (!nameKeyboard_(d->name.c_str(), renameEdit_)) {
          renameSerial_.clear();
          Toast(TR("Couldn't open SteamVR keyboard"), true);
        }
      } else {
        std::snprintf(trackerName_.data(), trackerName_.size(), "%s", d->name.c_str());
        ImGui::OpenPopup(TR("Tracker name"));
      }
    }
    if (!d->name.empty()) {
      ImGui::SameLine();
      if (BigButton(TR("Clear name"))) {
        renameSerial_ = d->serial;
        renameConnection_ = client_.ConnectionGeneration();
        CommitTrackerName("", ++renameEdit_);
      }
    }
    if (ImGui::BeginPopupModal(TR("Tracker name"), nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
      if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
      const bool enter = ImGui::InputText(TR("Name"), trackerName_.data(), trackerName_.size(), ImGuiInputTextFlags_EnterReturnsTrue);
      if (BigButton(TR("Save")) || enter) {
        CommitTrackerName(trackerName_.data(), renameEdit_);
        ImGui::CloseCurrentPopup();
      }
      ImGui::SameLine();
      if (BigButton(TR("Cancel"))) {
        CancelTrackerName(renameEdit_);
        ImGui::CloseCurrentPopup();
      }
      ImGui::EndPopup();
    }
  }
  ImGui::SeparatorText(TR("Actions"));
  const bool canBuzz = d->role != "hmd" && d->connected;
  ImGui::BeginDisabled(!canBuzz);
  if (BigButton(TR("Vibrate"))) Send(json{{"cmd", "identify"}, {"serial", d->serial}}.dump(), lh::i18n::Fmt(TR("Identify %s"), d->serial.c_str()));
  ImGui::SameLine();
  if (DangerButton(TR("Power off"))) ImGui::OpenPopup(TR("Power off?"));
  ImGui::EndDisabled();
  if (Confirm(TR("Power off?"), lh::i18n::Fmt(TR("Turn %s off?"), d->serial.c_str()).c_str()))
    Send(json{{"cmd", "powerOff"}, {"serial", d->serial}}.dump(), lh::i18n::Fmt(TR("Power off %s"), d->serial.c_str()));
  ImGui::SameLine();
  bool enabled = d->enabled;
  const bool changed = ImGui::Checkbox(TR("Enabled"), &enabled);
  Tip(TR("Not tracked while off"));
  if (changed)
    Send(json{{"cmd", "enable"}, {"serial", d->serial}, {"enabled", enabled}}.dump(), lh::i18n::Fmt(enabled ? TR("Enable %s") : TR("Disable %s"), d->serial.c_str()));
  if (d->role != "hmd") {   // a headset without its IMU would shake the view
    bool imuOff = d->imuDisabled;
    if (ImGui::Checkbox(TR("Disable IMU (optical only, use only if faulty IMU)"), &imuOff))
      Send(json{{"cmd", "imu"}, {"serial", d->serial}, {"enabled", !imuOff}}.dump(), lh::i18n::Fmt(imuOff ? TR("IMU off %s") : TR("IMU on %s"), d->serial.c_str()));
    Tip(TR("For a device with a broken IMU"));
    // grayed out while its group's "Keep covered" is off
    const json st = Settings(s);
    ImGui::BeginDisabled(!st.value(d->role == "controller" ? "holdCoveredControllers" : d->role == "tracker" ? "holdCoveredTrackers" : "", false));
    bool hold = d->holdCovered;
    if (ImGui::Checkbox(TR("Keep when covered"), &hold))
      Send(json{{"cmd", "holdCovered"}, {"serial", d->serial}, {"enabled", hold}}.dump(),
           lh::i18n::Fmt(hold ? TR("Keep %s when covered") : TR("Don't keep %s when covered"), d->serial.c_str()));
    Tip(TR("Off: it's lost when covered"));
    ImGui::EndDisabled();
  }
  ImGui::SeparatorText(TR("Light"));
  if (d->coverage.empty()) ImGui::TextDisabled(TR("None"));
  for (const auto& c : d->coverage) {
    const bool used = std::find(d->bases.begin(), d->bases.end(), c.base) != d->bases.end();
    char text[256];
    std::snprintf(text, sizeof text, TR("%.1f sensors, %d sweeps"), c.sensors, c.frames);
    ImGui::ProgressBar(float(std::min(c.sensors / 12.0, 1.0)), ImVec2(ImGui::GetFontSize() * 18, 0), text);
    ImGui::SameLine();
    ImGui::TextUnformatted(used ? BaseName(s, c.base).c_str() : lh::i18n::Fmt(TR("%s (unused)"), BaseName(s, c.base).c_str()).c_str());
  }
  ImGui::EndChild();
}

void Ui::SetBaseChannel(BaseChannelChange change, bool automatic) {
  channelChange_ = std::move(change);
  automaticChannelChange_ = automatic;
  channelConnection_ = client_.ConnectionGeneration();
  channelDiscovery_ = std::async(std::launch::async, [request = channelChange_] {
    try { return DiscoverBaseChannel(request); }
    catch (const std::exception& e) { return BaseChannelDiscovery{{}, e.what()}; }
  });
}

void Ui::CancelBaseChannelChange(const std::string& error) {
  autoChannels_ = false;
  channelConfirmationDeadline_ = 0;
  channelLock_.reset();
  Toast(error, true);
}

void Ui::PollBaseChannels() {
  const State& state = client_.Current();
  const bool live = client_.FreshState(HostClockSeconds()) && Settings(state).value("live", false);
  if (client_.ConnectionGeneration() != autoChannelConnection_ || !client_.Connected()) autoChannels_ = false;
  const bool sameSession = live && channelConnection_ == client_.ConnectionGeneration();
  if (!sameSession && (channelDiscovery_.valid() || channelWrite_.valid() || channelConfirmationDeadline_)) {
    autoChannels_ = false;
    channelConnection_ = 0;
  }
  if (channelDiscovery_.valid()) {
    if (channelDiscovery_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    auto discovery = channelDiscovery_.get();
    if (!discovery.write) { CancelBaseChannelChange(discovery.error); return; }
    if (!sameSession || (automaticChannelChange_ && !autoChannels_) ||
        !CanChangeBaseChannel(state, channelChange_, automaticChannelChange_)) {
      CancelBaseChannelChange(TR("Channel change cancelled: station or live session changed"));
      return;
    }
    channelWrite_ = std::async(std::launch::async, [write = std::move(discovery.write)] {
      std::string error = write();
      return ChannelWriteResult{std::move(error), HostClockSeconds()};
    });
    channelLock_ = std::move(discovery.lock);
    return;
  }
  if (channelWrite_.valid()) {
    if (channelWrite_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    const auto result = channelWrite_.get();
    if (!sameSession || !result.error.empty()) {
      CancelBaseChannelChange(sameSession ? result.error : TR("Channel write not confirmed: live session changed"));
      return;
    }
    channelConfirmationAfter_ = result.completedAt;
    channelConfirmationDeadline_ = now_ + 25;
  }
  if (channelConfirmationDeadline_) {
    if (!sameSession) { CancelBaseChannelChange(TR("Channel write not confirmed: live session changed")); return; }
    if (BaseChannelObserved(state, channelChange_, channelConfirmationAfter_)) {
      channelConfirmationDeadline_ = 0;
      channelLock_.reset();
      Toast(lh::i18n::Fmt(TR("%s is now on channel %d"), channelChange_.serial.c_str(), channelChange_.to));
    } else {
      if (now_ >= channelConfirmationDeadline_) CancelBaseChannelChange(TR("New channel not confirmed by the trackers"));
      return;
    }
  }
  if (!autoChannels_ || !haveChannelBackend_ || !live) return;
  const auto changes = ResolveBaseChannels(state);
  if (!changes.empty()) SetBaseChannel(changes.front(), true);
}

void Ui::BaseChannelControls(const Base& base) {
  if (!base.lh2) return;
  const State& state = client_.Current();
  ImGui::SeparatorText(TR("Channel management"));
  if (!haveChannelBackend_) {
    ImGui::TextDisabled(TR("Install the Lighthouse BLE library to change channels"));
    return;
  }
  const bool busy = channelDiscovery_.valid() || channelWrite_.valid() || channelConfirmationDeadline_;
  if (busy) ImGui::Text(TR("Changing %s to channel %d..."), channelChange_.serial.c_str(), channelChange_.to);
  const bool live = client_.FreshState(HostClockSeconds()) && Settings(state).value("live", false);
  const auto free = FreeBaseChannels(state.bases);
  const int from = BaseChannel(base);
  const bool ready = !free.empty() && CanChangeBaseChannel(state, {base.serial, from, free.front()}, false);
  ImGui::BeginDisabled(!live || busy || !ready);
  if (ImGui::BeginCombo(TR("Change channel"), base.channel.c_str())) {
    for (int channel : free)
      if (ImGui::Selectable(std::to_string(channel).c_str())) SetBaseChannel({base.serial, from, channel});
    ImGui::EndCombo();
  }
  ImGui::EndDisabled();
  ImGui::BeginDisabled(!live);
  if (ImGui::Checkbox(TR("Automatically resolve channel conflicts"), &autoChannels_) && autoChannels_)
    autoChannelConnection_ = client_.ConnectionGeneration();
  ImGui::EndDisabled();
}

// The driver's base station management (settings "baseStations"; null when the driver has none).
static json BaseManagement(const State& s) {
  const json j = Settings(s);
  const auto it = j.find("baseStations");
  return it != j.end() && it->is_object() ? *it : json();
}
// What the Bluetooth helper found for a room station (an empty object when nothing).
static json BleStation(const json& bm, const std::string& serial) {
  if (bm.is_object())
    if (const auto st = bm.find("stations"); st != bm.end() && st->is_array())
      for (const auto& x : *st)
        if (x.is_object() && x.value("serial", std::string()) == serial) return x;
  return json::object();
}
// The helper's action, in the UI's language ("turned on", "put in standby", "turned off", "channel N").
static std::string ActionText(const std::string& a) {
  if (a == "turned on") return TR("turned on");
  if (a == "turned off") return TR("turned off");
  if (a == "put in standby") return TR("put in standby");
  if (a.rfind("channel ", 0) == 0) return lh::i18n::Fmt(TR("channel %s"), a.c_str() + 8);
  return a;
}
// Its light reaches a device now. Only connected ones: a device's coverage is only updated by its own data, so
// one turned off keeps showing the light it last saw.
static bool BaseLit(const State& s, const std::string& serial) {
  for (const auto& d : s.devices)
    if (d.connected)
      for (const auto& c : d.coverage)
        if (c.base == serial && c.frames > 0) return true;
  return false;
}
// The room's stations the driver manages (lit or not: the room map has them), with "Turn on automatically".
struct ManagedBase {
  std::string serial;
  bool lh2 = false, autoOn = true;
};
static std::vector<ManagedBase> ManagedBases(const json& bm) {
  std::vector<ManagedBase> out;
  if (bm.is_object())
    if (const auto b = bm.find("bases"); b != bm.end() && b->is_array())
      for (const auto& x : *b)
        if (x.is_object()) out.push_back({x.value("serial", std::string()), x.value("lh2", false), x.value("autoOn", true)});
  return out;
}
// Still looked for by the turn-on at start (the helper's chase: by room serial, or by its Bluetooth id).
static bool BaseChased(const json& bm, const std::string& serial, const json& station) {
  const auto c = bm.find("chase");
  if (c == bm.end() || !c->is_object() || !c->value("active", false)) return false;
  const auto p = c->find("pending");
  if (p == c->end() || !p->is_array()) return false;
  const std::string id = station.value("id", std::string());
  for (const auto& x : *p)
    if (x.is_string() && (x == serial || (!id.empty() && x == id))) return true;
  return false;
}
// A station's power as far as it can be told: 2.0 stations can't be asked, so without light seen it's what was
// last sent, never "off" for sure.
static std::string BasePowerText(const State& s, const json& bm, const std::string& serial, ImVec4* color) {
  const json x = BleStation(bm, serial);
  const std::string a = x.value("action", std::string());
  *color = kOff;
  if (x.value("busy", false)) {
    *color = kInfo;
    return a == "turned on" ? TR("turning on...") : a == "turned off" ? TR("turning off...") : a == "put in standby" ? TR("going to standby...") : ActionText(a) + "...";
  }
  // Turning it off / to standby failed: shown even with its light seen (it stayed on). A failed turn-on with
  // light seen is on all the same.
  if (!x.value("ok", true) && (a == "turned off" || a == "put in standby")) { *color = kBad; return TR("failed"); }
  if (BaseLit(s, serial)) { *color = kGood; return TR("on"); }
  if (BaseChased(bm, serial, x)) { *color = kInfo; return TR("looking for it..."); }
  if (x.empty()) return bm.value(NOTR("scanned"), false) ? TR("not found") : TR("looking for it...");
  if (!x.value("ok", true)) { *color = kBad; return TR("failed"); }
  if (a == "turned on") return TR("sent, not confirmed");
  if (a == "turned off") return TR("off sent");
  if (a == "put in standby") return TR("standby sent");
  return TR("no light seen");
}

void Ui::BaseManagementBar() {
  const State& s = client_.Current();
  const json bm = BaseManagement(s);
  if (!bm.is_object()) return;
  const bool manage = bm.value("manage", false), adapter = bm.value("adapter", false);
  bool m = manage;
  ImGui::BeginDisabled(!adapter && !manage);
  if (ImGui::Checkbox(TR("Manage base stations"), &m)) Send(json{{"cmd", "baseStations"}, {"manage", m}}.dump(), TR("Manage base stations"));
  ImGui::EndDisabled();
  ImGui::SameLine();
  const std::string error = bm.value("error", std::string());
  if (!adapter) {
    ImGui::TextColored(manage ? kWarn : kOff, "%s", error.empty() ? TR("No Bluetooth adapter found") : error.c_str());
    return;
  }
  if (!manage) { ImGui::TextDisabled(TR("Power and channels over Bluetooth")); return; }
  if (bm.value("scanning", false)) ImGui::TextDisabled(TR("Scanning..."));
  else if (!error.empty()) ImGui::TextColored(kWarn, "%s", error.c_str());
  else {
    int found = 0, linked = 0;
    if (const auto st = bm.find("stations"); st != bm.end() && st->is_array())
      for (const auto& x : *st)
        if (x.is_object()) { ++found; linked += !x.value("serial", std::string()).empty(); }
    ImGui::TextDisabled(TR("%d found, %d in this room"), found, linked);
  }
  bool power = bm.value("autoPower", false);
  if (ImGui::Checkbox(TR("Turn on and off with openhouse"), &power))
    Send(json{{"cmd", "baseStations"}, {"autoPower", power}}.dump(), TR("Base station power with openhouse"));
  if (power) {
    ImGui::SameLine();
    ImGui::TextDisabled(TR("2.0 stations:"));
    ImGui::SameLine();
    const bool off = bm.value("sleep", std::string("standby")) == "off";
    ImGui::SetNextItemWidth(std::max(ImGui::CalcTextSize(TR("Standby")).x, ImGui::CalcTextSize(TR("Off")).x) + ImGui::GetFrameHeight() + ImGui::GetStyle().FramePadding.x * 2);
    if (ImGui::BeginCombo("##sleep", off ? TR("Off") : TR("Standby"))) {
      if (ImGui::Selectable(TR("Standby"), !off)) Send(json{{"cmd", "baseStations"}, {"sleep", "standby"}}.dump(), TR("2.0 stations to standby"));
      if (ImGui::Selectable(TR("Off"), off)) Send(json{{"cmd", "baseStations"}, {"sleep", "off"}}.dump(), TR("2.0 stations off"));
      ImGui::EndCombo();
    }
  }
  // Every managed station, "Turn on automatically" or not; the ones not heard yet are looked for (one scan).
  const auto all = [&](const char* state, const char* what) {
    for (const auto& b : ManagedBases(bm)) Send(json{{"cmd", "basePower"}, {"serial", b.serial}, {"state", state}}.dump(), what);
  };
  if (ImGui::Button(TR("All on"))) all("on", TR("Base stations on"));
  ImGui::SameLine();
  if (ImGui::Button(TR("All off"))) all("off", TR("Base stations off"));
  ImGui::SameLine();
  if (ImGui::Button(TR("Scan again"))) Send(R"({"cmd":"baseScan"})", "Base station scan");
  ImGui::Spacing();
}

// Overview: each room station's power at a glance while management is on, with what's being sent.
void Ui::BasePowerSummary(const std::function<std::string(const std::string&)>& next) {
  const State& s = client_.Current();
  const json bm = BaseManagement(s);
  if (!bm.is_object() || !bm.value("manage", false)) return;
  if (!bm.value("adapter", false)) { ImGui::TextColored(kWarn, "%s", next(TR("Base stations: no Bluetooth adapter")).c_str()); return; }
  bool first = true;
  for (const auto& b : ManagedBases(bm)) {
    ImVec4 c;
    const std::string state = BasePowerText(s, bm, b.serial, &c);
    const std::string text = first ? lh::i18n::Fmt(TR("Base stations: %s %s"), Short(b.serial).c_str(), state.c_str()) : Short(b.serial) + " " + state;
    ImGui::TextColored(c, "%s", next(text).c_str());
    first = false;
  }
}

void Ui::BasePowerControls(const Base& base) {
  const State& s = client_.Current();
  const json bm = BaseManagement(s);
  if (!bm.is_object() || !bm.value("manage", false)) return;
  ImGui::SeparatorText(TR("Power"));
  const json st = BleStation(bm, base.serial);
  ImVec4 color;
  const std::string powerText = BasePowerText(s, bm, base.serial, &color);
  ImGui::TextColored(color, "%s", powerText.c_str());
  ImGui::SameLine();
  // Not heard over Bluetooth yet: still turned on / off from here (the helper looks for it first).
  if (st.empty()) ImGui::TextDisabled("%s", bm.value(NOTR("scanned"), false) ? TR("Not found over Bluetooth") : TR("Looking for it over Bluetooth..."));
  else ImGui::TextDisabled(TR("Bluetooth: %s"), st.value(NOTR("name"), std::string()).c_str());
  const bool busy = st.value("busy", false), ok = st.value("ok", true);
  const std::string action = ActionText(st.value("action", std::string())), err = st.value("error", std::string());
  if (busy) ImGui::TextColored(kInfo, TR("Sending: %s..."), action.c_str());
  else if (!ok) ImGui::TextColored(kBad, TR("%s failed: %s"), action.c_str(), err.c_str());
  else if (!action.empty()) ImGui::TextDisabled(TR("Last: %s"), action.c_str());
  for (const auto& m : ManagedBases(bm)) {
    if (m.serial != base.serial) continue;
    bool autoOn = m.autoOn;
    if (ImGui::Checkbox(TR("Turn on automatically"), &autoOn))
      Send(json{{"cmd", "baseStations"}, {"serial", base.serial}, {"autoOn", autoOn}}.dump(), std::string(TR("Turn on automatically")) + " " + base.serial);
  }
  const auto power = [&](const char* label, const char* state) {
    if (ImGui::Button(label)) Send(json{{"cmd", "basePower"}, {"serial", base.serial}, {"state", state}}.dump(), std::string(label) + " " + base.serial);
  };
  ImGui::BeginDisabled(busy);
  power(TRC("button", "On"), "on");
  ImGui::SameLine();
  if (base.lh2) { power(TR("Standby"), "standby"); ImGui::SameLine(); }
  power(TRC("button", "Off"), "off");
  if (base.lh2) {
    ImGui::SameLine();
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6);
    if (ImGui::BeginCombo(TR("Channel"), base.channel.empty() ? "?" : base.channel.c_str())) {
      for (int ch = 1; ch <= 16; ++ch)
        if (ImGui::Selectable(std::to_string(ch).c_str(), base.channel == std::to_string(ch)))
          Send(json{{"cmd", "baseChannel"}, {"serial", base.serial}, {"channel", ch}}.dump(), lh::i18n::Fmt(TR("Channel %d %s"), ch, base.serial.c_str()));
      ImGui::EndCombo();
    }
  }
  ImGui::EndDisabled();
}

void Ui::Bases() {
  Title(TR("Base stations"), lh::ui::Icon::BaseStation);
  BaseManagementBar();
  const State& s = client_.Current();
  // Managed: the room's stations no device has seen this session too (turned on from here).
  std::vector<Base> bases = s.bases;
  if (const json bm = BaseManagement(s); bm.is_object() && bm.value("manage", false))
    for (const auto& m : ManagedBases(bm))
      if (std::none_of(bases.begin(), bases.end(), [&](const Base& b) { return b.serial == m.serial; })) {
        Base b;
        b.serial = m.serial;
        b.lh2 = m.lh2;
        bases.push_back(b);
      }
  if (bases.empty()) { ImGui::TextDisabled(TR("No base stations")); return; }
  const float listWidth = ImGui::GetFontSize() * 20;
  ImGui::BeginChild("base-list", ImVec2(listWidth, 0), ImGuiChildFlags_Borders);
  for (const auto& b : bases) {
    if (selectedBase_.empty()) selectedBase_ = b.serial;
    ImGui::PushID(b.serial.c_str());
    Dot(BaseColor(b));
    char label[96];
    std::snprintf(label, sizeof label, "%s\n%s  %s", b.channel.empty() ? TR("Channel ?") : lh::i18n::Fmt(TR("Channel %s"), b.channel.c_str()).c_str(),
                  b.serial.c_str(), IsLh2(b) ? "2.0" : "1.0");
    if (ImGui::Selectable(label, selectedBase_ == b.serial, ImGuiSelectableFlags_None, ImVec2(0, ImGui::GetTextLineHeight() * 2.2f)))
      selectedBase_ = b.serial;
    ImGui::PopID();
  }
  ImGui::EndChild();
  ImGui::SameLine();
  ImGui::BeginChild("base", ImVec2(0, 0), ImGuiChildFlags_Borders);
  const Base* b = nullptr;
  for (const auto& x : bases) if (x.serial == selectedBase_) b = &x;
  if (!b) { ImGui::TextDisabled(TR("No base station selected")); ImGui::EndChild(); return; }
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  ImGui::TextUnformatted(BaseName(s, b->serial).c_str());
  ImGui::PopFont();
  ImGui::TextDisabled(TR("%s, Lighthouse %s"), b->serial.c_str(), IsLh2(*b) ? "2.0" : "1.0");
  ImGui::Spacing();
  if (BeginFacts("facts")) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::TextDisabled(TR("Placement"));
    ImGui::TableNextColumn();
    ImGui::TextColored(BaseColor(*b), "%s", BaseStatus(*b, s.room.settleSigma).c_str());
    Row(TR("Seen"), "%s", b->seen ? TR("Yes") : TR("No"));
    Row(TR("Uncertainty"), TR("%.1f mm"), b->sigma * 1000);
    Row(TR("Keyframes"), "%d", b->observations);
    if (b->placed) Row(TR("Position"), "%.3f  %.3f  %.3f m", b->p[0], b->p[1], b->p[2]);
    Row(TR("Mode"), "%d", b->mode);
    if (b->faults) Row(TR("Faults"), "0x%02x", b->faults);
    else Row(TR("Faults"), TR("None"));
    ImGui::EndTable();
  }
  BasePowerControls(*b);
  // Managed: the channel goes through the driver's helper (above), not the overlay's own Bluetooth.
  // (no "baseStations" from an older driver: json's value() throws on anything but an object)
  if (const json bm = BaseManagement(s); !bm.is_object() || !bm.value("manage", false)) BaseChannelControls(*b);
  ImGui::SeparatorText(TR("Seen by"));
  bool any = false;
  for (const auto& d : s.devices)
    for (const auto& c : d.coverage)
      if (c.base == b->serial && c.frames > 0) {
        any = true;
        Dot(DeviceColor(d), 4);
        ImGui::Text(TR("%s %s: %.1f sensors, %d sweeps"), DeviceName(d).c_str(), Short(d.serial).c_str(), c.sensors, c.frames);
      }
  if (!any) ImGui::TextDisabled(TR("None"));
  ImGui::EndChild();
}

namespace {
// Signal from the weaker side of the link: 4 bars at -55 dBm or better, none at -85 or worse.
int BarsFor(int a, int b) {
  const int w = std::min(a ? a : 0, b ? b : 0);
  if (!w) return -1;
  return w >= -55 ? 4 : w >= -65 ? 3 : w >= -75 ? 2 : w >= -85 ? 1 : 0;
}
int SignalBars(const Receiver& r) { return BarsFor(r.rssiDongle, r.rssiDevice); }
void Bars(int n) {
  const float h = ImGui::GetTextLineHeight(), bw = h * 0.22f, gap = h * 0.1f;
  const ImVec2 p = ImGui::GetCursorScreenPos();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec4 on = n >= 3 ? kGood : n == 2 ? kWarn : kBad;
  for (int i = 0; i < 4; ++i) {
    const float bh = h * (0.35f + 0.65f * (i + 1) / 4.f);
    dl->AddRectFilled(ImVec2(p.x + i * (bw + gap), p.y + h - bh), ImVec2(p.x + i * (bw + gap) + bw, p.y + h),
                      ImGui::GetColorU32(i < n ? on : kOff), bw * 0.3f);
  }
  ImGui::Dummy(ImVec2(4 * bw + 3 * gap, h));
}
ImVec4 LossColor(double loss) { return loss < 5 ? kGood : loss < 15 ? kWarn : kBad; }
// An icon the size of a text line, inline.
void InlineIcon(lh::ui::Icon icon, const ImVec4& color) {
  const float s = ImGui::GetTextLineHeight();
  const ImVec2 p = ImGui::GetCursorScreenPos();
  lh::ui::DrawIcon(ImGui::GetWindowDrawList(), icon, ImVec2(p.x + s / 2, p.y + s / 2), s * 0.85f, ImGui::GetColorU32(color));
  ImGui::Dummy(ImVec2(s, s));
  ImGui::SameLine();
}
const char* BoardName(int board) {
  switch (board) {
    case 0: return TR("Pro Micro");
    case 1: return TR("Holyiot");
    case 2: return TR("PCA10059");
    case 3: return TR("Kuroshin");
    case 23:
    case 24: return TR("NekoVR Receiver");
    case 25: return TR("Tundra Receiver");
    default: return TR("Dongle");
  }
}
// "OHDG-1B0DBC9CC3294DA2" -> "1B0DBC9C"
std::string ShortDongle(const std::string& serial) {
  const size_t dash = serial.find('-');
  const std::string hex = dash == std::string::npos ? serial : serial.substr(dash + 1);
  return hex.substr(0, 8);
}
std::string DongleName(int board, const std::string& serial) { return std::string(BoardName(board)) + " " + ShortDongle(serial); }
// Weak at or below this (the weaker way of the repeater's link), or when it answers under kWeakAnswered of
// what it's asked while relaying: at about -70 dBm a repeater answered only 55-65 %.
constexpr int kWeakDbm = -75;
constexpr double kWeakAnswered = 0.75;
}  // namespace

// Every repeater, wired (plugged in here, running as one) or wireless (joined a main over the air), with how
// it's doing in one word.
std::vector<Ui::RepeaterView> Ui::Repeaters(const State& s) const {
  std::vector<RepeaterView> out;
  auto mainName = [&](const std::string& netBase) -> std::string {
    for (const auto& [serial, d] : s.dongles) if (d.role == "main" && d.netBase == netBase) return DongleName(d.board, serial);
    return "";
  };
  std::set<std::string> plugged;   // short serials of repeaters plugged in here
  for (const auto& [serial, d] : s.dongles) {
    if (d.role != "repeater") continue;
    RepeaterView v;
    v.key = ShortDongle(serial); v.name = DongleName(d.board, serial); v.wired = true;
    v.main = d.main.empty() ? mainName(d.mainBase) : DongleName(s.dongles.count(d.main) ? s.dongles.at(d.main).board : -1, d.main);
    v.hearsMain = d.mainRssi;
    v.state = d.state >= 0 ? d.state : d.following ? 1 : 0;
    plugged.insert(v.key);
    out.push_back(std::move(v));
  }
  for (const auto& [serial, d] : s.dongles) {
    if (d.role != "main") continue;
    for (const auto& p : d.repeaters) {
      RepeaterView* v = nullptr;
      if (!p.serial.empty() && plugged.count(p.serial))
        for (auto& o : out) if (o.key == p.serial) v = &o;
      if (!v) {
        out.push_back({});
        v = &out.back();
        v->key = p.serial.empty() ? serial + "/" + std::to_string(p.id) : p.serial;
        v->name = p.serial.empty() ? lh::i18n::Fmt(TR("Repeater %d"), p.id + 1) : DongleName(p.board, p.serial);
        v->wired = false;
        v->hearsMain = p.hearsMainRssi;
        v->state = p.wireless ? p.state : -1;
      }
      v->main = DongleName(d.board, serial);
      v->heard = p.heardRssi;
      v->answersPerSec = p.answersPerSec;
      v->answeredShare = p.asksPerSec >= 5 ? p.answersPerSec / p.asksPerSec : -1;
      v->notAnswering = !p.answering && p.asksPerSec > 0;
      v->useless = d.uselessFor > 0;
      v->relaying = d.relaying;
    }
  }
  for (auto& v : out) {
    const int w = std::min(v.hearsMain ? v.hearsMain : 0, v.heard ? v.heard : 0);
    v.weak = v.state == 3 || (w && w <= kWeakDbm) || (v.relaying && v.answeredShare >= 0 && v.answeredShare < kWeakAnswered);
  }
  return out;
}

// One row of the repeaters table: name, its dongle, status, signal.
void Ui::RepeaterLine(const RepeaterView& v) {
  const float em = ImGui::GetFontSize();
  ImGui::TableNextRow();
  ImGui::TableNextColumn();
  InlineIcon(v.wired ? lh::ui::Icon::Wire : lh::ui::Icon::Wireless, kOff);
  ImGui::TextUnformatted(v.name.c_str());
  ImGui::TableNextColumn();
  if (v.main.empty()) ImGui::TextDisabled("-"); else ImGui::TextDisabled(TR("for %s"), v.main.c_str());
  ImGui::TableNextColumn();
  ImVec4 c = kInfo;
  std::string word = TR("Standby");
  if (v.state == 0) { c = kWarn; word = TR("Looking for a dongle"); }
  else if (v.notAnswering) { c = kBad; word = TR("Not answering"); }
  else if (v.weak) { c = kWarn; word = TR("Weak signal, move it closer"); }
  else if (v.useless) { c = kWarn; word = TR("Not helping here"); }
  else if (v.state == 2 || v.relaying) { c = kGood; word = TR("Relaying"); }
  Dot(c, em * 0.28f);
  ImGui::TextColored(c, "%s", word.c_str());
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) {
    std::string t = v.wired ? TR("Plugged in here") : TR("Wireless");
    if (!v.main.empty()) t += lh::i18n::Fmt(TR(", for %s"), v.main.c_str());
    if (v.hearsMain) t += "\n" + lh::i18n::Fmt(TR("Hears the dongle at %d dBm"), v.hearsMain);
    if (v.heard) t += "\n" + lh::i18n::Fmt(TR("Heard by the dongle at %d dBm"), v.heard);
    if (v.relaying) {
      char b[256];
      std::snprintf(b, sizeof b, TR("\n%.0f answers/s back"), v.answersPerSec);
      t += b;
      if (v.answeredShare >= 0) { std::snprintf(b, sizeof b, TR(", answers %.0f%% of what it's asked"), 100 * v.answeredShare); t += b; }
    }
    else t += TR("\nStandby: the devices lose nothing, so it isn't needed");
    ImGui::SetTooltip("%s", t.c_str());
  }
  ImGui::TableNextColumn();
  const int bars = BarsFor(v.hearsMain, v.heard);
  if (bars >= 0) Bars(bars); else ImGui::TextDisabled("-");
}

// Weak signal alone isn't worth a notification: a weak repeater that still gets the lost packets through is
// doing its job. Only one that isn't helping is: the main gave up on it (it got too few of the lost packets
// through), it doesn't answer, or it answers too little of what it's asked.
void Ui::CheckRepeaters(const State& s) {
  for (const auto& v : Repeaters(s)) {
    const bool helpless = v.useless || v.notAnswering || (v.relaying && v.answeredShare >= 0 && v.answeredShare < kWeakAnswered);
    if (!v.weak || !helpless || v.main.empty()) { weakSince_.erase(v.key); continue; }
    const double since = weakSince_.try_emplace(v.key, now_).first->second;   // (the clock starts near 0: no 0 sentinel)
    const auto told = weakTold_.find(v.key);
    if (now_ - since >= 5 && (told == weakTold_.end() || now_ - told->second > 600)) {
      weakTold_[v.key] = now_;
      alerts_.push_back(lh::i18n::Fmt(TR("%s and %s have low signal, bring them closer"), v.main.c_str(), v.name.c_str()));
    }
  }
}

// Strong signal both ways and still high loss, on most of a dongle's devices: not distance but something next to
// the dongle (a Wi-Fi router, a speaker on Wi-Fi, a USB 3 port). Only loss high enough to feel, held for ~30 s,
// and one notification every 15 minutes at most.
// Base stations being turned on by the driver (base station management): one notification each time.
void Ui::CheckBaseWaking(const State& s) {
  const json bm = BaseManagement(s);
  bool waking = bm.is_object() && bm.value("waking", false);
  if (bm.is_object())
    if (const auto st = bm.find("stations"); st != bm.end() && st->is_array())
      for (const auto& x : *st) waking |= x.is_object() && x.value("busy", false) && x.value("action", std::string()) == "turned on";
  if (waking && !baseWaking_) alerts_.push_back(TR("Base stations waking up..."));
  baseWaking_ = waking;
}

// A dongle in its USB fail-safe: once each time it goes in.
void Ui::CheckUsbFailsafe(const State& s) {
  std::set<std::string> now;
  for (const auto& [serial, d] : s.dongles)
    if (d.usbMode == 2) now.insert(serial);
  for (const auto& serial : now)
    if (!failsafeTold_.count(serial))
      alerts_.push_back(lh::i18n::Fmt(s.dongles.at(serial).compat
                                          ? TR("Doorman Dongle %s lost its USB connection. Move it to another USB port.")
                                          : TR("Doorman Dongle %s lost its USB connection. Move it to another USB port, or turn on Compatibility Mode in Doorman Dongle Manager."),
                                      serial.substr(5, 4).c_str()));
  failsafeTold_ = std::move(now);
}

void Ui::CheckInterference(const State& s) {
  constexpr double kLoss = 20, kStrong = -60, kEvery = 15 * 60, kTau = 30;
  if (interferenceT_ < 0) interferenceT_ = now_;
  const double dt = std::clamp(now_ - interferenceT_, 0.0, 5.0);
  interferenceT_ = now_;
  if (dt <= 0 || !client_.FreshState(HostClockSeconds())) return;
  struct Count { int strong = 0, lossy = 0; double loss = 0; };
  std::map<std::string, Count> dongles;
  for (const auto& r : s.receivers) {
    if (r.serial.rfind("OHDG-", 0) != 0 || r.connected.empty() || r.loss < 0) continue;
    if (r.rssiDongle == 0 || r.rssiDongle < kStrong || r.rssiDevice == 0 || r.rssiDevice < kStrong) continue;
    Count& c = dongles[r.serial.substr(0, r.serial.find('/'))];
    c.strong++; c.loss += r.loss;
  }
  const double a = 1 - std::exp(-dt / kTau);
  for (auto& [dongle, c] : dongles) {
    double& avg = lossAvg_[dongle];
    avg += a * (c.loss / c.strong - avg);
    lossSeen_[dongle] = now_;
    if (c.strong >= 1 && avg >= kLoss && now_ - interferenceTold_ >= kEvery) {
      interferenceTold_ = now_;
      alerts_.push_back(lh::i18n::Fmt(TR("Doorman Dongle %s has interference. Move it away from Wi-Fi routers and other wireless devices"), dongle.substr(5, 4).c_str()));
    }
  }
  for (auto it = lossAvg_.begin(); it != lossAvg_.end();)   // unplugged or nothing connected: start over
    it = now_ - lossSeen_[it->first] > 10 ? (lossSeen_.erase(it->first), lossAvg_.erase(it)) : std::next(it);
}

void Ui::Dongles() {
  Title(TR("Dongles"), lh::ui::Icon::Dongle);
  const State& s = client_.Current();
  if (s.receivers.empty()) { ImGui::TextDisabled(TR("No dongles")); return; }
  const float em = ImGui::GetFontSize();
  auto deviceName = [&](const std::string& serial) {
    for (const auto& d : s.devices) if (d.serial == serial) return DeviceName(d) + "  " + Short(serial);
    return serial;
  };
  auto pairButton = [&](const Receiver& r) {
    if (ImGui::SmallButton(TR("Pair"))) Send(json{{"cmd", "pair"}, {"receiver", r.serial}, {"seconds", 30}}.dump(), lh::i18n::Fmt(TR("Pairing on %s"), r.serial.c_str()));
    Tip(TR("Hold the device's power button until it blinks"));
  };
  ImGui::BeginChild("dongles", ImVec2(0, 0));

  const auto reps = Repeaters(s);
  if (!reps.empty()) {
    ImGui::SeparatorText(TR("Repeaters"));
    if (ImGui::BeginTable("repeaters", 4, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_PadOuterX)) {
      const float line = ImGui::GetTextLineHeight() + ImGui::GetStyle().ItemSpacing.x;   // the icon before the name
      ImGui::TableSetupColumn(TR("Repeater"), ImGuiTableColumnFlags_WidthFixed, line + ImGui::CalcTextSize(TR("PCA10059 00000000")).x + em);
      ImGui::TableSetupColumn(TR("For"), ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize(TR("for PCA10059 00000000")).x + em);
      ImGui::TableSetupColumn(TR("Status"), ImGuiTableColumnFlags_WidthStretch);
      ImGui::TableSetupColumn(TR("Signal"), ImGuiTableColumnFlags_WidthFixed, em * 2.5f);
      for (const auto& v : reps) { ImGui::PushID(v.key.c_str()); RepeaterLine(v); ImGui::PopID(); }
      ImGui::EndTable();
    }
    ImGui::Spacing();
  }

  // Doorman dongles: one card each with its devices. Repeaters plugged in here are shown above.
  std::map<std::string, std::vector<const Receiver*>> doorman;
  std::vector<const Receiver*> watchman;
  for (const auto& r : s.receivers) {
    if (r.slot >= 0) doorman[r.serial.substr(0, r.serial.rfind('/'))].push_back(&r);
    else watchman.push_back(&r);
  }
  // A NekoVR receiver's radios: one card for the whole receiver (by the hub they're on).
  if (now_ - hubsT_ > 5) {
    hubsT_ = now_;
    const bool fake = std::getenv("OPENHOUSE_OVERLAY_FAKE_RECEIVER") != nullptr;   // (testing: fake telemetry)
    int fakePort = 0;
    for (const auto& [dongle, slots] : doorman) {
      std::string hub;
      int port = lh::dfu::NekoVrHubPort(0x6767, 0x0727, dongle, &hub);
      const auto found = s.dongles.find(dongle);
      const int board = found == s.dongles.end() ? -1 : found->second.board;
      if (!port && fake && (board == 23 || board == 24)) hub = "fake", port = ++fakePort;
      hubs_[dongle] = {port ? hub : std::string(), port};
    }
  }
  std::map<std::string, std::vector<std::string>> receivers;   // hub -> its radios' dongles, by radio number
  for (const auto& [dongle, slots] : doorman)
    if (const auto h = hubs_.find(dongle); h != hubs_.end() && h->second.second) receivers[h->second.first].push_back(dongle);
  for (auto& [hub, radios] : receivers) {
    std::sort(radios.begin(), radios.end(), [&](const std::string& a, const std::string& b) { return hubs_[a].second < hubs_[b].second; });
    ReceiverCard(hub, radios, doorman);
  }
  for (auto& [dongle, slots] : doorman) {
    if (const auto h = hubs_.find(dongle); h != hubs_.end() && h->second.second) continue;   // in its receiver's card
    const auto found = s.dongles.find(dongle);
    const Dongle* info = found == s.dongles.end() ? nullptr : &found->second;
    const bool repeating = info && info->role == "repeater";
    std::sort(slots.begin(), slots.end(), [](auto* a, auto* b) { return a->slot < b->slot; });
    int paired = 0, linked = 0; double kbps = 0;
    const Receiver* empty = nullptr;
    for (auto* r : slots) {
      paired += r->paired; linked += r->linked; kbps += r->linked ? r->kBytesPerSec : 0;
      if (!r->paired && !empty) empty = r;
    }
    ImGui::PushID(dongle.c_str());
    char head[256];
    const std::string name = DongleName(info ? info->board : -1, dongle);
    if (repeating) std::snprintf(head, sizeof head, TR("%s   repeater###card"), name.c_str());
    else if (linked) std::snprintf(head, sizeof head, TR("%s   %d connected, %.1f kB/s###card"), name.c_str(), linked, kbps);
    else std::snprintf(head, sizeof head, TR("%s   none connected###card"), name.c_str());
    const bool open = ImGui::CollapsingHeader(head, ImGuiTreeNodeFlags_DefaultOpen);
    if (open && repeating) {
      // In use as a repeater (shown above too): how to have it back as a dongle.
      Dot(kInfo, em * 0.28f);
      if (info->autoRole) ImGui::TextColored(kInfo, TR("Working as a repeater. Turn on a paired device to use it as a dongle"));
      else ImGui::TextColored(kInfo, TR("Set up as a repeater."));
      if (info->autoRole && empty) {
        ImGui::PushID("empty");
        pairButton(*empty);
        ImGui::PopID();
      }
    } else if (open) {
      const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_PadOuterX;
      if (paired && ImGui::BeginTable("slots", 4, flags)) {
        ImGui::TableSetupColumn(TR("Device"), ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn(TR("Signal"), ImGuiTableColumnFlags_WidthFixed, em * 2.5f);
        ImGui::TableSetupColumn(TR("Loss"), ImGuiTableColumnFlags_WidthFixed, em * 3.5f);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, em * 3.2f);
        for (const Receiver* r : slots) {
          if (!r->paired) continue;
          ImGui::PushID(r->slot);
          ImGui::TableNextRow();
          ImGui::TableNextColumn();
          if (!r->linked) { Dot(kOff, em * 0.28f); ImGui::TextDisabled("%s", r->connected.empty() ? TR("Off") : deviceName(r->connected).c_str()); }
          else { Dot(kGood, em * 0.28f); ImGui::TextUnformatted(r->connected.empty() ? TR("Connecting") : deviceName(r->connected).c_str()); }
          if (r->linked && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) {
            auto tip = lh::i18n::Fmt(TR("Slot %d\n%d dBm at the dongle, %d at the device\n%.1f kB/s"),
                                    r->slot + 1, r->rssiDongle, r->rssiDevice, r->kBytesPerSec);
            if (r->drops >= 0.05) tip += lh::i18n::Fmt(TR("\n%.1f drops/s"), r->drops);
            if (r->viaRepeater >= 0.5)
              tip += lh::i18n::Fmt(TR("\n%.0f answers/s from a repeater (%.0f%%)"), r->viaRepeater, r->viaRepeaterShare);
            if (r->lossAlone >= 0) tip += lh::i18n::Fmt(TR("\nLoss without repeaters %.1f%%"), r->lossAlone);
            if (r->radio) tip += lh::i18n::Fmt(TR("\nRadio %08X%s"), r->radio, r->radioOld ? TR(", needs an update") : "");
            ImGui::SetTooltip("%s", tip.c_str());
          }
          ImGui::TableNextColumn();
          const int bars = r->linked ? SignalBars(*r) : -1;
          if (bars < 0) ImGui::TextDisabled("-"); else Bars(bars);
          ImGui::TableNextColumn();
          if (!r->linked || r->loss < 0) ImGui::TextDisabled("-");
          else ImGui::TextColored(LossColor(r->loss), "%.1f%%", r->loss);
          ImGui::TableNextColumn();
          if (!r->linked) pairButton(*r);   // (pairing again into a slot whose device is off)
          ImGui::PopID();
        }
        ImGui::EndTable();
      }
      if (empty) {
        ImGui::TextDisabled(TR("%d empty"), int(slots.size()) - paired);
        ImGui::SameLine();
        ImGui::PushID("empty");
        pairButton(*empty);
        ImGui::PopID();
      }
      if (const int fw = slots.front()->firmware; fw && slots.front()->firmwareOld) ImGui::TextColored(kWarn, TR("Firmware %04X, needs an update"), fw);
    }
    ImGui::PopID();
  }

  if (!watchman.empty()) {
    if (ImGui::CollapsingHeader(TR("Valve and HTC dongles"), ImGuiTreeNodeFlags_DefaultOpen)) {
      for (const Receiver* r : watchman) {
        ImGui::PushID(r->serial.c_str());
        ImGui::TextUnformatted(r->connected.empty() ? Short(r->serial).c_str() : deviceName(r->connected).c_str());
        ImGui::SameLine();
        pairButton(*r);
        ImGui::PopID();
      }
    }
  }
  ImGui::EndChild();
}

// A NekoVR receiver as one card: a strip of its radios, every device on it, and one Pair (on the radio with the
// fewest devices).
void Ui::ReceiverCard(const std::string& hub, const std::vector<std::string>& radios,
                      const std::map<std::string, std::vector<const Receiver*>>& doorman) {
  const State& s = client_.Current();
  const float em = ImGui::GetFontSize();
  auto deviceName = [&](const std::string& serial) {
    for (const auto& d : s.devices) if (d.serial == serial) return DeviceName(d) + "  " + Short(serial);
    return serial;
  };
  int linked = 0, paired = 0, total = 0;
  double kbps = 0;
  const Receiver* pairOn = nullptr;   // an empty slot on the radio with the fewest devices
  int pairOnCount = 1 << 30;
  bool old = false;
  for (const auto& dongle : radios) {
    int n = 0;
    const Receiver* empty = nullptr;
    for (const Receiver* r : doorman.at(dongle)) {
      total++;
      paired += r->paired; n += r->paired;
      linked += r->linked; kbps += r->linked ? r->kBytesPerSec : 0;
      if (!r->paired && !empty) empty = r;
      old |= r->firmwareOld;
    }
    if (empty && n < pairOnCount) pairOn = empty, pairOnCount = n;
  }
  ImGui::PushID(hub.c_str());
  char head[256];
  // Named after its radios' board: a Tundra receiver's build says so (stock-firmware radios don't show here).
  bool tundra = false;
  for (const auto& dongle : radios)
    if (const auto it = s.dongles.find(dongle); it != s.dongles.end()) tundra |= it->second.board == 25;
  const std::string name = tundra ? TR("Tundra Receiver") : TR("NekoVR Receiver");
  if (linked) std::snprintf(head, sizeof head, TR("%s   %d connected, %.1f kB/s###card"), name.c_str(), linked, kbps);
  else std::snprintf(head, sizeof head, TR("%s   none connected###card"), name.c_str());
  if (!ImGui::CollapsingHeader(head, ImGuiTreeNodeFlags_DefaultOpen)) { ImGui::PopID(); return; }
  // The radios: each a chip with its number and how many of its devices are on.
  const float pad = em * 0.35f;
  for (size_t k = 0; k < radios.size(); ++k) {
    int on = 0, has = 0;
    for (const Receiver* r : doorman.at(radios[k])) on += r->linked, has += r->paired;
    const int number = hubs_[radios[k]].second;
    const std::string text = lh::i18n::Fmt(TR("Radio %d"), number) + "  " + std::to_string(on) + "/" + std::to_string(has);
    const ImVec2 size(ImGui::CalcTextSize(text.c_str()).x + pad * 2 + em * 1.0f, ImGui::GetFrameHeight());
    if (k && ImGui::GetContentRegionAvail().x > size.x + ImGui::GetStyle().ItemSpacing.x + ImGui::GetItemRectMax().x - ImGui::GetCursorScreenPos().x)
      ImGui::SameLine();
    const ImVec2 at = ImGui::GetCursorScreenPos();
    ImGui::Dummy(size);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec4 c = on ? kGood : has ? kWarn : kOff;
    dl->AddRect(at, ImVec2(at.x + size.x, at.y + size.y), ImGui::GetColorU32(ImVec4(c.x, c.y, c.z, 0.6f)), em * 0.3f);
    dl->AddCircleFilled(ImVec2(at.x + pad + em * 0.3f, at.y + size.y / 2), em * 0.22f, ImGui::GetColorU32(c));
    dl->AddText(ImVec2(at.x + pad + em * 1.0f, at.y + (size.y - ImGui::GetTextLineHeight()) / 2), ImGui::GetColorU32(ImGuiCol_Text), text.c_str());
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) {
      const Receiver* first = doorman.at(radios[k]).front();
      ImGui::SetTooltip("%s", lh::i18n::Fmt(TR("%s\n%d of %d devices on\nFirmware %04X"), ShortDongle(radios[k]).c_str(), on, has, first->firmware).c_str());
    }
  }
  // Every device on the receiver.
  const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_PadOuterX;
  if (paired && ImGui::BeginTable("slots", 5, flags)) {
    const char* radioHead = TR("Radio");
    ImGui::TableSetupColumn(TR("Device"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn(radioHead, ImGuiTableColumnFlags_WidthFixed, std::max(ImGui::CalcTextSize(radioHead).x, ImGui::CalcTextSize("0").x) + em * 0.5f);
    ImGui::TableSetupColumn(TR("Signal"), ImGuiTableColumnFlags_WidthFixed, em * 2.5f);
    ImGui::TableSetupColumn(TR("Loss"), ImGuiTableColumnFlags_WidthFixed, em * 3.5f);
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, em * 3.2f);
    for (const auto& dongle : radios) {
      ImGui::PushID(dongle.c_str());
      for (const Receiver* r : doorman.at(dongle)) {
        if (!r->paired) continue;
        ImGui::PushID(r->slot);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        if (!r->linked) { Dot(kOff, em * 0.28f); ImGui::TextDisabled("%s", r->connected.empty() ? TR("Off") : deviceName(r->connected).c_str()); }
        else { Dot(kGood, em * 0.28f); ImGui::TextUnformatted(r->connected.empty() ? TR("Connecting") : deviceName(r->connected).c_str()); }
        if (r->linked && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
          ImGui::SetTooltip("%s", lh::i18n::Fmt(TR("Slot %d\n%d dBm at the dongle, %d at the device\n%.1f kB/s"), r->slot + 1, r->rssiDongle,
                                                r->rssiDevice, r->kBytesPerSec).c_str());
        ImGui::TableNextColumn();
        ImGui::TextDisabled("%d", hubs_[dongle].second);
        ImGui::TableNextColumn();
        const int bars = r->linked ? SignalBars(*r) : -1;
        if (bars < 0) ImGui::TextDisabled("-"); else Bars(bars);
        ImGui::TableNextColumn();
        if (!r->linked || r->loss < 0) ImGui::TextDisabled("-");
        else ImGui::TextColored(LossColor(r->loss), "%.1f%%", r->loss);
        ImGui::TableNextColumn();
        if (!r->linked && ImGui::SmallButton(TR("Pair")))
          Send(json{{"cmd", "pair"}, {"receiver", r->serial}, {"seconds", 30}}.dump(), lh::i18n::Fmt(TR("Pairing on %s"), r->serial.c_str()));
        ImGui::PopID();
      }
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  ImGui::TextDisabled(TR("%d empty"), total - paired);
  if (pairOn) {
    ImGui::SameLine();
    if (ImGui::SmallButton(TR("Pair")))
      Send(json{{"cmd", "pair"}, {"receiver", pairOn->serial}, {"seconds", 30}}.dump(), tundra ? TR("Pairing on the Tundra Receiver") : TR("Pairing on the NekoVR Receiver"));
    Tip(TR("Hold the device's power button until it blinks"));
  }
  if (old) ImGui::TextColored(kWarn, "%s", TR("Firmware needs an update"));
  ImGui::PopID();
}

void Ui::Map() {
  Title(TR("Room map"), lh::ui::Icon::Map);
  const State& s = client_.Current();
  const json st = Settings(s);
  const float bar = ImGui::GetFrameHeight() * 1.25f + ImGui::GetStyle().ItemSpacing.y;
  ImGui::BeginChild("map", ImVec2(0, -bar), ImGuiChildFlags_Borders);
  const json cal = st.value("calibration", json::object());
  const bool available = client_.Connected() && cal.value("available", false);
  viewer::DrawMap(s, cal.contains("floorY") ? std::optional(cal["floorY"].get<double>()) : std::nullopt, available);
  ImGui::EndChild();

  // Room learning: how many of the base stations seen are placed.
  int seen = 0, placed = 0;
  for (const auto& b : s.bases) { seen += b.seen; placed += b.seen && (b.origin || b.learned); }
  const float buttonWidth = ImGui::GetFontSize() * 12;
  const bool level = client_.Connected() && cal.value("level", false);
  const int buttons = level ? 2 : 1;
  const float progressWidth = ImGui::GetContentRegionAvail().x - buttons * (buttonWidth + ImGui::GetStyle().ItemSpacing.x);
  char text[256];
  if (!client_.Connected()) std::snprintf(text, sizeof text, TR("Not connected"));
  else if (seen == 0) std::snprintf(text, sizeof text, TR("No base stations seen"));
  else std::snprintf(text, sizeof text, TR("%s: %d / %d base stations placed"), s.room.settled ? TR("Ready") : TR("Learning"), placed, seen);
  const ImVec4 color = client_.Connected() && seen && s.room.settled ? kGood : kWarn;
  ImGui::PushStyleColor(ImGuiCol_PlotHistogram, color);
  ImGui::ProgressBar(seen ? float(placed) / float(seen) : 0.f, ImVec2(progressWidth, ImGui::GetFrameHeight() * 1.25f), text);
  ImGui::PopStyleColor();
  ImGui::SameLine();

  if (level) {
    // Until the room settles its level can be off by a lot, and the whole view would tilt to it at once.
    ImGui::BeginDisabled(!s.room.settled);
    if (BigButton(TR("Level the view"), buttonWidth))
      Send(R"({"cmd":"level"})", TR("Level the view"));
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
      ImGui::SetTooltip("%s", s.room.settled ? TR("Turns SteamVR's room to the level openhouse measures from gravity") : TR("The room isn't ready yet"));
    ImGui::SameLine();
  }
  const bool steamvr = st.value("steamvr", false);
  ImGui::BeginDisabled(!available || floorAt_ > 0);
  if (BigButton(TR("Calibrate floor"), buttonWidth)) {
    floorAt_ = now_ + 7;
    ImGui::OpenPopup(TR("Calibrate floor"));
  }
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) && !available) {
    if (steamvr) ImGui::SetTooltip(TR("Use SteamVR's Room Setup instead"));
    else if (client_.Connected()) ImGui::SetTooltip(TR("The room isn't ready yet"));
  }
  FloorCalibration();
}

void Ui::FloorCalibration() {
  if (floorAt_ <= 0) return;
  if (!ImGui::IsPopupOpen(TR("Calibrate floor"))) ImGui::OpenPopup(TR("Calibrate floor"));
  if (ImGui::BeginPopupModal(TR("Calibrate floor"), nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove)) {
    const int left = std::max(0, int(std::ceil(floorAt_ - now_)));
    ImGui::TextUnformatted(TR("Put your controllers on the floor"));
    ImGui::PushFont(nullptr, lh::ui::kLargeSize);
    ImGui::Text("%d", left);
    ImGui::PopFont();
    if (BigButton(TR("Cancel"), ImGui::GetFontSize() * 10)) {
      floorAt_ = 0;
      ImGui::CloseCurrentPopup();
    } else if (now_ >= floorAt_) {
      Send(R"({"cmd":"calibrate","action":"floorControllers"})", "Calibrate floor");
      floorAt_ = 0;
      ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
  }
}

void Ui::SettingsPage() {
  Title(TR("Settings"), lh::ui::Icon::Settings);
  if (!client_.Connected() || !client_.HaveState()) { ImGui::TextDisabled(TR("Not connected")); return; }
  const json st = Settings(client_.Current());
  const bool steamvr = st.value("steamvr", false);
  auto set = [&](const char* key, const json& value, const std::string& what) {
    Send(json{{"cmd", "set"}, {"key", key}, {"value", value}}.dump(), what);
  };
  auto toggle = [&](const char* key, const char* label, const char* help = nullptr) {
    bool v = st.value(key, false);
    if (ImGui::Checkbox(label, &v)) set(key, v, label);
    if (help) Tip(help);
  };
  auto slider = [&](const char* key, const char* label, const char* help, float min = 0, float max = 150,
                    const char* format = nullptr, float fallback = 60, float step = 5) {
    static std::map<std::string, float> editing;
    float v = editing.count(key) ? editing[key] : st.value(key, fallback);
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 20);
    if (ImGui::SliderFloat(label, &v, min, max, format ? format : TR("%.0f ms"))) editing[key] = std::round(v / step) * step;
    Tip(help);
    if (ImGui::IsItemDeactivatedAfterEdit()) { set(key, editing[key], label); editing.erase(key); }
  };
  ImGui::SeparatorText(TR("Output"));
  slider("positionSmoothingMs", TR("Position smoothing"), TR("Higher is steadier, lower reacts faster"));
  slider("rotationSmoothingMs", TR("Rotation smoothing"), TR("Higher is steadier, lower reacts faster"));
  toggle("predictWithAcceleration", TR("Acceleration prediction"), TR("Less lag on fast moves"));
  ImGui::BeginDisabled(!steamvr);  // only SteamVR hides a lost device
  toggle("hideLostDevices", TR("Hide lost controllers and trackers"), TR("Off keeps them where they were last seen"));
  ImGui::BeginDisabled(!st.value("hideLostDevices", false));
  slider("lostGraceMs", TR("Hide after"), TR("Short dropouts don't make them blink out"), 0, 500, nullptr, 0);
  ImGui::EndDisabled();
  toggle("showRepeatersInSteamVR", TR("Show repeaters in SteamVR"), TR("Restart SteamVR after changing it"));
  ImGui::EndDisabled();
  ImGui::SeparatorText(TR("Index controllers"));
  toggle("experimentalIndexFingers", TR("Experimental Index finger tracking"), TR("Smoother fingers that spread apart"));
  ImGui::SeparatorText(TR("Mixed basestations (experimental)"));
  toggle("mixedLight", TR("Enabled"));
  ImGui::BeginDisabled(!st.value("mixedLight", false));
  ImGui::Indent();
  toggle("mixedLightControllers", TR("Controllers use both kinds"));
  toggle("mixedLightTrackers", TR("Trackers use both kinds"));
  toggle("mixedLightScout", TR("Headset times the 2.0 stations"), TR("Fewer blips"));
  toggle("mixedLightRotorReference", TR("Rotor reference"), TR("The headset measures the 2.0 rotor wobble for the other devices"));
  toggle("mixedLightPreferLh2", TR("1.0 as fallback only"), TR("Use 1.0 light only when 2.0 doesn't see a device well"));
  ImGui::Unindent();
  ImGui::EndDisabled();
  ImGui::SeparatorText(TR("Room"));
  ImGui::BeginDisabled(!steamvr);
  toggle("useSteamVRRooms", TR("Use SteamVR's rooms"), TR("Restart SteamVR after changing it"));
  ImGui::EndDisabled();
  ImGui::SeparatorText(TR("Updates"));
  toggle("ignoreUpdates", TR("Disable openhouse updates"));
}

void Ui::Debug() {
  Title(TR("Debug"), lh::ui::Icon::Debug);
  bool advanced = detail_ == viewer::Detail::Advanced;
  if (ImGui::Checkbox(NOTR("Advanced"), &advanced)) detail_ = advanced ? viewer::Detail::Advanced : viewer::Detail::Basic;
  ImGui::SameLine();
  ImGui::Checkbox(NOTR("Debug logs"), &logs_.Filter().debug);
  ImGui::SameLine();
  ImGui::Checkbox(NOTR("Hide multi"), &logs_.Filter().hideMulti);
  ImGui::SameLine();
  ImGui::Checkbox(NOTR("Hide 2.0"), &logs_.Filter().hideLh2);
  const State& s = client_.Current();
  const float top = ImGui::GetContentRegionAvail().y * 0.45f;
  ImGui::BeginChild("tables", ImVec2(0, top), ImGuiChildFlags_Borders);
  if (ImGui::CollapsingHeader(NOTR("Devices"), ImGuiTreeNodeFlags_DefaultOpen)) viewer::DrawDevices(s, detail_);
  if (ImGui::CollapsingHeader(NOTR("Base stations"), ImGuiTreeNodeFlags_DefaultOpen)) viewer::DrawBases(s, detail_);
  if (ImGui::CollapsingHeader(NOTR("Room"))) {
    ImGui::Text(NOTR("%s, epoch %llu, %s, %llu resets this session"), s.room.id.c_str(), s.room.epoch, s.room.settled ? NOTR("settled") : NOTR("settling"),
                s.room.resets);
  }
  if (ImGui::CollapsingHeader(NOTR("Settings (raw)"))) ImGui::TextWrapped("%s", Settings(s).dump(2).c_str());
  ImGui::EndChild();
  ImGui::SeparatorText(NOTR("Log"));
  logs_.Draw(client_);
}

void Ui::About() {
  Title(TR("About"), lh::ui::Icon::About);
  ImGui::SeparatorText(NOTR("openhouse"));
  ImGui::Text(TR("Version: v%s"), lh::kVersion);
  if (inVR_) lh::ui::LanguagePicker();   // no top bar in VR
  ImGui::Text(TR("Driver: %s"), client_.Connected() ? (client_.Version().empty() ? "?" : ("v" + client_.Version()).c_str()) : TR("Not connected"));
  ImGui::SeparatorText(TR("Updates"));
  if (update_.Disabled()) ImGui::TextDisabled(TR("Disabled (OPENHOUSE_NO_UPDATE_CHECK)"));
  else if (IgnoreUpdates()) ImGui::TextDisabled(TR("Off in Settings"));
  else if (update_.Busy()) ImGui::TextDisabled(TR("Checking..."));
  else if (update_.Done() && update_.Latest().empty()) ImGui::TextColored(kWarn, TR("Couldn't check"));
  else if (update_.Done() && update_.Newer()) ImGui::TextColored(kAccent, TR("Update available: %s"), update_.Latest().c_str());
  else if (update_.Done() && update_.Unknown()) ImGui::TextColored(kWarn, TR("Can't compare this build with %s"), update_.Latest().c_str());
  else if (update_.Done()) ImGui::TextColored(kGood, TR("Up to date"));
  if (!update_.Disabled() && !IgnoreUpdates()) {
    ImGui::BeginDisabled(update_.Busy());
    if (BigButton(TR("Check"))) update_.Start();
    ImGui::EndDisabled();
    ImGui::SameLine();
  }
  if (update_.Done() && update_.Unknown()) {
    if (BigButton(TR("Reinstall"))) update_.OpenLatestRelease();
    ImGui::SameLine();
  }
  if (BigButton(TR("Open GitHub Releases"))) UpdateCheck::OpenReleasesPage();
  if (!inVR_) {
    ImGui::Spacing();
    if (BigButton(TR("Quit"))) quit_ = true;
  }
}

// ---- Tracker estimation ----
// Covered trackers (and controllers) kept and moved with the body: the holdCovered and moveCovered settings, the
// body roles in tracker_roles.json (setBodyRole) and the height. One switch turns the main ones on.

namespace {
struct RoleChoice { const char* wire; const char* text; };
// The driver's names (covered_legs.hpp BodyRoleName): a wrong one is refused there.
std::vector<RoleChoice> RoleChoices() {
  return {{"chest", TR("Chest")},           {"waist", TR("Waist")},
          {"left elbow", TR("Left elbow")}, {"right elbow", TR("Right elbow")},
          {"left hand", TR("Left hand")},   {"right hand", TR("Right hand")},
          {"left knee", TR("Left knee")},   {"right knee", TR("Right knee")},
          {"left foot", TR("Left foot")},   {"right foot", TR("Right foot")}};
}
std::string RoleOf(const json& st, const std::string& serial) {
  const json set = st.value("trackerRoles", json::object());
  const auto it = set.find(serial);
  return it != set.end() && it->is_string() ? it->get<std::string>() : std::string();
}
const char* RoleText(const std::string& wire) {
  for (const auto& r : RoleChoices())
    if (wire == r.wire) return r.text;
  return TR("No role");
}
bool Live(const Device& d) { return d.connected && d.state != "disconnected"; }
double UnixNow() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }
// Roles and the body calibration from VRChat's own calibration (the driver reads its log).
bool FromVrchat(const json& st) { return st.value("vrchatCalibration", false); }
json VrchatStatus(const json& st) { return st.value("vrchat", json::object()); }
std::string Ago(double when) {
  const double s = UnixNow() - when;
  if (s < 60) return TR("just now");
  if (s < 3600) return lh::i18n::Fmt(TR("%.0f min ago"), s / 60);
  return lh::i18n::Fmt(TR("%.0f h ago"), s / 3600);
}
std::vector<const Device*> Trackers(const State& s) {
  std::vector<const Device*> out;
  for (const auto& d : s.devices)
    if (d.role == "tracker" && Live(d)) out.push_back(&d);
  return out;
}
std::string RoleOf(const json& st, const std::string& serial);
// From VRChat, only the trackers it gave a role.
std::vector<const Device*> ShownTrackers(const State& s, const json& st) {
  auto out = Trackers(s);
  if (FromVrchat(st)) out.erase(std::remove_if(out.begin(), out.end(), [&](const Device* d) { return RoleOf(st, d->serial).empty(); }), out.end());
  return out;
}
ImU32 Col(const ImVec4& c, float alpha = 1) { return ImGui::ColorConvertFloat4ToU32(ImVec4(c.x, c.y, c.z, c.w * alpha)); }
ImVec4 Mix(const ImVec4& a, const ImVec4& b, float t) {
  return ImVec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t);
}
const ImVec4 kBlue{0.43f, 0.66f, 1.00f, 1};
// A rounded panel with a little title, filling the width given (0: what's left).
void BeginPanel(const char* id, ImVec2 size) {
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(ImGui::GetFontSize() * 0.9f, ImGui::GetFontSize() * 0.7f));
  ImGui::BeginChild(id, size, ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding |
                                  (size.y == 0 ? ImGuiChildFlags_AutoResizeY : 0));
  ImGui::PopStyleVar();
}
void PanelTitle(const char* text) {
  ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.62f, 0.65f, 0.72f, 1));
  ImGui::TextUnformatted(text);
  ImGui::PopStyleColor();
  ImGui::Spacing();
}
}  // namespace

bool Ui::EstimationOn(const State& s) const {
  const json st = Settings(s);
  return st.value("holdCoveredTrackers", false) || st.value("holdCoveredControllers", false);
}

void Ui::SetEstimation(bool on) {
  const auto set = [&](const char* key, bool v) { Send(json{{"cmd", "set"}, {"key", key}, {"value", v}}.dump(), on ? TR("Tracker estimation on") : TR("Tracker estimation off")); };
  set("holdCoveredTrackers", on);
  set("moveCoveredBody", on);
  set("moveCoveredArms", on);
  if (!on) set("holdCoveredControllers", false);
}

// How much each tracker moves: its speed and turn rate, eased off over half a second, so the one you pick up
// lights up in the list.
void Ui::UpdateMotion(const State& s) {
  for (const auto& d : s.devices) {
    Motion& m = motion_[d.serial];
    if (m.t < 0) { m.q = d.q; m.t = now_; continue; }
    const double dt = now_ - m.t;
    if (dt < 0.1) continue;
    double dot = 0;
    for (int i = 0; i < 4; ++i) dot += m.q[i] * d.q[i];
    const double turn = 2 * std::acos(std::min(1.0, std::abs(dot))) / dt;  // rad/s
    const double speed = std::sqrt(d.v[0] * d.v[0] + d.v[1] * d.v[1] + d.v[2] * d.v[2]);
    const double now = Live(d) ? std::clamp(std::max(speed / 0.6, turn / 2.5), 0.0, 1.0) : 0;
    m.level = std::max(now, m.level * std::exp(-dt / 0.5));
    m.q = d.q;
    m.t = now_;
  }
}

void Ui::RoleCombo(const State& s, const Device& d, float width) {
  const json st = Settings(s);
  const std::string mine = RoleOf(st, d.serial);
  ImGui::SetNextItemWidth(width);
  ImGui::PushID(d.serial.c_str());
  const auto choose = [&](const std::string& role) {
    Send(json{{"cmd", "setBodyRole"}, {"serial", d.serial}, {"role", role}}.dump(), lh::i18n::Fmt(TR("Role of %s"), DeviceName(d).c_str()));
  };
  if (ImGui::BeginCombo("##role", RoleText(mine))) {
    if (ImGui::Selectable(TR("No role"), mine.empty())) choose("");
    for (const auto& r : RoleChoices()) {
      // a role another connected tracker has is greyed out
      const bool taken = std::any_of(s.devices.begin(), s.devices.end(), [&](const Device& o) {
        return o.serial != d.serial && Live(o) && RoleOf(st, o.serial) == r.wire;
      });
      if (ImGui::Selectable(r.text, mine == r.wire, taken ? ImGuiSelectableFlags_Disabled : 0)) choose(r.wire);
    }
    ImGui::EndCombo();
  }
  ImGui::PopID();
}

// One tracker: a glow that follows how much it moves, its name, what it's doing and its role.
bool Ui::TrackerRow(const State& s, const Device& d, float width) {
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), h = std::max(ImGui::GetFrameHeight(), lh * 2) + fs * 0.7f;
  const float level = float(motion_[d.serial].level);
  const ImVec2 a = ImGui::GetCursorScreenPos(), b(a.x + width, a.y + h);
  const float r = fs * 0.45f;
  dl->AddRectFilled(a, b, Col(ImVec4(1, 1, 1, 0.035f)), r);
  if (level > 0.02f) {
    dl->AddRectFilled(a, b, Col(kBlue, 0.07f + 0.25f * level), r);
    dl->AddRect(a, b, Col(kBlue, 0.25f + 0.75f * level), r, 0, std::max(1.f, fs * 0.09f));
  }
  // the light: brighter the more it moves
  const ImVec2 lc(a.x + fs * 1.0f, a.y + h / 2);
  dl->AddCircleFilled(lc, fs * (0.5f + 0.35f * level), Col(kBlue, 0.12f + 0.3f * level), 24);
  dl->AddCircleFilled(lc, fs * 0.3f, Col(Mix(ImVec4(0.30f, 0.33f, 0.40f, 1), kBlue, level)), 20);
  const json st = Settings(s);
  const std::string role = RoleOf(st, d.serial);
  const float comboW = std::min(fs * 10.5f, width * 0.42f);
  const float tx = a.x + fs * 2.1f, ty = a.y + (h - lh * 2) / 2;
  dl->PushClipRect(a, ImVec2(b.x - comboW - fs, b.y), true);
  dl->AddText(ImVec2(tx, ty), Col(ImVec4(0.93f, 0.94f, 0.97f, 1)), DeviceName(d).c_str());
  const json unused = st.value("bodyRoles", json::object());
  std::string sub = d.serial;
  ImVec4 subCol(0.58f, 0.61f, 0.68f, 1);
  if (const auto u = unused.find(d.serial); u != unused.end() && u->is_object()) {
    sub = lh::i18n::Fmt(TR("Not used, %s has this role"), u->value(NOTR("unusedBy"), std::string()).c_str());
    subCol = kWarn;
  } else if (d.holdLeft > 0) {
    sub = TR("Covered, estimated");
    subCol = kWarn;
  } else if (level > 0.15f) {
    subCol = Mix(subCol, kBlue, std::min(1.f, level * 1.5f));
  }
  dl->AddText(ImVec2(tx, ty + lh), Col(subCol), sub.c_str());
  dl->PopClipRect();
  ImGui::PushID(d.serial.c_str());
  ImGui::InvisibleButton("##row", ImVec2(width - comboW - fs * 0.6f, h));
  const bool hovered = ImGui::IsItemHovered();
  ImGui::PopID();
  ImGui::SameLine(0, 0);
  ImGui::SetCursorScreenPos(ImVec2(b.x - comboW - fs * 0.5f, a.y + (h - ImGui::GetFrameHeight()) / 2));
  if (FromVrchat(st)) {
    // set by VRChat: shown, not picked
    const char* text = RoleText(role);
    ImGui::SetCursorScreenPos(ImVec2(b.x - fs * 0.5f - ImGui::CalcTextSize(text).x, a.y + (h - lh) / 2));
    ImGui::TextColored(kGood, "%s", text);
  } else {
    RoleCombo(s, d, comboW);
  }
  const bool comboHovered = ImGui::IsItemHovered();
  ImGui::SetCursorScreenPos(ImVec2(a.x, b.y + fs * 0.35f));
  ImGui::Dummy(ImVec2(0, 0));
  (void)role;
  return hovered || comboHovered;
}

// A person from the front, a dot on each joint a tracker can go on: lit with a tracker on it, brighter as it moves.
void Ui::BodyFigure(const State& s, ImVec2 size) {
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 o = ImGui::GetCursorScreenPos();
  ImGui::Dummy(size);
  const float u = std::min(size.x / 1.5f, size.y / 2.1f);   // body units: 2.1 tall, 1.5 wide
  const ImVec2 c(o.x + size.x / 2, o.y + (size.y - 2.0f * u) / 2);
  const auto P = [&](float x, float y) { return ImVec2(c.x + x * u, c.y + y * u); };
  const json st = Settings(s);
  std::map<std::string, const Device*> on;   // role -> its tracker
  for (const Device* d : Trackers(s)) if (const std::string r = RoleOf(st, d->serial); !r.empty() && !on.count(r)) on[r] = d;
  const ImU32 bone = Col(ImVec4(0.35f, 0.38f, 0.46f, 1));
  const float th = std::max(1.5f, u * 0.035f);
  const ImVec2 head = P(0, 0.17f), neck = P(0, 0.36f), chest = P(0, 0.55f), waist = P(0, 0.95f);
  const ImVec2 sl = P(-0.27f, 0.42f), sr = P(0.27f, 0.42f), el = P(-0.42f, 0.72f), er = P(0.42f, 0.72f);
  const ImVec2 hl = P(-0.5f, 1.0f), hr = P(0.5f, 1.0f), pl = P(-0.15f, 1.02f), pr = P(0.15f, 1.02f);
  const ImVec2 kl = P(-0.19f, 1.45f), kr = P(0.19f, 1.45f), fl = P(-0.22f, 1.9f), fr = P(0.22f, 1.9f);
  for (const auto& [x, y] : std::initializer_list<std::pair<ImVec2, ImVec2>>{
           {neck, waist}, {sl, sr}, {sl, el}, {el, hl}, {sr, er}, {er, hr}, {pl, pr}, {waist, pl}, {waist, pr}, {pl, kl}, {kl, fl}, {pr, kr}, {kr, fr}})
    dl->AddLine(x, y, bone, th);
  // the head: the headset
  bool headset = false;
  for (const auto& d : s.devices) headset |= d.role == "hmd" && Live(d);
  const bool streamed = !headset && Settings(s).value("steamvr", false);
  dl->AddCircle(head, u * 0.13f, Col(headset ? kGood : streamed ? kBlue : ImVec4(0.45f, 0.48f, 0.55f, 1)), 32, th * 1.2f);
  struct Joint { const char* role; ImVec2 at; };
  // drawn mirrored: the person faces you, so their left is on your right
  const Joint joints[] = {{"chest", chest}, {"waist", waist}, {"left elbow", er}, {"right elbow", el}, {"left hand", hr},
                          {"right hand", hl}, {"left knee", kr}, {"right knee", kl}, {"left foot", fr}, {"right foot", fl}};
  const float jr = u * 0.055f;
  for (const auto& j : joints) {
    const auto it = on.find(j.role);
    if (it == on.end()) {
      dl->AddCircleFilled(j.at, jr, Col(ImVec4(0.09f, 0.10f, 0.13f, 1)), 20);
      dl->AddCircle(j.at, jr, Col(ImVec4(0.42f, 0.45f, 0.52f, 1)), 20, th * 0.8f);
      continue;
    }
    const float level = float(motion_[it->second->serial].level);
    const bool hovered = it->second->serial == hoveredTracker_;
    const ImVec4 col = it->second->holdLeft > 0 ? kWarn : Mix(kGood, kBlue, level);
    dl->AddCircleFilled(j.at, jr * (1.9f + 0.9f * level + (hovered ? 0.6f : 0)), Col(col, 0.16f + 0.25f * level + (hovered ? 0.2f : 0)), 24);
    dl->AddCircleFilled(j.at, jr * 1.15f, Col(col), 20);
  }
}

// What the feature can do right now with what's on: a line per part, and how much of it is ready.
void Ui::Readiness(const State& s) {
  const json st = Settings(s);
  std::set<std::string> roles;
  int withRole = 0;
  const auto trackers = Trackers(s);
  for (const Device* d : trackers) if (const std::string r = RoleOf(st, d->serial); !r.empty()) roles.insert(r), ++withRole;
  bool headset = false;
  for (const auto& d : s.devices) headset |= d.role == "hmd" && Live(d);
  headset |= Settings(s).value("hostHeadset", false);
  const bool steamvr = st.value("steamvr", false);
  struct Line { bool ok; bool warn; std::string text; };
  std::vector<Line> lines;
  lines.push_back({EstimationOn(s), false, EstimationOn(s) ? TR("Covered trackers are kept") : TR("Turned off")});
  if (trackers.empty()) lines.push_back({false, true, TR("No trackers connected")});
  else if (withRole == 0) lines.push_back({false, true, TR("No roles yet, trackers only stay in place")});
  // The waist is what the rest hangs from: with it, trackers left without a role (a headset's own) don't hold it up.
  else if (!roles.count("waist")) lines.push_back({false, true, TR("Waist assignment is pending")});
  else lines.push_back({true, false, lh::i18n::Fmt(TR("%d of %d trackers have a role"), withRole, int(trackers.size()))});
  if (headset) lines.push_back({true, false, TR("Headset found")});
  else if (steamvr) lines.push_back({true, false, TR("Using your streamed headset")});
  else lines.push_back({false, true, TR("No headset, the chest, waist and arms won't move")});
  if ((roles.count("left knee") || roles.count("right knee")) && !roles.count("waist"))
    lines.push_back({false, true, TR("Knees need a waist tracker to move")});
  if ((roles.count("left foot") || roles.count("right foot")) && !roles.count("waist") && !roles.count("left knee") && !roles.count("right knee"))
    lines.push_back({false, true, TR("Feet need a knee or waist tracker to move")});
  if (const json unused = st.value("bodyRoles", json::object()); unused.is_object() && !unused.empty())
    lines.push_back({false, true, TR("Two trackers share a role")});
  const json vr = VrchatStatus(st);
  if (FromVrchat(st)) {
    if (!vr.value("found", false)) lines.push_back({false, true, TR("VRChat's logs not found")});
    else if (vr.value("calibratedAt", 0.0) > 0)
      lines.push_back({true, false, lh::i18n::Fmt(TR("Calibrated in VRChat %s"), Ago(vr.value("calibratedAt", 0.0)).c_str())});
    else {
      lines.push_back({false, true, TR("Calibrate FBT in VRChat")});
      lines.push_back({false, true, TR("If you're having problems, check if IK Debug is enabled in Settings > Tracking & IK > IK Debug Logging")});
    }
  }
  const json cal = st.value("bodyCalibration", json::object());
  if (cal.contains("legs")) lines.push_back({true, false, TR("Legs measured")});
  else lines.push_back({false, true, TR("Stand up straight once to measure your legs")});
  const double cm = st.value("bodyHeightCm", 0.0);
  if (cm > 0)
    lines.push_back({true, false, st.value("bodyHeightSource", std::string()) == "VRChat" ? lh::i18n::Fmt(TR("Height %.0f cm from VRChat"), cm)
                                                                                         : lh::i18n::Fmt(TR("Height %.0f cm"), cm)});
  int ok = 0;
  for (const auto& l : lines) ok += l.ok;
  const float ready = lines.empty() ? 0 : float(ok) / float(lines.size());
  // a bar first: how ready it is
  const ImVec4 col = ready > 0.99f ? kGood : ready > 0.5f ? kBlue : kWarn;
  ImGui::PushStyleColor(ImGuiCol_PlotHistogram, col);
  ImGui::ProgressBar(ready, ImVec2(-1, ImGui::GetFontSize() * 0.55f), "");
  ImGui::PopStyleColor();
  ImGui::TextColored(col, "%s", ready > 0.99f ? TR("Ready") : ready > 0.5f ? TR("Almost ready") : TR("Not ready yet"));
  ImGui::Spacing();
  for (const auto& l : lines) {
    Dot(l.ok ? kGood : l.warn ? kWarn : kOff, ImGui::GetFontSize() * 0.28f);
    ImGui::PushTextWrapPos(0);
    ImGui::TextUnformatted(l.text.c_str());
    ImGui::PopTextWrapPos();
  }
}

void Ui::Estimation() {
  const float fs = ImGui::GetFontSize();
  const State& s = client_.Current();
  UpdateMotion(s);
  const bool connected = client_.Connected() && client_.HaveState();
  const bool on = connected && EstimationOn(s);
  const auto pill = [&](const char* label, const ImVec4& c, float w, float h) {
    ImGui::PushStyleColor(ImGuiCol_Button, c);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, Mix(c, ImVec4(1, 1, 1, 1), 0.12f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, Mix(c, ImVec4(0, 0, 0, 1), 0.15f));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, h / 2);
    const bool pressed = ImGui::Button(label, ImVec2(w, h));
    ImGui::PopStyleVar();
    ImGui::PopStyleColor(3);
    return pressed;
  };
  if (!on) {
    // Off: only the feature and a way to turn it on, in the middle of the page.
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float icon = fs * 5, h = ImGui::GetFrameHeight() * 1.4f;
    ImGui::PushFont(nullptr, lh::ui::kTitleSize);
    const char* title = TR("Tracker estimation");
    const float titleW = ImGui::CalcTextSize(title).x, titleH = ImGui::GetTextLineHeight();
    ImGui::PopFont();
    const char* sub = connected ? TR("Enable to get started") : TR("Not connected");
    const float total = icon + fs * 1.2f + titleH + fs * 0.4f + ImGui::GetTextLineHeight() + fs * 1.4f + h;
    const ImVec2 o = ImGui::GetCursorScreenPos();
    float y = o.y + std::max(0.f, (avail.y - total) / 2 - fs * 2);
    const float cx = o.x + avail.x / 2;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddCircleFilled(ImVec2(cx, y + icon / 2), icon * 0.62f, Col(kBlue, 0.10f), 48);
    lh::ui::DrawIcon(dl, lh::ui::Icon::Body, ImVec2(cx, y + icon / 2), icon * 0.75f, lh::ui::kAccent);
    y += icon + fs * 1.2f;
    ImGui::SetCursorScreenPos(ImVec2(cx - titleW / 2, y));
    ImGui::PushFont(nullptr, lh::ui::kTitleSize);
    ImGui::TextUnformatted(title);
    ImGui::PopFont();
    y += titleH + fs * 0.4f;
    ImGui::SetCursorScreenPos(ImVec2(cx - ImGui::CalcTextSize(sub).x / 2, y));
    ImGui::TextDisabled("%s", sub);
    y += ImGui::GetTextLineHeight() + fs * 1.4f;
    const char* label = TR("Enable");
    const float w = std::max(fs * 10, ImGui::CalcTextSize(label).x + fs * 3);
    ImGui::SetCursorScreenPos(ImVec2(cx - w / 2, y));
    ImGui::BeginDisabled(!connected);
    if (pill(label, ImVec4(0.16f, 0.45f, 0.28f, 1), w, h)) estimationIntro_ = true;
    ImGui::EndDisabled();
    EstimationIntro();
    EstimationSetup();
    return;
  }
  // On: the title, and Disable on the right of it
  const ImVec2 top = ImGui::GetCursorPos();
  Title(TR("Tracker estimation"), lh::ui::Icon::Body);
  const ImVec2 below = ImGui::GetCursorPos();
  {
    const char* label = TR("Disable");
    const float w = std::max(fs * 8, ImGui::CalcTextSize(label).x + fs * 3), h = ImGui::GetFrameHeight() * 1.3f;
    ImGui::SetCursorPos(ImVec2(ImGui::GetWindowContentRegionMax().x - w, top.y));
    if (pill(label, ImVec4(0.32f, 0.18f, 0.20f, 1), w, h)) SetEstimation(false);
    ImGui::SetCursorPos(below);
  }
  ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.62f, 0.65f, 0.72f, 1));
  ImGui::PushTextWrapPos(0);
  ImGui::TextUnformatted(TR("Keeps trackers that lose tracking, like under a blanket, and moves them with your body."));
  ImGui::PopTextWrapPos();
  ImGui::PopStyleColor();
  ImGui::Spacing();

  const float avail = ImGui::GetContentRegionAvail().x;
  const bool wide = avail > fs * 52;   // at 200 % the same window is half as wide in text, so it stacks
  const float gap = ImGui::GetStyle().ItemSpacing.x;
  const float left = wide ? avail * 0.56f : avail;
  const auto trackers = ShownTrackers(s, Settings(s));
  std::string hovered;

  ImGui::BeginGroup();
  BeginPanel("trackers", ImVec2(left, 0));
  PanelTitle(TR("TRACKERS"));
  if (trackers.empty())
    ImGui::TextDisabled("%s", FromVrchat(Settings(s)) ? TR("Waiting for VRChat calibration") : TR("Turn your trackers on to see them here"));
  else {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.58f, 0.61f, 0.68f, 1));
    ImGui::TextUnformatted(TR("Move a tracker to find it, it lights up here."));
    ImGui::PopStyleColor();
    ImGui::Spacing();
  }
  for (const Device* d : trackers)
    if (TrackerRow(s, *d, ImGui::GetContentRegionAvail().x)) hovered = d->serial;
  ImGui::EndChild();
  ImGui::EndGroup();
  hoveredTracker_ = hovered;

  if (wide) ImGui::SameLine(0, gap);
  ImGui::BeginGroup();
  const float right = wide ? avail - left - gap : avail;
  if (wide) {
    BeginPanel("body", ImVec2(right, 0));
    PanelTitle(TR("BODY"));
    BodyFigure(s, ImVec2(ImGui::GetContentRegionAvail().x, fs * 15));
    ImGui::Spacing();
    Readiness(s);
    ImGui::EndChild();
  } else {
    // stacked: the figure and the status side by side under the list
    BeginPanel("body", ImVec2(right, 0));
    PanelTitle(TR("BODY"));
    const float fw = std::min(fs * 11, right * 0.42f);
    BodyFigure(s, ImVec2(fw, fw * 1.4f));
    ImGui::SameLine(0, fs);
    ImGui::BeginGroup();
    Readiness(s);
    ImGui::EndGroup();
    ImGui::EndChild();
  }
  ImGui::EndGroup();

  // the details
  const json st = Settings(s);
  const auto set = [&](const char* key, const json& value, const std::string& what) {
    Send(json{{"cmd", "set"}, {"key", key}, {"value", value}}.dump(), what);
  };
  ImGui::Spacing();
  BeginPanel("options", ImVec2(avail, 0));
  PanelTitle(TR("OPTIONS"));
  const auto toggle = [&](const char* key, const char* label, const char* help) {
    bool v = st.value(key, false);
    if (ImGui::Checkbox(label, &v)) set(key, v, label);
    Tip(help);
  };
  static std::map<std::string, float> editing;
  const auto slider = [&](const char* key, const char* label, const char* help, float min, float max, const char* format, float fallback, float step) {
    ImGui::TextUnformatted(label);
    float v = editing.count(key) ? editing[key] : st.value(key, fallback);
    ImGui::SetNextItemWidth(-1);
    if (ImGui::SliderFloat((std::string("##") + key).c_str(), &v, min, max, format)) editing[key] = std::round(v / step) * step;
    Tip(help);
    if (ImGui::IsItemDeactivatedAfterEdit()) { set(key, editing[key], label); editing.erase(key); }
  };
  if (ImGui::BeginTable("options", wide ? 2 : 1, ImGuiTableFlags_SizingStretchSame)) {
    ImGui::TableNextColumn();
    toggle("moveCoveredBody", TR("Move covered body"), TR("A covered chest, waist, knee or foot moves with the joint above it"));
    toggle("vrchatCalibration", TR("Roles from VRChat"), TR("Roles, height and legs come from your FBT calibration in VRChat"));
    toggle("moveCoveredArms", TR("Move covered arms"), TR("A covered elbow, hand or controller moves with the joint above it"));
    toggle("holdCoveredControllers", TR("Keep covered controllers"), TR("Controllers are kept the same way"));
    ImGui::TableNextColumn();
    if (!wide) ImGui::Spacing();
    const json opts = Settings(s);
    if (FromVrchat(opts) && opts.value("bodyHeightSource", std::string()) == "VRChat")
      ImGui::Text("%s", lh::i18n::Fmt(TR("Height %.0f cm from VRChat"), opts.value("bodyHeightCm", 0.0)).c_str());
    else
      slider("bodyHeightCm", TR("Your height"), TR("Sizes your shoulders and arms. It's measured when you stand up straight in VR"),
           120, 220, TR("%.0f cm"), 175, 1);
    ImGui::EndTable();
  }
  ImGui::Spacing();
  if (ImGui::Button(TR("Run the setup again"))) {
    setupStep_ = 0;
    setupMode_ = -1;
    setupOpen_ = true;
  }
  ImGui::SameLine();
  if (ImGui::Button(TR("Measure my legs"))) Send(json{{"cmd", "calibrateBody"}}.dump(), TR("Stand up straight and still"));
  Tip(TR("Stand up straight and still for a moment"));
  ImGui::EndChild();
  EstimationIntro();
  EstimationSetup();
}

// The popup before turning it on: what it does and what to expect.
void Ui::EstimationIntro() {
  const char* id = NOTR("##estimation-intro");
  if (estimationIntro_) { ImGui::OpenPopup(id); estimationIntro_ = false; }
  const float fs = ImGui::GetFontSize();
  const ImVec2 vp = ImGui::GetMainViewport()->Size;
  ImGui::SetNextWindowSize(ImVec2(std::min(fs * 38, vp.x * 0.9f), 0));
  ImGui::SetNextWindowPos(ImVec2(vp.x / 2, vp.y / 2), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(fs * 1.4f, fs * 1.2f));
  if (ImGui::BeginPopupModal(id, nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
    Title(TR("Tracker estimation"), lh::ui::Icon::Body);
    ImGui::PushTextWrapPos(0);
    ImGui::TextUnformatted(TR("When a tracker loses tracking, like when you're under a blanket or lying on it, openhouse "
                              "keeps it where it was and keeps turning it with its IMU instead of losing it."));
    ImGui::Spacing();
    ImGui::TextUnformatted(TR("If you set your tracker roles, covered trackers also move with your body. A covered foot "
                              "follows your knee, a knee follows your waist and so on."));
    ImGui::Spacing();
    ImGui::SeparatorText(TR("What to expect"));
    for (const char* line : {TR("It's an estimate, so the longer a tracker is covered, the more it drifts"),
                             TR("Trackers are kept until they see the base stations again"),
                             TR("Your chest, waist and arms need a headset. A streamed headset only works on SteamVR"),
                             TR("Once light is back, the tracker slides back to where it really is")}) {
      Dot(kBlue, fs * 0.22f);
      ImGui::TextUnformatted(line);
    }
    ImGui::PopTextWrapPos();
    ImGui::Spacing();
    ImGui::Spacing();
    const float w = fs * 8, h = ImGui::GetFrameHeight() * 1.3f;
    ImGui::SetCursorPosX(ImGui::GetWindowContentRegionMax().x - w * 2 - ImGui::GetStyle().ItemSpacing.x);
    if (ImGui::Button(TR("Cancel"), ImVec2(w, h))) ImGui::CloseCurrentPopup();
    ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.45f, 0.28f, 1));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.21f, 0.55f, 0.35f, 1));
    if (ImGui::Button(TR("Enable"), ImVec2(w, h))) {
      SetEstimation(true);
      setupStep_ = 0;
      setupOpen_ = true;
      ImGui::CloseCurrentPopup();
    }
    ImGui::PopStyleColor(2);
    ImGui::EndPopup();
  }
  ImGui::PopStyleVar();
}

// The guided setup right after turning it on: roles, height, done.
void Ui::EstimationSetup() {
  const char* id = NOTR("##estimation-setup");
  const State& s = client_.Current();
  const json st = Settings(s);
  if (setupOpen_) {
    ImGui::OpenPopup(id);
    setupOpen_ = false;
    setupHeight_ = float(std::clamp(st.value("bodyHeightCm", 175.0), 120.0, 220.0));
  }
  const float fs = ImGui::GetFontSize();
  const ImVec2 vp = ImGui::GetMainViewport()->Size;
  ImGui::SetNextWindowSize(ImVec2(std::min(fs * 42, vp.x * 0.92f), std::min(fs * 32, vp.y * 0.9f)));
  ImGui::SetNextWindowPos(ImVec2(vp.x / 2, vp.y / 2), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(fs * 1.4f, fs * 1.2f));
  if (ImGui::BeginPopupModal(id, nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                             ImGuiWindowFlags_NoScrollbar)) {
    UpdateMotion(s);
    // From VRChat: how, VRChat's calibration, done. By hand: how, roles, height, legs, done.
    const int kSteps = setupMode_ == 1 ? 5 : 3;
    // which page a step is
    enum Page { kHow, kVrchat, kRoles, kHeight, kLegs, kDone };
    const Page page = setupStep_ == 0 ? kHow
                      : setupMode_ == 0 ? (setupStep_ == 1 ? kVrchat : kDone)
                      : setupStep_ == 1 ? kRoles : setupStep_ == 2 ? kHeight : setupStep_ == 3 ? kLegs : kDone;
    // the steps as dots along the top
    {
      ImDrawList* dl = ImGui::GetWindowDrawList();
      const ImVec2 p = ImGui::GetCursorScreenPos();
      const float r = fs * 0.32f, step = fs * 1.6f;
      for (int i = 0; i < kSteps; ++i) {
        const ImVec2 c(p.x + r + step * float(i), p.y + r);
        if (i) dl->AddLine(ImVec2(c.x - step + r * 1.4f, c.y), ImVec2(c.x - r * 1.4f, c.y), Col(i <= setupStep_ ? kBlue : kOff, 0.6f), fs * 0.1f);
        if (i <= setupStep_) dl->AddCircleFilled(c, r, Col(kBlue), 16);
        else dl->AddCircle(c, r, Col(kOff), 16, fs * 0.1f);
      }
      ImGui::Dummy(ImVec2(step * kSteps, r * 2));
      ImGui::SameLine(0, fs);
      ImGui::TextDisabled("%s", lh::i18n::Fmt(TR("Step %d of %d"), setupStep_ + 1, kSteps).c_str());
    }
    ImGui::Spacing();
    const float footer = ImGui::GetFrameHeight() * 1.3f + ImGui::GetStyle().ItemSpacing.y * 3;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0, 0, 0, 0));
    ImGui::BeginChild("step", ImVec2(0, -footer), ImGuiChildFlags_None);
    const auto heading = [&](const char* title, const char* text) {
      ImGui::PushFont(nullptr, lh::ui::kTitleSize);
      ImGui::TextUnformatted(title);
      ImGui::PopFont();
      ImGui::PushTextWrapPos(0);
      if (text) ImGui::TextDisabled("%s", text);
      ImGui::PopTextWrapPos();
      ImGui::Spacing();
    };
    const json vr = VrchatStatus(st);
    const json cal = st.value("bodyCalibration", json::object());
    bool canGoOn = true;
    // a big choice, as the installer's tiles: title, a line under it, a tag in the corner
    const auto choice = [&](const char* title, const char* line, const char* tag, bool picked, ImVec4 tint, float w) {
      const ImVec2 a = ImGui::GetCursorScreenPos(), size(w, fs * 7);
      ImGui::PushID(title);
      const bool clicked = ImGui::InvisibleButton("##choice", size);
      const bool hovered = ImGui::IsItemHovered();
      ImGui::PopID();
      ImDrawList* dl = ImGui::GetWindowDrawList();
      const ImVec2 b(a.x + size.x, a.y + size.y);
      dl->AddRectFilled(a, b, Col(tint, picked ? 0.30f : hovered ? 0.20f : 0.10f), fs * 0.5f);
      dl->AddRect(a, b, Col(tint, picked || hovered ? 1.f : 0.5f), fs * 0.5f, 0, fs * (picked ? 0.14f : 0.08f));
      ImGui::PushFont(nullptr, lh::ui::kTitleSize);
      dl->AddText(ImVec2(a.x + fs, a.y + fs * 1.2f), Col(ImVec4(0.95f, 0.96f, 0.98f, 1)), title);
      ImGui::PopFont();
      dl->AddText(nullptr, 0, ImVec2(a.x + fs, a.y + fs * 3.4f), Col(ImVec4(0.70f, 0.73f, 0.80f, 1)), line, nullptr, w - fs * 2);
      if (tag) {
        const ImVec2 ts = ImGui::CalcTextSize(tag);
        const ImVec2 ta(b.x - ts.x - fs * 1.2f, a.y + fs * 0.5f);
        dl->AddRectFilled(ta, ImVec2(ta.x + ts.x + fs * 0.8f, ta.y + ts.y + fs * 0.3f), Col(tint, 0.85f), fs * 0.3f);
        dl->AddText(ImVec2(ta.x + fs * 0.4f, ta.y + fs * 0.15f), Col(ImVec4(0.05f, 0.06f, 0.08f, 1)), tag);
      }
      return clicked;
    };
    const auto pick = [&](int mode) {
      setupMode_ = mode;
      Send(json{{"cmd", "set"}, {"key", "vrchatCalibration"}, {"value", mode == 0}}.dump(), TR("Roles from VRChat"));
      setupStep_ = 1;
      setupWaitFrom_ = UnixNow();
    };
    if (page == kHow) {
      heading(TR("How should your body be set up?"), TR("Automatic takes your roles, height and legs from your FBT calibration in VRChat. Manual works anywhere."));
      const bool found = vr.value("found", false);
      const float w = (ImGui::GetContentRegionAvail().x - fs) / 2;
      if (choice(TR("Automatic"), TR("From VRChat"), found ? TR("Recommended") : nullptr, setupMode_ == 0, kGood, w)) pick(0);
      ImGui::SameLine(0, fs);
      if (choice(TR("Manual"), TR("Pick roles yourself"), nullptr, setupMode_ == 1, kBlue, w)) pick(1);
      ImGui::Spacing();
      ImGui::PushTextWrapPos(0);
      if (!found) ImGui::TextColored(kWarn, "%s", TR("VRChat's logs weren't found. Run VRChat once to use Automatic."));
      ImGui::TextColored(kBlue, "%s", TR("Automatic needs IK Debug Logging turned on in VRChat."));
      ImGui::TextDisabled("%s", TR("Settings > Tracking & IK > IK Debug Logging"));
      ImGui::PopTextWrapPos();
      canGoOn = setupMode_ >= 0;
    } else if (page == kVrchat) {
      const double at = vr.value("calibratedAt", 0.0);
      const bool got = at > 0 && at >= setupWaitFrom_ - 1;
      if (!vr.value("found", false)) {
        heading(TR("Looking for VRChat"), nullptr);
        ImGui::PushTextWrapPos(0);
        ImGui::TextColored(kWarn, "%s", TR("VRChat's logs weren't found. Start VRChat, then calibrate FBT."));
        ImGui::PopTextWrapPos();
        canGoOn = false;
      } else if (!got) {
        heading(TR("Calibrate FBT in VRChat"), TR("Stand up straight in the T-pose and confirm the calibration in VRChat."));
        const double waited = UnixNow() - setupWaitFrom_;
        const int dots = int(waited * 2) % 4;
        ImGui::TextColored(kBlue, "%s%s", TR("Waiting for VRChat"), std::string(size_t(dots), '.').c_str());
        ImGui::Spacing();
        ImGui::PushTextWrapPos(0);
        ImGui::TextColored(waited > 60 ? kWarn : kBlue, "%s", TR("If you're having problems, check if IK Debug is enabled."));
        ImGui::TextDisabled("%s", TR("Settings > Tracking & IK > IK Debug Logging"));
        ImGui::PopTextWrapPos();
        if (waited > 60) {
          ImGui::Spacing();
          ImGui::PushTextWrapPos(0);
          ImGui::TextColored(kWarn, "%s", TR("Nothing from VRChat yet. Turn on IK Debug Logging, restart VRChat, then calibrate again."));
          ImGui::PopTextWrapPos();
          if (ImGui::Button(TR("Wait again"))) setupWaitFrom_ = UnixNow();
          ImGui::SameLine();
          if (ImGui::Button(TR("Set up manually"))) pick(1);
        }
        canGoOn = false;
      } else {
        heading(TR("Got your calibration from VRChat"), nullptr);
        Dot(kGood, fs * 0.28f);
        ImGui::TextUnformatted(TR("VRChat's data is coming in"));
        const json roles = vr.value("roles", json::object());
        for (const Device* d : Trackers(s)) {
          const auto it = roles.find(d->serial);
          if (it == roles.end()) continue;
          Dot(kGood, fs * 0.28f);
          ImGui::Text("%s: %s", DeviceName(*d).c_str(), RoleText(it->get<std::string>()));
        }
        if (vr.value("eyeHeight", 0.0) > 0) {
          Dot(kGood, fs * 0.28f);
          ImGui::TextUnformatted(lh::i18n::Fmt(TR("Height %.0f cm from VRChat"), st.value("bodyHeightCm", 0.0)).c_str());
        }
        Dot(cal.contains("legs") ? kGood : kWarn, fs * 0.28f);
        ImGui::TextUnformatted(cal.contains("legs") ? TR("Legs measured") : TR("Legs not measured, stand still when you calibrate"));
      }
    } else if (page == kRoles) {
      heading(TR("Pick your tracker roles"), TR("Stand up straight and press Detect roles, or pick them yourself. Move a tracker to find it, it lights up in the list."));
      if (ImGui::Button(TR("Detect roles"))) Send(json{{"cmd", "detectRoles"}}.dump(), TR("Detect roles"));
      ImGui::Spacing();
      const auto trackers = Trackers(s);
      if (trackers.empty()) ImGui::TextColored(kWarn, "%s", TR("No trackers connected. Turn them on and they show up here."));
      for (const Device* d : trackers) TrackerRow(s, *d, ImGui::GetContentRegionAvail().x);
    } else if (page == kHeight) {
      heading(TR("How tall are you?"), TR("This sizes your body. It doesn't have to be exact."));
      ImGui::Spacing();
      ImGui::PushFont(nullptr, lh::ui::kTitleSize);
      ImGui::SetNextItemWidth(-1);
      ImGui::SliderFloat("##height", &setupHeight_, 120, 220, TR("%.0f cm"));
      ImGui::PopFont();
      setupHeight_ = std::round(setupHeight_);
      const float bw = fs * 3;
      if (ImGui::Button("-", ImVec2(bw, 0))) setupHeight_ = std::max(120.f, setupHeight_ - 1);
      ImGui::SameLine();
      if (ImGui::Button("+", ImVec2(bw, 0))) setupHeight_ = std::min(220.f, setupHeight_ + 1);
      if (const double measured = st.value("bodyHeightMeasuredCm", 0.0); measured > 0) {
        ImGui::SameLine(0, fs);
        if (ImGui::Button(lh::i18n::Fmt(TR("Use the measured %.0f cm"), measured).c_str())) setupHeight_ = float(measured);
      }
    } else if (page == kLegs) {
      heading(TR("Measure your legs"), TR("Stand up straight and still, then press Measure."));
      if (ImGui::Button(TR("Measure"), ImVec2(fs * 8, ImGui::GetFrameHeight() * 1.3f))) {
        setupWaitFrom_ = UnixNow();
        Send(json{{"cmd", "calibrateBody"}}.dump(), TR("Measure"));
      }
      ImGui::Spacing();
      if (cal.contains("legs") && cal.value("at", 0.0) >= setupWaitFrom_ - 1) {
        Dot(kGood, fs * 0.28f);
        ImGui::TextUnformatted(TR("Legs measured"));
      } else if (cal.contains("legs")) {
        Dot(kGood, fs * 0.28f);
        ImGui::TextUnformatted(TR("Measured before, you can measure again"));
      } else {
        Dot(kWarn, fs * 0.28f);
        ImGui::TextUnformatted(TR("Not measured yet"));
      }
    } else {
      heading(TR("You're all set"), TR("You can change all of this on the Tracker estimation page later."));
      const float fw = std::min(fs * 10, ImGui::GetContentRegionAvail().x * 0.4f);
      BodyFigure(s, ImVec2(fw, fw * 1.4f));
      ImGui::SameLine(0, fs);
      ImGui::BeginGroup();
      Readiness(s);
      ImGui::EndGroup();
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
    ImGui::Separator();
    ImGui::Spacing();
    const float w = fs * 7, h = ImGui::GetFrameHeight() * 1.3f;
    if (setupStep_ > 0) {
      if (ImGui::Button(TR("Back"), ImVec2(w, h))) --setupStep_;
    } else if (ImGui::Button(TR("Skip"), ImVec2(w, h))) {
      ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    ImGui::SetCursorPosX(ImGui::GetWindowContentRegionMax().x - w);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.36f, 0.62f, 1));
    ImGui::BeginDisabled(!canGoOn);
    if (ImGui::Button(setupStep_ + 1 < kSteps ? TR("Next") : TR("Done"), ImVec2(w, h))) {
      if (page == kHeight)
        Send(json{{"cmd", "set"}, {"key", "bodyHeightCm"}, {"value", std::lround(setupHeight_)}}.dump(), TR("Your height"));
      if (++setupStep_ >= kSteps) ImGui::CloseCurrentPopup();
      setupWaitFrom_ = UnixNow();
    }
    ImGui::EndDisabled();
    ImGui::PopStyleColor();
    ImGui::EndPopup();
  }
  ImGui::PopStyleVar();
}

}  // namespace openhouse::overlay

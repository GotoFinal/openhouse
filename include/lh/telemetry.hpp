// The driver's live telemetry: what openhouse-overlay shows and the commands it sends.
//
// The driver listens on 127.0.0.1 (never other hosts) and streams newline-delimited
// JSON to every client. On connect a client gets {"type":"hello"} and the recent log
// backlog; then {"type":"state"} about 20 times a second and {"type":"log"} for every
// message, at every level (the client decides what to show). The protocol only adds
// fields; clients ignore what they don't know.
//
//   hello  {"type":"hello","protocol":1,"name":"openhouse","host":"...","pid":N}
//   log    {"type":"log","t":S,"level":"DEBUG|INFO|WARN|ERR","serial":"...","text":"..."}
//   state  {"type":"state","t":S,
//           "room":{"id":"...","settled":B,"epoch":N,"settleSigma":M,"resets":N,
//                   "learned":N,"seen":N},
//           "bases":[{"serial","channel","mode","lh2","seen","placed","origin","locked",
//                     "observations","sigma","learned","status","p":[x,y,z],"q":[w,x,y,z],"faults"}],
//           "devices":[{"serial","role","model","connected","enabled","imuDisabled","holdCovered","battery","charging",
//                       "state","result","valid","p","q","v","primary","bases":[...],
//                       "coverage":[{"base","frames","sensors"}],"basesSeen":N,"holdLeft":S}],
//           "receivers":[{"serial","connected", Doorman slots: "firmware","firmwareOld" (the dongle's),
//                         "radio","radioOld" (the device's radio; Old: older than the driver's),
//                         "radioIncompatible" (too old to track with until updated),
//                         while its radio is being updated (or was): "update" ("waiting" for the device to be on,
//                         "sending", "checking", "restarting", "turnOn", "done", "failed"), "updateProgress" 0..1,
//                         "updateError"}],
//             a Doorman slot ("<dongle>/<slot>") also "slot","paired","linked","loss","drops","rssi":[dongle,device],
//             and on a main with repeaters in use "viaRepeater" (answers/s taken from a repeater),
//             "viaRepeaterShare" (% of its answers), "lossAlone" (% loss without the repeater; "loss" is with it)
//           "dongles":[{"serial","role":"main"|"repeater","netBase":"hex"}]  only Doorman Dongles whose
//             firmware has repeaters. main: "repeaterMask", "repeaters":[{"id","answering","lastAnswer" (s, -1 never),
//             "asksPerSec","answersPerSec"}] (one per id in use). repeater: "repeaterId","mainBase":"hex",
//             "main" (the main's serial when plugged in here, else ""),"following","mainRssi",
//             "heard":[{"slot","perSec","rssi"}] (the main's slots it hears)
//           "settings":{"positionSmoothingMs","rotationSmoothingMs","predictWithAcceleration",
//                       "hideLostDevices","mixedLight","mixedLight...","host","steamvr",
//                       "recording","recordingPath","reportBusy","report":{"count","path","error"},"steamRooms",
//                       "trackerNames":{"LHR-...":"..."},
//                       "trackerRoles":{"LHR-...":"left foot"} (tracker_roles.json, as set with setBodyRole),
//                       "bodyRoles":{"LHR-...":{"role":"left foot","unusedBy":"LHR-..."}} (only trackers whose
//                         role another connected tracker has)}}
//
// Clients may send commands, one JSON object per line (openhouse-overlay):
//   {"type":"command","id":N,"cmd":"set","key":"<SteamVR settings key>","value":V}
//   {"type":"command","id":N,"cmd":"record","on":B}       Record Session (off saves the report)
//   {"type":"command","id":N,"cmd":"saveRecent"}          the last minutes as a recording, with a report
//   {"type":"command","id":N,"cmd":"resetRoom","all":B}   (false: only the room in use)   {"cmd":"saveReport"}
//   {"type":"command","id":N,"cmd":"identify"|"powerOff","serial":"LHR-..."}
//   {"type":"command","id":N,"cmd":"enable","serial":"LHR-...","enabled":B}
//   {"type":"command","id":N,"cmd":"imu","serial":"LHR-...","enabled":B}   (false: optical-only tracking)
//   {"type":"command","id":N,"cmd":"holdCovered","serial":"LHR-...","enabled":B}   (false: lost when covered)
//   {"type":"command","id":N,"cmd":"setBodyRole","serial":"LHR-...","role":"left foot"}   (tracker_roles.json; "" clears)
//   {"type":"command","id":N,"cmd":"renameTracker","serial":"LHR-...","name":"..."}
//       Names are trimmed of spaces and limited to 63 UTF-8 bytes without ASCII control characters.
//       An empty name clears the alias for a known tracker.
//   {"type":"command","id":N,"cmd":"pair","receiver":"<dongle serial>","seconds":S}
//   {"type":"command","id":N,"cmd":"updateRadio","receiver":"<dongle serial>/<slot>"}   over the air, once it's on
//   {"type":"command","id":N,"cmd":"holdDongle","receiver":"<dongle serial>","seconds":S}   the driver lets go of
//       that dongle for S s (0: takes it back), so openhouse-updater has it to itself while writing its firmware
// and get {"type":"reply","id":N,"ok":B,"error":"..."} back. Under SteamVR "set" writes the
// settings page's value (kept); elsewhere it lasts for the session.
//
// Positions are metres in the driver's room frame; sigma metres (1-sigma, total). A base's
// "status" is "not seen", "not placed", "learning" or "learned" ("learned": good enough
// to track and align against; the room settles once every seen base is). "resets" bumps
// when the room is reset (SteamVR settings, or its file deleted while running).
#pragma once

#include <cstddef>

namespace lh::telemetry {

constexpr int kProtocolVersion = 1;
constexpr int kDefaultPort = 36840;
constexpr std::size_t kTrackerNameMaxBytes = 63;
// LH_TELEMETRY_PORT, else kDefaultPort; 0 turns the server off.
int PortFromEnvironment();

}  // namespace lh::telemetry

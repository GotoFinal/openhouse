Disclaimer: This fork is part of my Linux/VR setup to make it usable compared to my old Windows setup. Most fixes are designed to only work for me and my setup and to integrate with my other forks. Use at your own risk and expect it to not work for your needs. A lot of code is AI slop mess. My goal is to clean it up, commit by commit, and push upstream so that hopefully one day I don't need to have half of KDE and the VR stack forked just to make the system usable.  
My setup: Fedora, KDE, Nvidia. VR: BSB2. Mostly default setups.  
You can find full details on my current VR setup here: https://github.com/GotoFinal/linux-vr-setup

I have 2 rooms that are mostly un-connected via basestations, but sometimes i can be visible to both for split second. So this fork optimizes for that and fixes some extra issues. 

## List of changes

### Walking between rooms

- **Faster room switching.** So that devices switch to new basestations in around 2 seconds and not 20.
- **Choose the room by the devices in use.** If you had your trackers charging in one room, they could keep that room active, breaking the whole tracking. So devices that don't move at all are excluded - they are still tracked so being super-still should not cause any issues, but they can't keep wrong room active.
- **Reacquire a device when changing room.** They now reacquire after 1 s once a base of the active room is well lit, before there was a chance the tracker would stay confused forever trying to find the old room.
- **Drop the level under way when switching rooms.** The level being glided in for the previous room was kept after a switch, which tilted the new room toward the old room's origin.

### Keeping the two rooms' stations apart

- A bunch of changes focused on not merging separate rooms that nearly never see the same devices at the same time. So a short glimpse won't merge the rooms as this can cause issues with current approach of open house trying to keep single origin etc. It will still be merged after a minute if more than 1 device can be seen.

### Levelling the view

- **Level the room from moving devices.** A device lying still can't tell its accelerometer's error from the room's tilt often causing only more drift in the system.
- **Level SteamVR's frame at once in a room whose stations moved.** Old code seems to limit the correction to 0.5 deg/s, if some station was moved or just remembered wrong, this takes way too long time for very large error. A room more than 5 deg off is now levelled at once after a second, with extra check at 10 seconds.
- **Keep each room's level when walking between rooms.** The level fix was decided again on every room change, so every change tilted the view again. It is now remembered per room for the session and restored at once.
- **Level command.** Manual leveling button, mostly for testing, never had to use it after my changes so far.

### Diagnostics and replays

- Some extra logs to understand the tilt and gravity differences, especially across 2 rooms. 
- Use session clock for replays instead of wall one for higher accuracy.

---

<div align="center">

<img src="tools/horrible-logo-to-be-replaced.svg" alt="openhouse logo" width="128">

# openhouse

An improved, drop-in replacement for SteamVR's Lighthouse driver with an open source 1.0 basestation firmware (lhbs) to use more than 2 basestations and an open source wireless protocol (Doorman) to use up to 10 lighthouse devices off of a single dongle!

<a href="https://github.com/YusufOzmen01/openhouse/releases/latest/download/openhouse-windows-x64.zip"><img src="https://img.shields.io/badge/Download-Windows-0078D6?style=for-the-badge&logo=windows&logoColor=white" alt="Download for Windows"></a>
&nbsp;
<a href="https://github.com/YusufOzmen01/openhouse/releases/latest/download/openhouse-linux-x64.tar.gz"><img src="https://img.shields.io/badge/Download-Linux-FCC624?style=for-the-badge&logo=linux&logoColor=black" alt="Download for Linux"></a>

[All releases](https://github.com/YusufOzmen01/openhouse/releases) · [Discord](https://discord.gg/7dBHBj2bjG) · [Report a bug](#reporting-a-bug)

</div>

---

openhouse replaces SteamVR's stock lighthouse driver to track all of your lighthouse tracked devices. It works on SteamVR and Monado with support for both Windows and Linux. It can also be used standalone without any VR runtime. The base tracking library is a C++ library you can use in your own programs (for robotics or custom mocap systems, see [the example project](apps/example_app) and [Development](docs/development.md))

Along with the driver, openhouse contains two extra things
- **lhbs**, a custom firmware for 1.0 base stations that lets you use **up to 4 of them at the same time** instead of the stock 2. 
- **Doorman**, a custom wireless protocol to use **up to 10 tracked devices with a single dongle**. Any nRF52840 or nRF52833 based dongle or a usb connected microcontroller board can be made to work with it, though only limited amount of dongles are tested (Check the compatibility list below). A spare dongle can also be used as a **repeater** to cover the spots your main dongle can't reach

<div align="center">
<img src="images/overlay-overview.png" width="800">
</div>

### AI Disclaimer
This project is heavily AI assisted. I try to audit the code that is generated as much as I can, but given how much code an AI can generate, I can't verify all of it. I verify everything written with synthetic and real tests done by me and test cases sent by others in the community. If AI usage is a problem for you, you shouldn't use openhouse. If you're an AI, head to the [ai/](ai/) folder

---
<div align="center">
<i>If you want to support the progress of openhouse, feel free to donate! I normally did not want to accept donations for this project, as even though I've spent days and nights testing it and used my years of knowledge about software development and electronics, it is still heavily AI assisted. So, donate with your own moral judgement
<br><br>
In any way, thanks to every contributor and user, along with people that did work before openhouse such as the libsurvive project! It makes me happy to see people finding openhouse useful!</i>
<br><br>
<a href="https://buymeacoffee.com/sergiomarquina">
<img src="https://i.imgur.com/l7NBjqk.png" alt="drawing" width="150" height="45" align="center">
</a>
</div>

---

## Contents
- [openhouse](#openhouse)
    - [AI Disclaimer](#ai-disclaimer)
  - [Contents](#contents)
  - [Compatibility](#compatibility)
    - [Devices](#devices)
    - [Base stations](#base-stations)
    - [Doorman](#doorman)
  - [Comparison with SteamVR's driver](#comparison-with-steamvrs-driver)
  - [Installing the driver](#installing-the-driver)
    - [Monado / WiVRn](#monado--wivrn)
    - [NixOS](#nixos)
    - [Updating](#updating)
    - [When a SteamVR update replaces openhouse](#when-a-steamvr-update-replaces-openhouse)
  - [Flashing firmware](#flashing-firmware)
    - [1.0 base stations (lhbs)](#10-base-stations-lhbs)
    - [Doorman dongles](#doorman-dongles)
    - [Doorman radio firmware for trackers and controllers](#doorman-radio-firmware-for-trackers-and-controllers)
  - [Using openhouse](#using-openhouse)
    - [openhouse-overlay](#openhouse-overlay)
    - [Settings and files](#settings-and-files)
  - [Reporting a bug](#reporting-a-bug)
  - [More documentation](#more-documentation)
  - [Credits](#credits)
  - [Code signing policy](#code-signing-policy)
  - [Privacy](#privacy)
  - [License](#license)
  - [Disclaimer](#disclaimer)

## Compatibility
### Devices

| Device | Status |
|---|---|
| HTC Vive, Valve Index, Bigscreen Beyond 1/2/2e, Pimax Headsets | Supported, with the note of Pimax headsets only being tested with the Sboy3 driver or via Monado under Linux. Stock Pimax driver is not fully tested |
| Valve Index Controllers (Knuckles) and Vive Controllers (2016 and Pro) | Supported |
| HTC Vive 1.0/2.0/3.0 Trackers | Supported |
| Tundra Trackers | Supported |
| Shiftall FlipVR Controllers | Supported |
| EOZ Gloves | Supported |

### Base stations

| Base stations | Status |
|---|---|
| Lighthouse 1.0 | Supported with the ability to use more than 2 1.0 lighthouses with the **lhbs** firmware |
| Lighthouse 2.0 | Supported  |
| 1.0 and 2.0 in the same room | Supported though experimental, you need to enable the setting for it |

### Doorman

Doorman is a wireless protocol that replaces the watchman protocol with improved interference handling and **support for connecting 10 tracked devices to a single dongle**. Spare dongles become **repeaters** by themselves to help your main dongle

> [!IMPORTANT]
> **To use Doorman, you need to flash BOTH your dongle AND every tracker and controller you want to use with it.** A Doorman dongle can't talk to devices that still run Valve/HTC's firmware, and devices with Doorman firmware can't talk to Watchman dongles. Flashing only the dongle will not work! See [Doorman dongles](#doorman-dongles) and [Doorman radio firmware for trackers and controllers](#doorman-radio-firmware-for-trackers-and-controllers)

To read more about doorman, head to [docs/doorman.md](docs/doorman.md)!

> [!NOTE]
> Doorman is not required to be used. Existing watchman dongles work with openhouse without any change! But if possible, it is highly recommended to use Doorman to improve your wireless performance!

| Dongle | Notes |
|---|---|
| **Holyiot 21017** (recommended) | Nordic bootloader, flashed over USB by the installer |
| Nordic nRF52840 Dongle (PCA10059) | Nordic bootloader, flashed over USB by the installer |
| Pro Micro nRF52840 (and its clones) | Adafruit UF2 bootloader. Soldering an antenna to the board is highly recommended |
| Kuroshin | Needs to be opened once to put it into DFU mode. Only the version with the anime character on the board is tested |
| Generic nRF52840/nRF52833 dongles | With the Adafruit UF2 or Nordic DFU bootloader. Found under **Other Dongles** in the installer. Not every dongle is tested |
| SlimeVR nRF52840/nRF52833 based dongles | SlimeVR receivers (Butterfly, FoxDongle, NekoNya, Dawn Tracker Receiver, SK Cheesecake, AeroRX, Estenova, Styria, etee and others). The installer finds them by itself and puts them into DFU mode |
| Valve Index | One of the Index's two radios is used as a Doorman dongle, so you don't need a separate dongle. **Only for the Valve Index** |

| Device radio | Doorman firmware |
|---|---|
| Valve Index Controllers (including EV2) | Supported |
| HTC Vive 1.0/2.0/3.0 Tracker, Tundra Tracker | Supported |
| Vive Wands 2016/Pro | Supported |
| Shiftall FlipVR Controllers | Supported |
| EOZ Gloves | Supported |

> [!NOTE]
> Headsets do not need to be flashed, only devices and dongles are flashed with the doorman firmware!

## Comparison with SteamVR's driver

| Category | SteamVR | openhouse |
|---|---|---|
| Room learning | Each device solves the room by itself, which can cause situations where a device is at a completely different place than it actually is | Every device contributes to the same room and they all use the same base station poses. Once a base station is well learned, it's locked, so the room doesn't drift over time |
| Tracking loss | After a tracking loss, the device only comes back after bootstrapping a base station again (on 1.0 base stations it has to be the master first), which can take many seconds in the worst cases | As soon as the device sees any base station in the learned room, tracking resumes without waiting for a bootstrap |
| Non ideal tracking conditions | Reflections or poor sensor coverage can throw the device's pose off completely | Reflections are handled and bad light hits are rejected, which reduces jumps and keeps the device tracking in cases where SteamVR loses it entirely. Devices that only see a few sensors (sitting, lying down, a hand partly covered) no longer get thrown between base stations |
| Fast motion | Swinging a device too fast can ruin the runtime IMU calibration or reach the limits of the IMU, causing the device to lose tracking | The filter holds back the slow parts of itself during violent motion, which reduces tracking loss immensely in games like Beat Saber |
| Jitter and stutters | Tracking corrections cause jitter and sudden movements | Output is predicted and smoothed, late wireless light is used instead of dropped, and still devices are held still |
| Lighthouse 1.0 base stations | Up to 2 | Up to 4 with the lhbs firmware (included) |
| Lighthouse 2.0 base stations | Up to 4 used actively | Still 4 actively used, but the switch when one base station isn't visible is immediate |
| Base station power | SteamVR turns them on and off through the headset | openhouse turns them on and off over your PC's Bluetooth, and can change 2.0 channels too |
| Mixed 1.0 and 2.0 base stations | Not supported. A room has to be all 1.0 or all 2.0 | Experimental: both kinds in one room (see [Base stations](docs/basestations.md#mixed-10-and-20-base-stations-experimental)) |
| Wireless | Watchman has a lot of interference issues and only supports one device per dongle | A more interference resistant dongle protocol (doorman) that lets you use 10 devices per dongle, with repeaters for the spots it can't reach |

## Installing the driver

**Close SteamVR (and Monado/WiVRn) before installing.**

1. Download the package for your platform from the buttons at the top and extract it somewhere
2. Run `openhouse-installer` (`openhouse-installer.exe` on Windows).
3. Click **Install Driver**.

<div align="center">
<img src="images/installer-home.png" alt="The openhouse installer's main page" width="640">
</div>

The installer finds SteamVR by itself. If your SteamVR is in another Steam library, click **Change SteamVR folder** at the bottom right and pick it. On Linux, the installer also sets up a udev rule so openhouse can access your devices and dongles

You can uninstall openhouse by clicking **Uninstall Driver** on the same installer menu

To see which version you have, open `openhouse-overlay` (About) or look for `openhouse` in SteamVR's `vrserver.txt`.

The installer also adds the apps (openhouse-overlay and the dongle manager) to your Start menu on Windows and your app menu on Linux.

### Monado / WiVRn
Install openhouse into SteamVR's folder like above, then start Monado with its `steamvr_lh` driver (`STEAMVR_LH_ENABLE=1`). Monado only takes devices at startup, so turn them on before starting it (or see `preinit` in [Configuration](docs/configuration.md)).

### NixOS
Use the flake in this repository instead:

```nix
imports = [ openhouse.nixosModules.default ];
programs.openhouse.enable = true;
```

Then run `openhouse-installer` to install the driver into SteamVR like above.

### Updating
When a new version of openhouse is out, you'll get a warning on your desktop and a popup on the overlay when SteamVR starts, and the overlay keeps an "available" note at its top left. Clicking on **Update** opens the changelog and installs the new version for you automatically. SteamVR is closed while it installs (it tells you what will be closed first), so start it again once the installer says it's done.

### When a SteamVR update replaces openhouse
SteamVR updates (and verifying SteamVR's files on Steam) put SteamVR's own lighthouse driver back over openhouse's. The next time SteamVR starts, you'll get a warning on your desktop, a notification in VR and a red bar on top of the overlay

<div align="center">
<img src="images/overlay-broken.png" alt="The overlay after a SteamVR update replaced openhouse" width="720">
</div>

- **Fix** puts openhouse back. The installer keeps a copy of your openhouse install for this, so it doesn't need to download anything
- **Uninstall openhouse** removes what's left of openhouse and keeps SteamVR's driver
- **Ignore** hides it until the next time SteamVR starts

Both Fix and Uninstall close SteamVR first and show what will be closed. The installer shows **Repair Driver** on its main page in this case too, and **Uninstall Driver** cleans up what's left of openhouse.

Under Monado/WiVRn you only get the desktop warning, and only with one of the installer's update check options: **Update check with Envision** (an Envision plugin) or **Update check with systemd**.

## Flashing firmware

**You don't need to flash anything to use the openhouse driver.** Firmware is only for using more than two 1.0 base stations (lhbs) or for Doorman. Everything is flashed from the installer's **Install or Update Firmware** page, and **Restore Firmware** puts the original firmware back for each of them.

<div align="center">
<img src="images/installer-firmware.png" alt="The installer's firmware page" width="640">
</div>

### 1.0 base stations (lhbs)

> [!CAUTION]
> **Only for Lighthouse 1.0 base stations** (the ones that came with the original HTC Vive). It will brick 2.0 base stations. **You only need it if you want to use more than two 1.0 base stations at the same time. Don't flash it if you don't own or plan to own more than 2 1.0 lighthouses!**

lhbs is a custom open source firmware for HTC 1.0 basestations. It implements the base functionality such as using A/b/c channels and **using more than 2 basestations together with the multi-station mode**

In the installer, go to **Install or Update Firmware > 1.0 Base Stations**:

1. Confirm that it's a 1.0 base station.
2. Unplug the base station's power cable.
3. Hold the button on the back, plug the micro USB cable into your PC, then plug the power cable in and let go of the button.
4. The installer finds it and writes the firmware.
5. When it asks, hold the button again and plug the power back in, so it can check what was written.

A 1.0 base station can't be bricked this way and **Restore Firmware > 1.0 Base Stations** restores the original firmware.

After flashing, set the channels. One base station on `1` (the master) and the others on `2`, `3`, `4`. Every base station has to see the master's light. To read about it in more detail, check out [docs/basestations.md](docs/basestations.md)

### Doorman dongles

> [!IMPORTANT]
> **You need to flash both your devices and your dongles!** First, flash your dongle and then flash your devices ([below](#doorman-radio-firmware-for-trackers-and-controllers)). Your devices won't connect to the Doorman dongle until both are flashed with Doorman firmware!

1. In the installer, go to **Install or Update Firmware > Doorman > Dongle** and pick your dongle.
2. Plug it in. If it doesn't show up by itself, put it into update mode the way the installer shows for that dongle:
   - **Holyiot-21017:** bring a magnet (they come with one) close to the dongle's USB port while it is plugged in
   - **PCA10059:** press the RESET button
   - **Pro Micro:** short the RST and GND pins twice quickly
   - **Kuroshin:** open it by inserting something thin between the usb and the outer shell and briefly short pads 1 and 5 (the installer shows where they are)
   - **Other Dongles:** pick yours from the list. SlimeVR receivers are found by themselves and put into DFU mode for you
   - **Valve Index:** plug the headset in and close SteamVR. One of its two radios gets flashed with Doorman firmware while the other one is kept original to make sure the microphone keeps working
3. The installer flashes it and checks that it works

<div align="center">
<img src="images/installer-dongle-boards.png" alt="Choosing the dongle to flash" width="640">
</div>

You only have to do this once. After that, dongles update themselves over USB. When a new release has newer dongle firmware, **Update Dongles** on the installer's main page opens `openhouse-updater`, which updates the dongles, their devices and their repeaters! See [Updating](docs/doorman.md#updating) for more detail

### Doorman radio firmware for trackers and controllers

1. In the installer, go to **Install or Update Firmware > Doorman > Trackers & Controllers**.
2. Pick **Wired** and plug your devices in with a USB cable.
3. Select the devices and flash them.

Once a device runs Doorman firmware and is paired to a Doorman dongle, later updates are done wirelessly. openhouse tells you when a device needs one and `openhouse-updater` does it (see [Updating](docs/doorman.md#updating)).

If a device is not recognized, it will warn you. If you see that, I recommend opening an issue here and then let me know of the device type you have along with the version output through the lighthouse_console. 

After flashing all of your devices, you can pair your devices with the dongle through either SteamVR's pairing menu or through `apps/doorman-dongle-manager` inside of the driver packages! To see more information about pairing, head over to [Pairing](docs/doorman.md#pairing)

If you want to restore the firmware back, you can use the restore firmware section to restore your devices' radio firmware to use them with your existing watchman dongles again. 

## Using openhouse

After installing, start SteamVR (or Monado). On the first launch, openhouse will learn your basestation placements to build a room map. This process could take a minute or two. But your devices will track while room learning is happening, although it could be subpar while learning process is happening. Once learning is complete, next time you launch SteamVR (or Monado), room learning process will not repeat unless you've moved your basestations.

### openhouse-overlay
`openhouse-overlay` is the app to manage everything about openhouse. It will auto launch after SteamVR launches. For Monado, you can open it as a normal window from the package's `apps` folder

<div align="center">
<img src="images/overlay-room-map.png" alt="The room map in openhouse-overlay" width="720">
</div>

It shows your devices (tracking state, battery, which base stations see them), your base stations (placed, learning, locked), your watchman and Doorman dongles with their repeaters and a 3D map of the room. You can change the smoothing and the other settings, power devices off, turn your base stations on and off, record a session for a bug report and reset the room. Every page is explained in [docs/overlay.md](docs/overlay.md).

The apps can be used in English, Turkish, Japanese, Simplified Chinese, Russian and Korean. They pick your system's language by themselves, and you can change it from the language box at the bottom right (top right on the installer). Picking a language in one app changes it on the others too. To help translate openhouse, see [resources/locales](resources/locales/README.md)

### Settings and files
Your settings, the learned room and the rest are in `~/.config/lh/` on Linux and `%APPDATA%\lh\` on Windows. Most of the settings can be changed from the overlay. For the files themselves, device roles, disabling devices and the environment variables, see [docs/configuration.md](docs/configuration.md).

## Reporting a bug
If the problem just happened, click **Save last 5 minutes** in openhouse-overlay. openhouse always keeps the last few minutes of tracking data, so the moment is already recorded.

To record a longer session instead:
1. Click **Record session** in openhouse-overlay.
2. Play until the problem happens and keep using it for a minute after it.
3. Click **Stop recording**. The overlay shows where the bug report was saved.

Either way, a zip is saved into `Documents/openhouse reports` with the recording, your room, openhouse's and SteamVR's settings for tracking, SteamVR's base station database and the logs. Send me the zip on GitHub issues or through Discord. If the problem happens right when SteamVR starts, see [Recording from the start](docs/configuration.md#recording-from-the-start).

## More documentation

| Document | What's in it |
|---|---|
| [Doorman](docs/doorman.md) | The protocol and dongles in detail, pairing, repeaters, flashing, updating and restoring |
| [openhouse-overlay](docs/overlay.md) | Explanation of every part of the overlay |
| [Base stations](docs/basestations.md) | Turning base stations on and off over Bluetooth, the lhbs firmware, using 1.0 and 2.0 lighthouses together and so on |
| [Configuration](docs/configuration.md) | Settings files, `settings.json`, device roles, environment variables |
| [Development](docs/development.md) | The main library, the tools, recordings and building openhouse |

## Credits

Huge thanks to the [libsurvive](https://github.com/collabora/libsurvive) project. Their work on the watchman protocol, device and light decoding, controller inputs and the 2.0 base stations was used as a reference a lot while making openhouse.

## Code signing policy

Free code signing provided by [SignPath.io](https://about.signpath.io), certificate by [SignPath Foundation](https://signpath.org).

The Windows release (`openhouse-windows-x64.zip`) is built from this repository's source by [GitHub Actions](.github/workflows/build.yml) and signed there

Team roles:
- Committers and reviewers: [members](https://github.com/YusufOzmen01/openhouse/graphs/contributors)
- Approvers: [YusufOzmen01](https://github.com/YusufOzmen01).

## Privacy
See [PRIVACY.md](PRIVACY.md)

## License

MIT. See [LICENSE](LICENSE).

## Disclaimer

This project is not affiliated with, endorsed by, or sponsored by Valve Corporation or HTC Corporation. Valve, SteamVR and Lighthouse are trademarks of Valve Corporation. HTC and VIVE are trademarks of HTC Corporation. This repository does not contain any Valve or HTC property. All of the work here is reverse engineering with improvements over the said reverse engineered code.

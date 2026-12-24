# Building the firmware

## Option A: ExpressLRS Configurator (no coding tools needed)

1. Install **ExpressLRS Configurator** from the ExpressLRS GitHub releases page.
2. Get the source:
   - Easiest: in the Configurator choose **Git fork**, repository
     `tegots123/elrs-pn-servo`, branch `pn-servo`. No download needed.
   - From this GitHub repo: **Code → Download ZIP**, and unzip it.
   - Or from the patch: clone ExpressLRS, run `git checkout 16ad05f`, then
     `git apply patches/elrs-esc-pn-servo-v1.patch`.

   Put it in a path **without spaces**, for example `C:\elrs-hw`.
3. Open the Configurator:
   - **Firmware source:** **Local**, pointing at the folder that contains `src`
   - **Device category:** *RadioMaster 2.4 GHz* (or *HappyModel 2.4 GHz*, *BETAFPV 2.4 GHz*)
   - **Device:** *RadioMaster ER3C-i 2.4GHz PWM RX*, *HappyModel EPW6 2.4GHz PWM RX*
     or *BETAFPV P4 2.4G RX* (ESP32-C3)
   - **Flashing method:** WiFi (or UART with a USB-TTL adapter)
   - **Binding phrase:** the same one as your TX module
4. Click **Build** (or **Build & Flash**).
   - With **WiFi**, the Configurator builds `firmware.bin.gz`. Put the receiver in
     WiFi mode, join `ExpressLRS RX`, open `http://10.0.0.1`, and upload the file
     in the **Update** section.
5. Copy `src/lua/PN Servo.lua` and `src/lua/HW ESC.lua` to the radio SD card in `/SCRIPTS/TOOLS/`.

## Option B: VS Code + PlatformIO

1. Install VS Code and the PlatformIO extension.
2. Open the `src` folder.
3. In the PlatformIO tab, pick the environment
   **`Unified_ESP8285_2400_RX_via_WIFI`** (ER3C-i, EPW6) or
   **`Unified_ESP32C3_2400_RX_via_WIFI`** (BETAFPV P4/P6) → **Build**.
   The first ESP32-C3 build downloads the ESP32 toolchain (a few hundred MB).
4. Flash the output (`.pio/build/.../firmware.bin`) through the receiver's WiFi page.
   The receiver keeps its hardware layout and options, including the binding phrase.

## If something goes wrong

- **The receiver won't connect after flashing:** the binding phrase or the major
  version doesn't match the TX module. This fork is ELRS 4.x.
- **The receiver config looks reset:** check the version. hobbywing-esc v1.4 and older could do
  this when saving a backup. Use esc-pn-servo-v1 or later.
- **Going back to stock:** flash the official firmware for your receiver with the
  Configurator ("Released" source) over WiFi.
- **Crash reports:** the *Last Reset* line in the Lua folder, together with
  `firmware.elf` from the build folder, points to the exact line of code.

## Where the work lives in Git

- Branch `pn-servo`, based on ExpressLRS master commit `16ad05f` (includes the hobbywing-esc branch).

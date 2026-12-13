# ExpressLRS + PN Racing servo (and Hobbywing ESC) programming

A fork of [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) that programs a
**PN Racing programmable servo** from your radio, through the receiver, with no USB
programmer dongle. It also contains everything from
[elrs-hobbywing-esc](https://github.com/tegots123/elrs-hobbywing-esc), so the ESC and the servo of a Mini-Z-size
car can both be set up from the radio.

- **PN Servo** tool script on the radio: all servo settings on one screen.
- **PN Servo** folder in the normal ExpressLRS Lua script.
- Hobbywing ESC: HW ESC tool script, Lua folder and WiFi page `/hwesc`.
- Futaba SR output option.

> Not affiliated with PN Racing, Hobbywing or the ExpressLRS team. Use at your own
> risk. Keep a stock firmware file for your receiver.

How the PN protocol works is explained in
**[pn-servo-programmer](https://github.com/tegots123/pn-servo-programmer)**.

---

## What you need

| | Requirement |
|---|---|
| **Servo** | PN Racing programmable servo board **500804C V4**. Developed on ID `500833`, firmware V031201. |
| **Receiver** | ExpressLRS 2.4 GHz **PWM receiver with an ESP8285/ESP8266** (the code is ESP8266-only). Tested: **RadioMaster ER3C-i** (write-only, see below). Same firmware target: HappyModel EPW6, Matek R24-P6/R24-P, BETAFPV Micro PWM. Whether they can also *read* depends on their output pull-ups. |
| **Radio** | EdgeTX with an ExpressLRS **4.x** TX module (developed on a RadioMaster MT12) |

## ⚠️ The big limitation: reading depends on the receiver hardware

The PN servo answers through a **weak driver (~950 Ω)** against its own ~21 kΩ
pull-up. To hear it, the receiver's output must not hold the line high with a small
resistor.

The **ER3C-i has ~500 Ω pull-ups to 3.3 V on its servo outputs**. We measured
OUT1 540 Ω and OUT2 380 Ω to the 3.3 V rail. With those:

| | Result on the ER3C-i |
|---|---|
| Receiver → servo (write) | ✅ works: the servo hears it |
| Servo → receiver (read) | ❌ the servo's low only reaches 2.1–2.35 V, and the ESP reads it as high |

So on the ER3C-i the firmware runs in **write-only mode**:

- The receiver keeps the **last settings block it wrote** in its own flash. The first
  time, that's a built-in default block (see "Use with your own servo" below).
- You edit the settings on the radio and press Write. The servo gets the block,
  exactly like from the PN software.
- The screen says **"Sent (not verified)"**, because there's no read-back.
- If you change settings with the PN PC software later, the receiver won't
  know. Its values are only what *it* last wrote.

What it would take to read anyway, and how to check another receiver, is in
**[docs/HARDWARE_LIMITS.md](docs/HARDWARE_LIMITS.md)**.

The Hobbywing ESC isn't affected. Its reply driver is strong, so it reads and
writes fine on the same outputs.

## Use

1. Copy `src/lua/PN Servo.lua` (and `HW ESC.lua` if you want it) to the radio SD
   card in `/SCRIPTS/TOOLS/`.
2. **SYS → Tools → PN Servo** → set **Servo Output** to the output your servo is on.
3. Select **Program Mode**, then **power-cycle the car**. The servo output gets no
   pulses, so the servo stays still and listens for programming.
4. About 1.4 s after power-up, the receiver asks the servo for its settings:
   - a receiver that can read shows **Servo read OK** with the servo's real values;
   - a write-only receiver (ER3C-i) shows **No answer: saved values**.
5. Change the settings, then select **Write** and confirm. You can press Write right
   away; it doesn't wait for the read to finish.
6. Power-cycle (or **Exit Prog Mode**) to drive.

Settings: servo angle, neutral, PWM power, damping, sensitivity (Ultra High / High
/ Medium / Low), input mode (Normal / Futaba SR / Sanwa SSR), inversion, soft start,
signal-lost behaviour, overload protection on/off, and 3 overload levels (time +
power).

If you set the servo's input mode to **Futaba SR**, also turn **Futaba SR** on for
that output in *Output Mapping*, and the other way round.

### Tips
- Set the **throttle output's failsafe to "No Pulses"**. Every saved receiver
  setting briefly triggers failsafe, and a 1500 µs failsafe can twitch the car into
  reverse.
- Edit *Output Mapping* on the receiver's WiFi page (`http://10.0.0.1`). The radio
  Lua loads its field list once.
- Program Mode is shared with the Hobbywing ESC and lasts for one power-up.

## Use with your own servo (important for write-only receivers)

The built-in default block (`DEFAULT_BLOCK` in `src/lib/PnServo/devPnServo.cpp`) is
the block read from **the developer's 500833 servo**. It's in Futaba SR mode, angle
90, neutral −67, damping 120. On a write-only receiver, the first Write sends that
block with your edits applied.

Most bytes are plain settings, but some bytes in the block aren't decoded. If your
servo is a different model or version, read your own servo first and put its block
in `DEFAULT_BLOCK`:
- read it with the RP2040 programmer from
  [pn-servo-programmer](https://github.com/tegots123/pn-servo-programmer), using the `read` command; or
- use a receiver that can read.

The name block written after the settings (`ID_BLOCK`) also contains the model
ID `500833`. Change it to yours.

## How the firmware works

| Path | What it does |
|---|---|
| `src/lib/PnServo/PnServoProtocol.h` | Frames, checksum, the 59-byte settings map (`getSetting`/`setSetting`) |
| `src/lib/PnServo/PnServoWire.*` | 9600 8N2 on a PWM pin. **TX is open-drain** (pull low / release, `GPES`/`GPEC` on the ESP8266). The pin is held low between requests, with a 5 ms high preamble before each frame. **RX** uses a GPIO interrupt that only stores edge timestamps; `EdgeUart.h` decodes them into bytes later, so interrupts are never held off while receiving. |
| `src/lib/PnServo/devPnServo.*` | State machine: boot wait (1.4 s) → version poll → read block (retries every 300 ms, for up to 2.5 s) → idle. Write = settings block → 125 ms → name/date block → read-back (skipped if the servo never answered). Last-known block stored in the receiver's EEPROM at offset 880 (`PNB1` + 59 bytes + checksum). |
| `src/lib/rx-crsf/RXParameters.cpp` | The *PN Servo* Lua folder and the hidden **PN Raw** field: state, output, program mode and all 16 settings as one hex string, so the tool script loads in one request |
| `src/lua/PN Servo.lua` | Radio tool script. It finds *PN Raw* from the field count and edits fields by id. |
| `src/lib/CONFIG/config.*` | `RequestCommit()`: data written into the EEPROM buffer (PN block, ESC backup) is saved by ELRS's own safe commit, with the radio paused. A direct `Commit()` while the link is running corrupted the config and reset the output mapping. |
| `src/lib/HwEsc/…` | Hobbywing ESC programming (see elrs-hobbywing-esc) |

## Build your own firmware

See **[BUILD.md](BUILD.md)**. It's the same as the ESC fork: ExpressLRS Configurator
→ **Local** source → *RadioMaster ER3C-i 2.4GHz PWM RX* (or your ESP8285 PWM
receiver) → binding phrase → Build & Flash.

## Evidence

`evidence/` has the receiver-side captures and scope logs behind the limitation:
- `40–43_rx_*.sr`: the receiver reading the servo;
- `rx_scope.txt`, `rx_frame*.txt`: signal voltages with the ER3C-i on the line.

`docs/images/` has the annotated ER3C-i photos used to hunt the pull-up.

## Versions

| Tag | Changes |
|---|---|
| `esc-pn-servo-v1` | PN servo write (and read where the hardware allows), PN Servo tool script, safe config commit; includes Hobbywing ESC v1.4 features with the backup fix |

## Ideas / future work
- **Read through a different input:** wire the servo signal to an ESP pin without a
  pull-up, such as the ADC/VBAT pad. That's a hardware mod, about a 50 % chance.
- **Remove the ER3C-i output pull-up.** The part hasn't been identified yet.
- **Use the radio's serial port:** EdgeTX can give a Lua script the MT12's AUX serial
  port ("LUA" mode). With an open-drain-friendly cable (TX → 4.7 kΩ → signal, RX on
  signal), a radio script could talk to the servo directly. Untested.

## Licence

GPL-3.0, same as ExpressLRS. The original ExpressLRS README is in
`README.ExpressLRS.md`.

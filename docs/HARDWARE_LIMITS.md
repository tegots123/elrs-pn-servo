# Receiver hardware limits for PN servo reading

## What we measured on the RadioMaster ER3C-i

| Measurement | Value |
|---|---|
| Resistance from OUT1 signal to 3.3 V (receiver unpowered) | 540 Ω |
| Resistance from OUT2 signal to 3.3 V | 380 Ω |
| Receiver's own low level when sending | 0.22–0.34 V (the servo hears it fine) |
| Servo's reply low on OUT1 | 2.11 V |
| Servo's reply low on OUT2 | 2.35 V |
| ESP8285 "low" threshold | below ~0.8 V |

The servo's reply driver is about 950 Ω. Against ~500 Ω to 3.3 V, it can only divide
the line down to ~2.1 V, which the ESP8285 reads as high. Moving the servo to output 2
didn't help, because OUT2 has the same pull-up.

The pull-up wasn't found among the small parts near the ESP (continuity test from
OUT2 to each part). It may sit in a transistor stage (marked "T" on the board) on the
radio side of the PCB. Photos with the measuring points are in `images/`.

## Check any receiver in 2 minutes

Receiver **unpowered**, multimeter on **Ω**:

1. Red probe on a **3.3 V** point (the ESP's 3V3 pin or the regulator output).
2. Black probe on a **servo output signal pin**.

| Reading | What it means |
|---|---|
| open / several kΩ or more (≥ ~10 kΩ) | Should read the servo ✅ (10 kΩ was tested on the bench) |
| 1–5 kΩ | Borderline. The reply will be around 0.5–1.6 V. |
| a few hundred Ω (like the ER3C-i) | Write-only ❌ |

Some boards have a resistor in **series** with the output instead (signal → resistor →
pin). That's fine, as long as there's no strong resistor to 3.3 V.

## Other ESP8285 PWM receivers (all need measuring, none confirmed)

| Receiver | Input voltage | Notes |
|---|---|---|
| HappyModel EPW6 | 5–8.4 V | Same hardware family as the Matek R24-P6 |
| Matek R24-P6 | 4–9 V | 6 outputs |
| Matek R24-P | 4–9 V | 25 × 13 mm, 5 outputs |
| BETAFPV ELRS Micro PWM | 5–9 V | |

## ESP32-C3 receivers

| Receiver | PN servo | Notes |
|---|---|---|
| **BETAFPV P4** | ✅ **read + write** (tested) | Use CH3 or CH4. CH1/CH2 are GPIO18/19, the chip's USB pins; the firmware turns the USB pull-up off, but they're less certain. |
| BETAFPV P6 | untested | Same chip and firmware target as the P4 |

The P4's outputs don't load the line the way the ER3C-i's ~500 Ω pull-ups do, so
the servo's weak reply reaches a clean low.

## Ways to read on an ER3C-i anyway

1. **Remove the pull-up part.** It hasn't been identified yet. Removing it may affect
   that output's PWM edges into long servo cables, but should be harmless for a short
   servo lead.
2. **Second wire:** connect the servo signal through 1 kΩ to an ESP pin without a
   pull-up (for example the ADC/VBAT input pad), and listen there. This needs firmware
   changes. Experimental.
3. **Read once with the RP2040 programmer** (pn-servo-programmer repo), put that
   block in `DEFAULT_BLOCK`, and use the receiver write-only. That's the current
   approach.

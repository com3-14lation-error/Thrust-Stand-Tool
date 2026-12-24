# APD 120F3 telemetry variant (special case)

This variant is only for when the stand runs an **APD 120F3** ESC. For any other ESC, use the standard single-Mega wiring
(`../static_stand_single_mega_wiring.png`, Rev B, with the Mauch and Hobbywing sensors).

## What changes

| Standard (Rev B) | This variant |
|---|---|
| Mauch sensor for V and A | ESC telemetry: voltage (0.01 V), current (0.01 A), mAh |
| Hobbywing back-EMF RPM sensor | ESC telemetry: eRPM (RPM = eRPM ÷ pole pairs) |
| 1000–2000 µs PWM on D11 | **DShot300** on D11 |
| ESC S + G wires | ESC **T + S + G** wires (T → D19, Serial1 RX) |
| HX711 on D4 / D5 | HX711 on D22 / D24 (straight jumpers from the end header) |
| E18 on D3 | E18 on D20 (optional cross-check) |

## Version with an isolated ESC link

`static_stand_apd_isolated_wiring.png` / `.svg` (Rev D-APD) is the same stand plus a digital isolator between the Mega and
the ESC. **Proposed design: not yet built or tested.** It targets the false thrust caused by motor noise passing through
the motor body, stand, load cell, HX711 and Mega back to the ESC. The firmware and app stay the same.

| Part | Job |
|---|---|
| [WeAct Studio dual-channel isolator](https://robu.in/product/weact-studio-digital-isolators/) (robu.in R221333) | Carries S (to the ESC) and T (from the ESC) across the barrier |
| 5 V BEC | Powers the ESC side from the battery. Its input rating must be above the full pack voltage (50.4 V for 12S) |

| Side A (Mega) | Side B (ESC) |
|---|---|
| VDDA ← Mega 5V | VDDB ← BEC 5 V |
| VO1 → Mega D19 | VI1 ← ESC T |
| VI2 ← Mega D11 | VO2 → ESC S |
| GNDA – Mega GND | GNDB – BEC GND and ESC G |

- **Check the chip marking.** The module's listed specs match the Chipanalog CA-IS3721 / 3722, which reads 2.0 V as high
  even on a 5 V supply, so the ESC's 3.3 V T signal needs no regulator. With any other chip, check its datasheet first;
  it may need 3.3 V on VDDB (e.g. an AMS1117-3.3 module after the BEC).
- **Lost USB:** the module's outputs go high when the other side loses power. Without a propeller, unplug USB at low
  throttle and confirm the motor stops.
- ESC G and BEC GND go to the isolated ground only, never to Mega GND. Power the Mega from USB only: the BEC's 5 V must
  not reach the Mega, HX711 or E18.
- No suitable BEC? A B0505S-1W isolated converter fed from the Mega's 5 V can supply VDDB instead.
  Its output is unregulated, so check that it stays below 5.5 V.
- Insulating the motor mount is still the most direct fix. Use a G10 / FR4 plate and metal screws in insulating sleeves.
  The first drawing's "nylon screws" and "bond to spare GND" suggestions are superseded.
- Regenerate with `python build_apd_isolated_wiring.py`.

## Why DShot is required

The 120F3 sends its "Betaflight" (KISS-style) telemetry frame on the T pad only when a DShot frame asks for it (telemetry
bit set). Its other modes don't work for a stand:
- **PWM telemetry**: 1 Hz only.
- **RPM output**: RPM pulses only, no voltage or current.

## Telemetry frame

| Item | Value |
|---|---|
| Format | 10 bytes, 115200 8N1 |
| Fields | temperature, voltage, current, consumption, eRPM/100, CRC8 |
| Request rate | every ~10–20 ms |
| Reply time | about 1 ms each |

## Before relying on it
- **Current accuracy:** APD publishes no accuracy figure for the ESC's current sensing. Check it once against a clamp
  meter or the Mauch sensor.
- **Signal level:** T is 3.3 V logic. The Mega's input threshold is about 3.0 V, so it normally reads it. If frames fail
  CRC, shorten the T wire or add a level shifter.
- **Telemetry setting:** if the ESC was ever reconfigured, set Telemetry Type back to "DShot/Betaflight" (the default).
- **Firmware:** `Firmware/Static_Stand_Mega_APD_Telemetry` (DShot300 + telemetry, ID `STATIC_STAND_MEGA_APD_V1`).
  It sends the same lines as V17, so the current app works with it. In the app, the back-EMF RPM card shows the
  ESC's RPM, and V / A / W come from the ESC. Extra ESC data (temperature, mAh, link health) is in a new `TLM` line
  that the app does not show yet. The PWM firmware (V17) stays as it is.

Regenerate the drawing with `python build_apd_telemetry_wiring.py`.

Sources:
- [APD F-series manual](https://cdn.shopify.com/s/files/1/0412/2761/files/APD-F_Series-Manual-Rev1.pdf)
- [APD F-series configuration](https://docs.powerdrives.net/products/f_series/f-series-configuration.md)
- [APD F-series overview](https://docs.powerdrives.net/products/f_series)

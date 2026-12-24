# Pushpak Static Thrust Stand

PC program for the static thrust stand. It looks and works like the Pushpak dynamic-stand program.

One **Arduino Mega 2560** does everything, on one USB cable. Full wiring: `Hardware\Wiring\static_stand_single_mega_wiring.png` (Rev C).

| Part | Mega pins |
|---|---|
| ESC | Signal → D11, signal GND → power-header GND (twist S and G together) |
| HX711 (load cell on the HX711 only) | DT → D24, SCK → D22, VCC → end-header 5V, GND → top-header GND |
| E18-D80NK optical RPM sensor | Black → D20, brown → end-header 5V, blue → ICSP pin 6 (GND) |
| Hobbywing back-EMF RPM sensor | Signal → D2, + → ICSP pin 2 (5V), − → end-header GND |
| Mauch current / voltage sensor | Current → A0, voltage → A1, GND → power-header GND (5V → power-header 5V only if the sensor needs it) |

The ESC signal, HX711 and E18 signal pins are the same as in the APD 120F3 option below, so those wires stay put when you change ESC type. Any Mega GND or 5V pin works for the sensor supplies. (Firmware V17 used D4, D5 and D3 instead: upload V18.)

The Mega is powered by USB only. Keep a physical way to cut the ESC battery.

## Run

Start the program with **`App\Pushpak Static Thrust Stand.exe`**. No Python or installation needed.

| Folder | What it is |
|---|---|
| `App` | The program (`Pushpak Static Thrust Stand.exe`). Its logs are saved here too: `auto_logs`, `thrust_calibration_checks`, `pushpak_static_errors.log`. |
| `Software` | Python source and tests. |
| `Software\build_exe.bat`, `Software\packaging` | Rebuild `App\Pushpak Static Thrust Stand.exe` after changing the source. |
| `Backup\Two-Board App V16` | The earlier two-board program (Nano + Mega, V16 firmware) and its source, unchanged. Use it only with the two-board firmware. |
| `Hardware\Wiring` | Wiring diagram of the single-Mega stand. |
| `External Resources` | The other developer's earlier GUI and firmware (reference only). |

On the **Hardware** page, pick the Mega's COM port and press **CONNECT MEGA**. The program checks that the Mega runs the single-board firmware; it refuses the old two-board firmware and tells you so.

## Firmware

Upload with the Arduino IDE (no extra libraries needed), board **Arduino Mega or Mega 2560**:

| Sketch | Sends at start-up |
|---|---|
| `Firmware\Static_Stand_Mega_Combined\Static_Stand_Mega_Combined.ino` | `INFO,STATIC_STAND_MEGA_V18` |

`Firmware\Static_Stand_Nano` and `Firmware\Static_Stand_Mega` are the earlier two-board sketches (V16), kept for the backup program.

Close the program (or disconnect the port) before uploading: only one program can use a COM port.
Calibrate the load cell once on the Mega: the calibration stored in the old Nano does not carry over.

The serial protocol is described at the top of `Software\stand_protocol.py`, and the tests check that it matches the sketch.

How the firmware works:

* The Mega has no built-in ramps. Ramps, sweeps and target-thrust tests are played from the PC as `RUNPWM` commands.
* The Mega needs a heartbeat (`HB`). The program sends one every 250 ms while the Mega is reporting. The Mega stops the motor on its own after 1.5 s without one.
* No ESC pulses until you arm: the ESC beeps "no signal" until then. After STOP the Mega holds 1000 µs for 1 s, then stops the pulses again.
* Output is 1000–2000 µs, PWM frequency 50–400 Hz. Set a lower throttle ceiling under Edit limits if your stand or propeller needs one. There is no ESC throttle-range calibration.
* STOP (button or Space) sends `STOP`: 1000 µs, then disarm.
* Opening the port restarts the Mega, and it tares the load cell as it starts. Keep the stand unloaded while connecting.
* Speeds: optical (pulses/rev = propeller blades) and back-EMF (pulses/rev = motor pole pairs = magnets ÷ 2), set on the Motor setup page.
* Power: enter the voltage and current scales from the Mauch calibration sheet on the Calibration page, then ZERO CURRENT with no current flowing. Until then, power is not logged and the current limit cannot act.

### APD 120F3 option (DShot + ESC telemetry)

Use this only with an APD 120F3 ESC. Instead of the Mauch and Hobbywing sensors, the Mega reads voltage, current, mAh, eRPM and temperature straight from the ESC.

| Sketch | Sends at start-up | Wiring |
|---|---|---|
| `Firmware\Static_Stand_Mega_APD_Telemetry\Static_Stand_Mega_APD_Telemetry.ino` | `INFO,STATIC_STAND_MEGA_APD_V1` | `Hardware\Wiring\APD_120F3_Telemetry` |

To use it:

* **Choose the ESC type.** On the **Hardware** page, set **ESC type** to *APD 120F3 · DShot300 + ESC telemetry*. The program remembers the choice. You can change it only while the ESC is disarmed.
* **Match the firmware.** If the ESC type and the firmware on the Mega don't match, the program shows a banner and refuses to arm.
* **Signal.** The Mega drives the ESC with DShot300 (throttle keeps the 1000–2000 µs scale: 1000 = stop) and requests telemetry every 20 ms. PWM frequency has no effect.
* **Live test page.**
  * The second speed card shows the ESC speed (eRPM ÷ pole pairs).
  * The power card uses the ESC's voltage and current, with mAh used in its note.
  * An **ESC temperature** card takes the place of the raw load-cell card. It shows the live temperature, the peak since Clear, and the link state.
  * The **ESC temp** chart channel and the **ESC °C** column in captured points (and the points CSV) appear only in this mode.
* **Safety limits.** **Edit limits** has an extra **Max ESC temperature (°C)** setting (Off = no limit). While the motor runs, two telemetry readings in a row at or above it send STOP, like the current limit. The limit is not checked while there is no telemetry. It is kept but hidden when the ESC type is Other ESC.
* **Hardware page.** Shows the telemetry link health: frames received, bad CRC, missed replies.
* **Calibration page.** The **ESC current correction** card takes the place of the Mauch card. Hold a steady throttle, type the watt-meter current and press **Add reading**; repeat at three or more throttles from about 55 % up. The correction joins the readings with straight lines, so it matches the watt meter at each one. It starts with the watt-meter readings of 23 Dec 2026 (Run 3, 60 to 100 % throttle). **Reset to 0** removes the correction with one click; **Load Run 3** brings those readings back. It applies to current, power, g/W and the current limit from then on, and is remembered. Rows and points already recorded are not changed.
* **Before arming.** Voltage, current and ESC speed show `--` until you arm, because the ESC answers only DShot frames.
* **Current accuracy.** On this stand the ESC read 25 A when a watt meter showed 45 A, and about 0 A below roughly half throttle. While it reports less than 1 A with the motor running, current, power and g/W show `--`, and the current limit cannot act. The ESC's own mAh count is not corrected.
* **Watt-meter current in points.** Double-click a captured point to type its watt-meter current; its power and g/W follow. **Take from captured points** on the Calibration page turns those into correction readings. Use **Export** to save points you edited after an automated test.
* **Logs.** CSVs add `ESC_Temp(C)`, `ESC_Consumption(mAh)` and `ESC_Telemetry_Age_ms`, and name the second speed `RPM_ESC`. `Current(A)` is the corrected value; `Current_ESC_Raw(A)` is what the ESC sent.

## Pages

| Page | What it has |
|---|---|
| Live test | Throttle (Step/Ramp), live cards (thrust, both speeds, power, g/W), charts, safety limits (thrust, speed, current, ceiling), automated tests (Linear Ramp, Smooth Ramp, Step Sweep, Target Thrust), captured points |
| | Click the **Thrust** card to capture an operating point, the same as **+ Capture now**. The card's **Capture** switch turns this on or off (remembered); the **+ Capture now** button always works |
| | **Auto ▾** (auto capture, in the captured points card) opens its settings; it is off at every start and adds points by itself. The button reads **Auto: ON** while it runs, also with the settings hidden. **Timed**: one point every N seconds. **On change**: when the reading you choose (**Thrust**, **Speed**, or **Both** = either one) moves by the amount you set, it waits until the readings have been steady for the settle delay, then captures. Speed means the optical or the back-EMF sensor, whichever changes. It works with the ESC disarmed here and driven by a flight controller; those points have no PWM or throttle value. It pauses during automated tests |
| Thrust curves | Thrust vs PWM, speed vs PWM, thrust vs speed with a kT·n² fit, power vs PWM, efficiency vs thrust; overlay of a saved run |
| Hardware | The Mega's port, status of each sensor, log period, thrust smoothing, diagnostics, wiring |
| Motor setup | ESC ARM 10 s, reinitialize PWM, quick checks, PWM frequency, optical pulses/rev, motor pole pairs, report rate |
| Calibration | Tare, calibrate with a known mass, known-weight check (saved under `thrust_calibration_checks`), Mauch sensor scales and zero |
| Event log | Every message from the Mega and every command sent |

Automated tests save `auto_logs\auto_test_*.csv` (every row) and `*_points.csv` (one row per hold), both with voltage, current, power and g/W.

## Tests

```
cd Software
python -m unittest discover -s tests
```

`test_gui_simulation.py` drives the real window against a simulated Mega, so no hardware is needed.

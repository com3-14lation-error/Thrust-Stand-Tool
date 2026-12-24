# Pushpak Thrust Stand Tool — User Guide

Nov 25, 2026 · @Mansi

Follow steps 1–8 in order the first time; after that, a normal session is steps 3 and 5–8. The tool runs a brushless motor on the Pushpak stand from a Windows PC and logs thrust, torque, RPM, voltage, current and airspeed.

## Before you start

You need the stand wired to an Arduino Mega 2560, a Windows 10/11 PC with a free USB port, and the files in the `Resources` folder.

**Equipment**

- Arduino Mega 2560 with the Pushpak firmware, connected to the PC by USB
- Motor, ESC and battery on the stand; three HX711 load-cell amplifiers (thrust, torque left, torque right)
- Mauch current/voltage sensor read by an ADS1115 converter
- Optional: RPM pickup, DLVR airspeed sensor, GSV-8DS six-axis DAQ with its own USB cable
- A multimeter and known calibration masses (first setup only)

**Safety rules for every session**

- Remove the propeller for setup, calibration and any first test after a change.
- Keep people out of the propeller plane while the battery is connected.
- Know where STOP is: the red button top right, or the **Space** key on any page.
- The software stop is not a hardware cut-off. Keep a way to disconnect the battery within reach.
- The safety limits in the program are checked by the PC. If the USB link drops, the Arduino stops the motor by itself after about 3 s.

## Step 1 – Open the program

Double-click **Pushpak Thrust Stand.exe**; it needs no Python or setup.

1. Copy `Resources\dist\Pushpak Thrust Stand.exe` to a folder you can write to, such as Documents or the Desktop. Not Program Files: logs are saved next to the program.
2. Double-click it. The window opens in about 5 seconds.
3. The first time, Windows may show "Windows protected your PC". Click **More info**, then **Run anyway**. If your antivirus blocks it, allow the file.
4. Close the Arduino IDE Serial Monitor and GSVmulti before connecting: they hold the COM ports the program needs.

**Without the .exe** (for example on a PC where only the source folder is copied): double-click `00_ONE_CLICK_INSTALL_AND_RUN.bat` the first time. It needs internet, installs a private Python 3.11 and the libraries, then opens the program. Afterwards use `01_RUN_PUSHPAK_GUI.bat`. Logs then go into the `Resources` folder.

## The main window at a glance

The Live test page holds everything needed during a test; the screenshot below shows it with example values from a simulated run.

&#91;image: The Live test page in the dark theme, with example values from a simulated run\]

- **Sidebar (left):** the seven pages, connection status of the Arduino and six-axis DAQ, and the light/dark theme switch.
- **Top bar:** page title and session line, the **ESC** arm switch, **Export CSV** and the red **STOP** button (Space key).
- **Throttle card:** Step/Ramp mode, target PWM, the PWM actually sent (Output now), and **Apply**.
- **Reading cards:** thrust, speed, current, torque, voltage, electrical power, efficiency and airspeed.
- **Live channels:** charts of the last 10–60 s; **Safety limits** beside them.
- **Further down:** the Automated test card and the Captured operating points table.
- **Bottom line:** last status message, link state, log rate and the clock.

## Step 2 – Upload the Arduino firmware

Do this once on a new Arduino, and again whenever the firmware file changes. Saved calibration stays in the Arduino's memory (EEPROM) across uploads.

1. Install the Arduino IDE (version 2) if the PC does not have it.
2. Open `Resources\Pushpak_Motor_Test_Rig_Final_VoltageFix\Pushpak_Motor_Test_Rig_Final_VoltageFix.ino`.
3. Choose **Tools → Board → Arduino Mega 2560**, then the Mega's COM port under **Tools → Port**.
4. Click **Upload**. No extra libraries are needed.
5. Close the Serial Monitor if you opened it, so the program can use the port.

If the IDE reports a compile error, copy the error text and send it to whoever maintains the tool.

## Step 3 – Wire, power up and connect the Arduino

The firmware expects the connections below; check them with the battery disconnected.

| Signal | Arduino Mega pin |
| --- | --- |
| ESC signal | 11 (ESC ground to any GND) |
| RPM pickup | 2 |
| Thrust HX711 (DT / SCK) | 4 / 5 |
| Torque-left HX711 (DT / SCK) | 6 / 7 |
| Torque-right HX711 (DT / SCK) | 8 / 9 |
| ADS1115 (SDA / SCL), address 0x48 | 20 / 21 |
| Mauch current output | ADS1115 A0 |
| Mauch voltage output | ADS1115 A1 |
| DLVR airspeed sensor (optional), address 0x28 | 20 / 21 |

Do not connect the ESC's red (+5 V) wire to the Arduino. It can power the ESC from USB and stop it from arming.

1. Keep the stand unloaded and still: the Arduino zeroes (tares) the load cells every time it starts.
2. Plug the Arduino into the PC.
3. In the program, the yellow bar on the Live test page says **Arduino not connected**. Click **Connect COMx** if the port is right, or **Choose port** to pick it on the Hardware page.
4. On the Hardware page the defaults are right for this firmware: baud rate **115200**, log a row every **0.02 s** (50 rows per second).
5. Wait about 5 seconds while the Arduino restarts. Connected looks like: a green dot next to Arduino in the sidebar, **LINK: DATA OK** at the bottom, and live numbers on the reading cards.

## Step 4 – Calibrate

Do the full calibration on a new stand or after changing a sensor; repeat ZERO CURRENT at the start of every session because the current sensor drifts with temperature. All steps are on the **Calibration** page, with the ESC disarmed and the propeller off. Results are saved in the Arduino.

**Voltage and current**

1. **1. ZERO CURRENT** – make sure no current flows through the Mauch sensor (disconnect or isolate the load; an idle ESC can still draw current). Confirm the dialog. It takes up to 20 s; success reads "ZERO CURRENT: SUCCESS — saved in Arduino EEPROM" on the Motor setup page.
2. **2. CAL VOLTAGE** – measure the battery with a multimeter and type that exact reading (0.1–100 V). The Arduino waits 1.5 s and rejects an unsteady signal.
3. **2. CAL CURRENT** – pass a steady, known current through the sensor (a load and a trusted clamp meter or ammeter) and type it (0.05–500 A). Needs step 1 first.

**Load cells**

1. **1. TARE LOAD CELLS** with nothing on the stand.
2. Hang a known mass on ONE cell in its normal direction, click **2. CAL THRUST** (or **CAL TORQUE LEFT / RIGHT**), type the mass in grams and confirm. Keep the stand still for about 2 s while it averages.
3. Repeat for the other cells, taring before each.

**Torque**

1. On the **Motor setup** page, set **Torque arm length (cm)**: shaft centre to the torque load cells.
2. On the Calibration page leave **Torque combination** on **AUTO** and click **APPLY / SAVE TORQUE MODE**. Use R−L, L−R, R+L or −(R+L) only if a hand-applied torque reads with the wrong sign or cancels out.
3. Click **SHOW / REFRESH ALL** to see every stored factor under **Stored calibration**.

**Speed**

On the Motor setup page set **RPM pulses per revolution** to the motor's pole pairs (a 14-pole motor = 7) and click **Set**.

## Step 5 – Set the safety limits

Limits start switched off; set them once for your motor and battery and the program remembers them on this PC.

1. On the Live test page, find the **Safety limits** card and click **Edit limits**.
2. Enter values below your motor, ESC and battery ratings. A value of 0 switches that limit off.
3. Click **Save**. The card shows each reading against its limit; the bar turns amber above 80 % and red at the limit.

| Limit | Stops the motor when |
| --- | --- |
| Max current (A) | current is above it |
| Max electrical power (W) | voltage × current is above it |
| Max speed (rpm) | speed is above it |
| Pack cut-off voltage (V) | battery voltage falls below it |

A limit triggers only while the motor runs, after 0.1 s over the limit, so one noisy reading cannot stop a test. It then sends STOP and a red bar names the limit and the value.

## Step 6 – Arm the ESC and run the motor by hand

The throttle stays locked until the Arduino is connected and the ESC is armed; the line above **Apply** always says what is missing.

**Arm**

1. With the Arduino connected (it now sends the idle signal, 1000 µs), connect the ESC battery. The ESC plays its start-up and arming beeps.
2. Click the **ESC** switch in the top bar. It shows **Arming…** for about 5 s, then **Armed** in green.

**Run**

1. Choose **Ramp** (smooth move over the ramp time) or **Step** (jump straight to the target) at the top of the Throttle card. For Ramp, set **Ramp time (ms)**, 500–30 000, and the **Profile** (Linear or S-curve).
2. Set the target: drag the slider, use **−50 / −10 / +10 / +50**, type a value (1000–2000 µs), or press the **Left / Right** arrow keys (±10 µs).
3. Click **Apply** (or press **Enter**). Nothing moves until you apply.
4. Watch **Output now** (the PWM the Arduino actually sends) and the reading cards: thrust, speed, current, torque, voltage, electrical power, efficiency (grams of thrust per watt) and airspeed.
5. The **Live channels** chart shows the last 10, 30 or 60 s. Click the coloured buttons to show or hide channels; **Auto-scale** refits the vertical ranges.
6. Click **Idle** to return to 1000 µs. In Ramp mode the ESC disarms once idle is reached; arm again to continue.

**Stop**

Press **STOP** or the **Space** key on any page. The throttle ramps to idle and the ESC disarms. A red bar confirms it; click **Acknowledge** after checking the stand.

**Disarm** at idle by clicking the ESC switch again.

## Step 7 – Run an automated test

The Arduino runs the test on its own timing and the program captures one averaged operating point per step. Use the **Automated test** card at the bottom of the Live test page.

1. Pick the **Test type**:
   - **Step Sweep** – ramps to *From*, holds every step up to *To*, then returns to idle.
   - **Linear Ramp** or **Smooth Ramp** – ramps to *Target*, holds, then ramps back to idle.
2. Fill in the fields (the bar preview and the step count and duration update as you type):

| Field | Meaning | Range |
| --- | --- | --- |
| From (µs) | First step (Step Sweep) | 1000 to To |
| To / Target (µs) | Last step, or ramp target | up to 2000 |
| Step (µs) | Increase per step | 1–250 |
| Hold/step (s) | Time held at every step, including From and To | 0.1–60 |
| To start / Ramp up (s) | Ramp from idle to the first step or target | 0.5–30 |
| Extra top / Hold (s) | Extra hold at the top | 0–3600 |
| Return (s) | Ramp back to idle | 0.5–30 |
| Average (s) | Seconds at the end of each hold averaged into a captured point | any |

3. **Also record dynamic data** needs the six-axis DAQ. Without it, untick the box or the test will not start.
4. Arm the ESC, then click **Run test**. The test is blocked if voltage or current readings are invalid.
5. The status line follows the test ("approaching", "holding PWM 1350", "returning to 1000 PWM"). Stop at any time with **STOP** or **Space**.
6. Each finished hold adds a row to **Captured operating points**: PWM, RPM, thrust, torque, current, power and g/W. **+ Capture now** adds a row at any steady throttle; **Export** saves the table as CSV; **Clear** empties it.
7. When the test ends the CSV is saved automatically to `auto_logs\auto_test_<date>_<time>.csv` and the ESC is disarmed.

Starting a test clears the logged data shown so far. Export it first (Step 8) if you need it.

## Step 8 – Stop, disarm and save your data

Click **Export CSV** (top bar) to save every row logged this session to a file you choose; the program also writes several folders automatically, next to the .exe.

**End of session**

1. Return to idle (**Idle** or **STOP**) and wait for the motor to stop.
2. Disarm with the ESC switch, then disconnect the battery.
3. Click **Export CSV** if you want the session's full log.
4. Click **DISCONNECT** on the Hardware page and close the program.

**Where the data is**

| File or folder | What it holds |
| --- | --- |
| Export CSV (your file name) | Every logged row: time, PWM, RPM, voltage, current, thrust, torque, airspeed, raw ADC counts, smoothed values, six-axis channels |
| `auto_logs\auto_test_<date>_<time>.csv` | The same columns for one automated test, saved when it ends |
| Captured points → Export | One row per operating point: PWM, RPM, thrust, torque, current, power, g/W, rows averaged |
| `daq_logs\gsv8_<date>_<time>.csv` | Every six-axis DAQ frame while the DAQ is connected (raw and smoothed) |
| `dynamic_logs\dynamic_<date>_<time>\` | A dynamic capture: DAQ frames, Arduino packets, fresh thrust samples, commands, approximate thrust–torque pairs, timing notes |
| `daq_calibration_checks\` | One report per six-axis torque check |
| `pushpak_errors.log` | Details of any unexpected program error, for the maintainer |

The on-screen log keeps up to 2 hours at 50 rows per second; after that the oldest rows are dropped, so export long sessions regularly.

## Optional: the six-axis torque sensor and dynamic capture

A GSV-8DS amplifier with a K6D40 six-axis sensor can replace the Arduino's torque load cells and records Fx, Fy, Fz, Mx, My and Mz. Thrust still comes from the Arduino's thrust load cell.

**Connect it**

1. Close GSVmulti. Plug the GSV-8DS into its own USB port.
2. On the **Hardware** page, in the Six-axis DAQ card, choose its port (it must differ from the Arduino's), **Samples/s** 100 and **Baud rate** 115200, then click **CONNECT DAQ**.
3. The sidebar shows Six-axis DAQ with its port, and the **Six-axis DAQ** page shows live values for all six axes.

**Use it as the motor's torque**

1. Set **Torque source** to **GSV-8DS torque (bypass Arduino)**, **Torque channel** to **CH6** (Mz, the motor axis) and **Sign** so that the motor's torque reads positive.
2. Leave **Use the K6D40 device-calibrated output** ticked only if the sensor's matrix is set up in GSVmulti and checked.
3. With the motor off and the sensor unloaded, zero it: on the Six-axis DAQ page pick **Zero target** (all six or one axis) and click **Zero selected (unloaded)**. This changes only the program's offset, never the sensor's calibration.

**Check its torque reading (recommended once)**

On the Calibration page, in **GSV-8DS torque check**: click **1. ZERO / TARE DAQ** unloaded, hang a known mass on a known lever arm, enter **Known mass (kg)**, **Perpendicular arm (mm)**, direction and **Allowed error (%)**, then click **2. CAPTURE WEIGHT / VERIFY / SAVE CSV**. It shows expected vs measured torque and saves a report.

**Dynamic capture**

For fast changes in thrust and torque, the **Dynamic capture** page records every DAQ frame and Arduino packet with their own timestamps. Click **START MANUAL DYNAMIC RECORDING** (and again to stop), or leave **Also record dynamic data** ticked on the Automated test card to record every test. It needs both devices connected, GSV torque on CH6 and the calibrated-output box ticked. The two devices are not hardware-synchronised: pairs are matched within 60 ms, fine for steps and slow ramps.

## Page reference

The sidebar lists seven pages; the top bar (ESC switch, Export CSV, STOP) and the status line at the bottom stay visible on all of them.

| Page | Use it to |
| --- | --- |
| Live test | Set and apply the throttle, watch readings and charts, set safety limits, run automated tests, capture operating points |
| Six-axis DAQ | See Fx–Mz live, choose smoothing, zero one or all axes |
| Dynamic capture | Record high-rate thrust and torque data for transients |
| Hardware | Connect the Arduino and the six-axis DAQ, choose the torque source, switch the airspeed sensor on or off, show raw ADC counts |
| Motor setup | ESC arm signal and ESC calibration, quick test pulses, ZERO CURRENT, PWM frequency, RPM pulses per revolution, torque arm length, external flight-controller logging |
| Calibration | Calibrate current, voltage, load cells and torque mode; check the six-axis torque against a known weight |
| Event log | Every Arduino and DAQ message and every command sent, with time; Clear log |

The **Theme** switch at the bottom of the sidebar changes between light and dark. The airspeed sensor is off by default: switch it on (Hardware page) only with the motor disarmed.

## Troubleshooting

Most problems show a message in the status line at the bottom or on the **Event log** page; read it first.

| Symptom | Likely cause | Fix |
| --- | --- | --- |
| Connect fails or the port is missing | Port in use by the Serial Monitor, GSVmulti or another program; wrong port | Close the other program; click **Refresh ports** on the Hardware page; try the other COM port |
| Connected, but **LINK: NO DATA** | Firmware not uploaded, or wrong baud rate | Upload the firmware (Step 2); use baud 115200 |
| Throttle and Apply are greyed out | Not connected, ESC not armed, a test is running, or flight-controller logging is on | Read the line above Apply; it names the reason |
| ESC does not beep or arm | ESC's red wire powers it from USB; ESC's learned throttle range is below 1000 µs; PWM frequency too high; no common ground | Remove the red wire from the Arduino; run **ESC CAL** (Motor setup); set PWM frequency to 50 Hz; connect ESC ground to Arduino GND. The `ESC_Arm_Test` sketch in Resources separates power from signal problems |
| "AUTO TEST BLOCKED – VOLTAGE/CURRENT ADC INVALID" | Voltage or current reading invalid | Check the ADS1115 wiring and its 0x48 address; switch the airspeed sensor off |
| "AUTO TEST START NOT CONFIRMED" | Older firmware on the Arduino | Upload the current firmware |
| Test will not start, "dynamic recorder not ready" | **Also record dynamic data** is ticked but the six-axis DAQ is offline | Untick it, or connect the DAQ |
| Thrust reads non-zero with nothing on the stand | The stand was loaded or moving when the Arduino started | Click **1. TARE LOAD CELLS** on the Calibration page with the stand unloaded |
| ZERO CURRENT rejected | ESC armed, motor turning, or current really flowing | Disarm, isolate the load, try again |
| Motor stopped by itself, red bar | A safety limit was crossed, or the Arduino lost contact with the PC | The bar names the cause; check the limit values, or the USB cable, then reconnect and re-arm |
| DAQ ERROR, or Six-axis offline | GSVmulti open, wrong port or baud, cable | Close GSVmulti; check the port; reconnect |
| "Windows protected your PC" | The program is not code-signed | **More info → Run anyway** |

If the program shows **INTERNAL ERROR** in the Event log, send `pushpak_errors.log` (next to the .exe) to the maintainer.

## For maintainers: rebuilding the .exe

After changing any Python file, double-click `Resources\build_exe.bat`; it replaces `dist\Pushpak Thrust Stand.exe` in 1–3 minutes.

- The first build needs internet: it installs the build tools into `%LOCALAPPDATA%\PushpakThrustStand\build_venv`.
- The build recipe and icon are in `Resources\packaging`.
- The six-axis test window (`GSV8_SixAxis_Test_GUI.py`) is not part of the .exe; run it with Python.
- Regression tests live in `Resources\tests` and run with `pytest`.

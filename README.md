# Pushpak Thrust Stand Tool

Start the program with **`App\Pushpak Thrust Stand.exe`**. The full step-by-step guide is
`Pushpak Thrust Stand Tool — User Guide.md`.

| Folder | What is in it |
| --- | --- |
| `App` | The program (`Pushpak Thrust Stand.exe`). Its logs are saved here too: `auto_logs`, `daq_logs`, `dynamic_logs`, `daq_calibration_checks`, `pushpak_errors.log`. |
| `Firmware\Pushpak_Motor_Test_Rig` | The Arduino Mega 2560 firmware. Open the `.ino` in the Arduino IDE and upload. |
| `Firmware\Diagnostics` | Bench test sketches: `ESC_Arm_Test` (ESC arming) and `ADS1115_I2C_Diagnostic` (current/voltage ADC). Re-upload the main firmware afterwards. |
| `Software` | Python source of the program, the six-axis test window and the DAQ probe. |
| `Software\00_ONE_CLICK_INSTALL_AND_RUN.bat`, `01_RUN_PUSHPAK_GUI.bat`, `02_RUN_GSV8_ONLY.bat` | Run from source instead of the .exe (first run installs Python; needs internet). |
| `Software\build_exe.bat`, `Software\packaging` | Rebuild `App\Pushpak Thrust Stand.exe` after changing the source. |
| `Software\setup` | Installer scripts used by the `.bat` launchers. |
| `Software\tests` | Automated checks of the program and firmware (`pytest`). |

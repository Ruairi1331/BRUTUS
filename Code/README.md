# BRUTUS GIGA Motion Controller

The Arduino GIGA classifies shoulder raises and sweeps, elbow bend, and grip, then calculates joint angles and handles hold, lowering, recentering, and re-arming. The browser draws the transmitted pose. This build uses the older UDP-fix firmware with 100 Hz sampling and 50 Hz telemetry.

## Run the browser version

1. Connect the laptop to the GIGA's configured hotspot. Use `ipconfig` to find the laptop's Wi-Fi IPv4 address and compare it with `LAPTOP_IP` in `brutus_giga_motion_udp_fix/brutus_giga_motion_udp_fix.ino`. If it changed, update the address and upload the sketch to **Arduino GIGA R1 WiFi** with the electrodes detached.
2. Run **Start-BRUTUS-Motion.cmd**. It opens **http://127.0.0.1:8020/** and logs received packets in `motion-recordings/`. Keep the Python files, viewer files, and `vendor/` folder alongside the launcher.
3. Follow the calibration cues and relax to arm. Use standalone battery power for worn trials and leave the wearable setup disconnected from USB and bench instruments.
4. Check the EMG graph, the GIGA command and the arm pose. Guided-trial CSVs retain the cue, GIGA command, board pause reason, angles and targets, and the browser's packet-gap information.

The existing pin mapping stays the same. A0 controls forward raise, A2 side raise, A1 shrug closes the hand, and A3 chest bends the elbow and takes priority. For horizontal sweeps, briefly hold the raised starting position before sweeping across. Relax to lower. Control uses the GIGA's automatic calibration. The browser's old manual threshold overrides are omitted in this build.

STOP holds the display immediately and sends a command to the GIGA. Wait for the board confirmation on screen. Releasing the board's STOP requires neutral input before movement resumes. A stale Wi-Fi stream holds the last displayed pose. The display follows the received pose again when telemetry returns.

Close the launcher before running `python wifi_check.py --seconds 60` because both use UDP port 5025.

## Standalone bench testing

Set `WIFI_TELEMETRY` to `false` and recompile to run without Wi-Fi. Use Serial Monitor at 115200 baud to read calibration cues and motion-command changes with bench inputs and the electrodes detached.

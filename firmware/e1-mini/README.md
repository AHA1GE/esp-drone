# ESP-Drone E1 Mini firmware

Prebuilt binaries for the E1 Mini board (ESP32-DEVKIT V1 + MPU6500 + VL53L1X ToF + PMW3901 flow), built from this repository with ESP-IDF v6.1.

## Files

- `ESP-Drone-E1Mini-merged.bin` — complete 4 MB image (bootloader + partition table + app), flash at `0x0`.
- `ESP-Drone-E1Mini.bin` — application image only, flash at `0x10000`.
- `bootloader.bin` — flash at `0x1000`.
- `partition-table.bin` — custom 4 MB layout (`factory` app 1.5 MB + 2 MB `log` partition), flash at `0x8000`.

## Flash

Using the merged image (recommended):

```
python -m esptool --chip esp32 --port COM5 write_flash 0x0 ESP-Drone-E1Mini-merged.bin
```

Or the individual parts:

```
python -m esptool --chip esp32 --port COM5 --flash-mode dio --flash-freq 80m --flash-size 4MB write_flash ^
  0x1000 bootloader.bin 0x8000 partition-table.bin 0x10000 ESP-Drone-E1Mini.bin
```

## First connection / web UI (M4)

- Put the drone level and still on the desk before power-on; startup runs auto-level and gyro-bias calibration (about 9 s in the boot log).
- The boot log prints the AP credentials and the web UI URL, e.g. `WIFI_UDP: wifi_init_softap complete.SSID:... password:...` followed by `WIFI_UDP: web UI: http://.../`. The AP SSID/password and address are configured in `components/drivers/general/wifi/wifi_esp32.c`; the phone should stay on the drone AP (no internet needed).
- The web UI provides the mode selector (Angle / Height / Absolute Position), two touch sticks, telemetry, ToF/Flow chips (`OK` valid, `WARN` hardware present but reading currently invalid, `FAIL` hardware not detected), **Unlock / Lock**, **Take over**, and **Restart Text API**.
- The Tello AP identity and text SDK are not implemented yet (M5). `Take over` / `Restart Text API` currently kill/restart the text-API flag and will force Absolute Position hold once a Tello session exists.

## Flight modes / sensor policy (M3)

- **Angle** — roll/pitch angle, yaw rate and direct thrust; no ToF/flow dependency.
- **Height** — ToF altitude hold; throttle centered holds, throttle up/down requests vertical speed and release latches the new height.
- **Absolute Position** — ToF + flow latched X/Y hold; stick deflection requests velocity and release latches the new position; centered yaw holds heading.
- Height/Position are gated only on **sensor hardware presence** (ToF detected; flow detected for Position). If the reading is temporally invalid (for example a shiny floor at ground level), the mode is still selectable and Unlock is allowed; firmware opens a takeoff grace window (Kconfig `FLIGHT_MODE_TAKEOFF_GRACE_MS`) for the sensor to become valid, then force-lands if it stays invalid. In-flight sensor loss triggers auto-land; loss of the WebSocket/stick heartbeat triggers auto-land too.
- Angle/Height use the Kconfig max-angle limit; the takeoff height ceiling, XY geofence, stick speeds and yaw rate are tunable under the `flight mode` Kconfig menu.

## ToF surface requirement

The VL53L1X uses a 940 nm laser and needs a matte, diffuse surface. Polished/dark marble, glass and other specular floors can read invalid at ground level. Height/Position can still take off within the grace window and may acquire a valid reading once airborne; otherwise firmware force-lands. For reliable Height/Position flight use a matte floor, rug, or a matte mat/cardboard; Angle mode does not use ToF.

## Flight log

- The first 60 s after the first Unlock is logged at 10 Hz to the `log` partition (position, velocity, attitude, thrust, control, range, flow).
- On reset the stored log is dumped as raw binary over UART0 between `#FLASHLOG_BEGIN` / `#FLASHLOG_END` markers and is erased by the next capture.
- The partition can also be read directly with esptool: header at `0x190000`, records at `0x191000` (record size 104 bytes, magic `LOG1`). `ESP-Drone-E1Mini-merged.bin` does not contain a log.

## Verification status (2026-12-18)

- Build, flash, boot self-test, sensor detection, WebSocket/phone UI link stability, mode switching, Unlock/Lock bench checks, and ToF/flow validity were verified on the real E1 Mini.
- Real flight on a marble floor: Angle, Height and Position all flew. The flash log from the last flight shows Position hold at about 0.4 m with ~6 mm height standard deviation and ~2-9 mm horizontal standard deviation while holding, and repeated latched moves of ~0.8 m. That flight used the earlier Angle/Height limit and pre-retune outer PID; user feedback was that Angle/Height were too sensitive for phone sticks and the Position outer loop swung slightly after release.
- Follow-up tuning reduces the default Angle/Height max angle and adds derivative damping to the Position outer loop; it is flashed/build-verified but **not yet flight-retested**.
- Not yet flight-verified: in-flight mode switching, 3 s link-loss auto-land, in-flight sensor-loss auto-land, and the active-Tello Take over path (requires M5).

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
- The boot log prints the AP credentials and the web UI URL, e.g. `WIFI_UDP: wifi_init_softap complete.SSID:... password:...` followed by `WIFI_UDP: web UI: http://192.168.10.1/`. The AP SSID/password and address (`192.168.10.1`, Tello AP identity; clients get a `192.168.10.x` lease) are configured in `components/drivers/general/wifi/wifi_esp32.c`; the phone should stay on the drone AP (no internet needed).
- The web UI provides the mode selector (Angle / Height / Absolute Position), two touch sticks, telemetry (including drone battery voltage), ToF/Flow chips (`OK` valid, `WARN` hardware present but reading currently invalid, `FAIL` hardware not detected), **Arm / Disarm**, and one context-sensitive Tello API button (**Kill text API** / **Take over** / **Start Tello API**).
- **Arm** spools all four motors at the idle thrust floor (`FLIGHT_MODE_ARM_IDLE_THRUST`) as a visible indication; **Disarm** stops all motors immediately. Link loss, Wi-Fi loss, Take over and Tello `land` all use the controlled auto-land descent instead of cutting motors.
- Only the first browser WebSocket visitor controls the drone; additional visitors get a hint message. The Tello UDP API is not client-aware and works alongside the page.

## Tello text API (M5, initial implementation)

- UDP control on port `8889` (replies to the sender), state stream at 10 Hz on port `8890` (broadcast until a Tello client is seen, then unicast). AP IP is `192.168.10.1`; AP SSID is still the `ESP-DRONE_<MAC>` default (Tello SSID identity pending).
- Supported commands: `command`, `keepalive`, `takeoff`, `land`, `stop`, `emergency`, `speed`, `up/down/left/right/forward/back`, `cw/ccw`, `rc`, `battery?`, `height?`, `tof?`, `time?`, `attitude?`, `speed?`, `sdk?`, `sn?`, `wifi?`. Unsupported Tello commands return an explicit `error not supported`.
- Tello sessions always run Absolute Position mode. `takeoff` rises to 1.0 m; relative moves ramp targets at the Tello speed setting and reply `ok` on arrival; a 15 s no-command timeout lands. `emergency` is the SDK's explicit immediate-stop command.
- Single UI button semantics: **Kill text API** stops the UDP API (no active SDK session); **Take over** stops the API, cancels the active Tello command and lands; **Start Tello API** lands first if needed, then re-enables the API and waits for a new `command` handshake.

## Flight modes / sensor policy (M3)

- **Angle** — roll/pitch angle, yaw rate and direct thrust; no ToF/flow dependency.
- **Height** — ToF altitude hold; throttle centered holds, throttle up/down requests vertical speed and release latches the new height.
- **Absolute Position** — ToF + flow latched X/Y hold; stick deflection requests velocity and release latches the new position; centered yaw holds heading.
- Height/Position are gated only on **sensor hardware presence** (ToF detected; flow detected for Position). If the reading is temporally invalid (for example a shiny floor at ground level), the mode is still selectable and Unlock is allowed; firmware opens a takeoff grace window (Kconfig `FLIGHT_MODE_TAKEOFF_GRACE_MS`) for the sensor to become valid, then force-lands if it stays invalid. In-flight sensor loss triggers auto-land; loss of the WebSocket/stick heartbeat triggers auto-land too.
- Angle/Height use the Kconfig max-angle limit; the takeoff height ceiling, XY geofence, stick speeds and yaw rate are tunable under the `flight mode` Kconfig menu.

## ToF surface requirement

The VL53L1X uses a 940 nm laser and needs a matte, diffuse surface. Polished/dark marble, glass and other specular floors can read invalid at ground level. Height/Position can still take off within the grace window and may acquire a valid reading once airborne; otherwise firmware force-lands. For reliable Height/Position flight use a matte floor, rug, or a matte mat/cardboard; Angle mode does not use ToF.

## Flight log

- The first 60 s after each Arm is logged at 10 Hz to the `log` partition (position, velocity, attitude, thrust, control, range, flow). Each Arm requests a new capture, which erases the previous log.
- On reset the stored log is dumped as raw binary over UART0 between `#FLASHLOG_BEGIN` / `#FLASHLOG_END` markers; the log is preserved across resets until the next Arm.
- Each record's trailing `reserved[3]` bytes carry diagnostics: `[0]` low nibble = last auto-land reason (1 sensor, 2 link, 3 Wi-Fi, 4 Take over, 5 Tello, 6 API start), high nibble = flight mode (0 Angle, 1 Height, 2 Position); `[1]` flags (armed / auto_land / tof_valid / flow_valid / sensor_bad / heartbeat_ok / text-API session / text-API killed); `[2]` heartbeat age in 40 ms steps.
- The partition can also be read directly with esptool: header at `0x190000`, records at `0x191000` (record size 104 bytes, magic `LOG1`). `ESP-Drone-E1Mini-merged.bin` does not contain a log.

## Verification status (2026-12-18)

- Build, flash, boot self-test, sensor detection, WebSocket/phone UI link stability, mode switching, Arm/Disarm bench checks, and ToF/flow validity were verified on the real E1 Mini.
- Real flight on a marble floor: Angle, Height and Position all flew. Earlier logs measured Position hold at about 0.4 m with ~6 mm height standard deviation and ~2-9 mm horizontal standard deviation while holding, and repeated latched moves of ~0.8 m.
- Full 60 s hover flight log after replacing worn motors and adding diagnostic flash-log bytes: one continuous flight at ~0.56 m, no auto-land events, heartbeat age 0-80 ms throughout, ToF/flow valid. Takeoff drift on an earlier flight was traced in the log to an underperforming front-right motor (controller persistently commanded M1 highest); replacing the motors removed the drift and the rest tilt.
- Web UI HTTP/WebSocket robustness fixes: stale HTTP sessions are purged (LRU), TCP keepalive is enabled, owner takeover is allowed after 600 ms of a quiet page, and the page retries ownership every 1 s; the page must be reopened after a firmware update so Safari does not keep running stale JS.
- Tello UDP smoke test passed (handshake, queries, state stream at 10 Hz, explicit `error not supported`, speed set/get, keepalive). Tello control handshake/queries also passed through DJITelloPy 2.5.0 (`command` ok, `height?`, `battery?` 83%); the first DJITelloPy `takeoff` armed and then disarmed (`error disarmed`) with a crash and no captured flight log — the one-shot logger had already been consumed by an earlier web Arm in that boot. Fixed: flash log now captures every Arm with latched last auto-land reason and flight mode, and Wi-Fi station tracking uses an AID bitmask. Tello takeoff retest is pending; Take over during an active Tello command, 3 s link-loss auto-land, and sensor-loss auto-land remain unverified.

# ESP-Drone E1 Mini firmware

Prebuilt binaries for the E1 Mini board (ESP32-DEVKIT V1 + MPU6500 + VL53L1X ToF + PMW3901 flow), built from this repository with ESP-IDF v6.1.1.

## Files

- `ESP-Drone-E1Mini-merged.bin` — complete 4 MB image (bootloader + partition table + app), flash at `0x0`.
- `ESP-Drone-E1Mini.bin` — application image only, flash at `0x10000`.
- `bootloader.bin` — flash at `0x1000`.
- `partition-table.bin` — custom 4 MB layout (`factory` app 1.5 MB + 2 MB `log` partition), flash at `0x8000`.

## Flash

Using the merged image (recommended):

```
python -m esptool --chip esp32 --port COM26 write_flash 0x0 ESP-Drone-E1Mini-merged.bin
```

Or the individual parts:

```
python -m esptool --chip esp32 --port COM26 --flash-mode dio --flash-freq 80m --flash-size 4MB write_flash ^
  0x1000 bootloader.bin 0x8000 partition-table.bin 0x10000 ESP-Drone-E1Mini.bin
```

## Notes

- Put the drone level and still on the desk before power-on; the firmware runs auto-level accelerometer calibration and gyro-bias calibration at startup.
- First 60 s of flight after the mobile app connects are logged at 10 Hz to the `log` flash partition; on reset the log is dumped as raw binary over UART0 between `#FLASHLOG_BEGIN` / `#FLASHLOG_END` markers (deleted on the next capture).
- Known limitations: RPYT POSHOLD is velocity-hold only (true position-hold outer loop is future work); wind can still push the drone and yaw input on the throttle stick is a transmitter/app-side issue.

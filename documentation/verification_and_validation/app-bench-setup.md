---
title: "App-to-Robot Bench Set-up"
type: test-plan
status: draft
version: 0.1.0
date: 2026-12-05
---

| Field   | Value                     |
|---------|---------------------------|
| Title   | App-to-Robot Bench Set-up |
| Type    | test-plan                 |
| Status  | draft                     |
| Version | 0.1.0                     |
| Date    | 2026-12-05                |

> How to put the firmware and the operator app
> ([e-inverted-pendulum-app](https://github.com/embedded-pro/e-inverted-pendulum-app)) on one bench,
> and the first checks of the BLE link between them. The wire format is in
> [BLE service design](../design/ble-service.md). The app's on-robot checks are in its own test plan.

---

## Bench

```text
 Windows PC                                   Dev containers (Docker on the same PC)
 ┌───────────────────────────────┐            ┌──────────────────────────────────────┐
 │ GDB server :61234 or :2334 ◄──┼── TCP ─────┤ e-inverted-pendulum: build, flash    │
 │ Serial-to-TCP bridge          │            │ e-inverted-pendulum-app: build APK   │
 │ adb                           │            └──────────────────────────────────────┘
 └──────┬──────────────┬─────────┘
        │ USB          │ USB (or Wi-Fi adb)
   NUCLEO-WB55RG    Android phone ◄─── BLE ───► NUCLEO-WB55RG
```

| Item       | Needed                                                                    |
|------------|---------------------------------------------------------------------------|
| Board      | NUCLEO-WB55RG with the full BLE stack on the wireless coprocessor         |
| Probe      | On-board ST-LINK with its GDB server, or a J-Link with its GDB server     |
| Phone      | Android 8 or later, developer options and USB debugging on                |
| Windows    | The probe's GDB server, STM32CubeProgrammer, Android platform tools (adb) |
| Containers | The dev container of each repository                                      |

---

## Procedure

### 1. Wireless stack (once per board)

Install the full BLE stack as
[the ST target README](../../targets/platform_implementations/st/README.md#wireless-coprocessor) tells.
That procedure uses `port=swd` through the on-board ST-LINK. If the board has only a J-Link, use the
USB bootloader:

1. Set the BOOT0 jumper to 1.
2. Connect USB_USER to the PC.
3. In the README commands, replace `port=swd` with `port=usb1`. Run the commands.
4. Set the BOOT0 jumper to 0.
5. Reset the board.

### 2. Firmware

1. On Windows, start the probe's GDB server.
   The ST-LINK GDB server listens on port 61234 by default.
   For a J-Link, configure the NUCLEO preset once, then run
   `build\NUCLEO-WB55RG\development\start-development-environment.ps1`. It listens on port 2334.
2. In the firmware container, install the host package that the cross build needs, once:

   ```bash
   cmake --preset host && cmake --build --preset host-Release
   cmake --install build/host --config Release
   ```

3. Build and flash:

   ```bash
   cmake --preset NUCLEO-WB55RG && cmake --build --preset NUCLEO-WB55RG-Debug
   FLASH_GDB_SERVER=<host>:61234 scripts/flash.sh
   ```

   `<host>` is an IPv4 address of the PC that the container can reach.
   The default, `host.docker.internal`, can resolve to an IPv6 address only, which does not connect.
4. Open the console at 115200 8N1. Through a serial-to-TCP bridge, set the bridge's serial side
   to 115200, then run `nc <host> <port>` in the container.
5. Reset the board. The console traces the wireless stack start, then `ble` reports `advertising`.

### 3. App

1. In the app container, run `./gradlew :androidApp:assembleDebug`.
2. On Windows, run `adb devices`. The phone must show as `device`.
3. Run `adb install -r androidApp\build\outputs\apk\debug\androidApp-debug.apk` from the app folder.
4. Optional: run `adb logcat -s Kable:* AndroidRuntime:*` to see the link log.

---

## Link checks

Run them in order. Each check names what the operator sees.

| # | Action                                       | Pass when                                                                            |
|---|----------------------------------------------|--------------------------------------------------------------------------------------|
| 1 | Connect screen: *Scan*; allow the permission | `inverted-pendulum` and *Pendulum demo* show in the list                             |
| 2 | Select `inverted-pendulum`                   | Checking, then pairing; Android shows a pair request; accept it                      |
| 3 | Wait                                         | Link ready; robot details show the protocol version and the firmware version         |
| 4 | Console: `ble`                               | `connected` and an MTU of 36 or more                                                 |
| 5 | Drive screen                                 | Telemetry updates; mode and latched cause match the console                          |
| 6 | Tuning screen                                | Strategy list and parameters load                                                    |
| 7 | Calibration screen                           | All values load                                                                      |
| 8 | Reset the board while connected              | The app shows the link loss, reconnects, and pairs again (the robot forgot the bond) |
| 9 | Turn Bluetooth off on the phone              | The connect screen says Bluetooth is off                                             |

An *incompatible robot* message at check 3 means the firmware has no protocol version: flash a build
that has [#104](https://github.com/embedded-pro/e-inverted-pendulum/issues/104).

---

## Constraints & Limitations

| Constraint      | Value / Description                                                                                               |
|-----------------|-------------------------------------------------------------------------------------------------------------------|
| Stale bond      | Android can keep a bond the robot forgot. If check 8 fails twice, remove the bond in Android's Bluetooth settings |
| Arming on bench | Without the motors and the inertial sensor the self-test fails, and the robot stays in FAULT                      |
| Serial port     | The containers do not see the COM port; they reach the console through a serial-to-TCP bridge                     |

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
 │ J-Link GDB server  :2334 ◄────┼── TCP ─────┤ e-inverted-pendulum: build, flash    │
 │ Serial terminal (COM n)       │            │ e-inverted-pendulum-app: build APK   │
 │ adb                           │            └──────────────────────────────────────┘
 └──────┬──────────────┬─────────┘
        │ USB          │ USB (or Wi-Fi adb)
   NUCLEO-WB55RG    Android phone ◄─── BLE ───► NUCLEO-WB55RG
```

| Item         | Needed                                                                     |
|--------------|----------------------------------------------------------------------------|
| Board        | NUCLEO-WB55RG with the full BLE stack on the wireless coprocessor          |
| Probe        | J-Link (or the on-board probe flashed as J-Link) on the SWD header         |
| Phone        | Android 8 or later, developer options and USB debugging on                 |
| Windows      | SEGGER J-Link software, STM32CubeProgrammer, Android platform tools (adb)  |
| Containers   | The dev container of each repository                                       |

---

## Procedure

### 1. Wireless stack (once per board)

The wireless stack image and address are in
[the ST target README](../../targets/platform_implementations/st/README.md#wireless-coprocessor).
STM32CubeProgrammer installs the stack through the ST-LINK or the USB bootloader. It does not
install it through a J-Link. With a J-Link:

1. Put the BOOT0 jumper to 1. Connect USB_USER to the PC.
2. Run `STM32_Programmer_CLI -c port=usb1 -fwupgrade stm32wb5x_BLE_Stack_full_fw.bin 0x080CE000 firstinstall=1`.
3. Run `STM32_Programmer_CLI -c port=usb1 -startwirelessstack`.
4. Put the BOOT0 jumper back to 0. Reset the board.

### 2. Firmware

1. On Windows, build the NUCLEO preset once in the container. Then run
   `build\NUCLEO-WB55RG\development\start-development-environment.ps1`.
   It starts the J-Link GDB server on port 2334.
2. In the firmware container, run:

   ```bash
   cmake --preset NUCLEO-WB55RG && cmake --build --preset NUCLEO-WB55RG-Debug
   scripts/flash-jlink.sh
   ```

   `scripts/flash-jlink.sh [elf] [host:port]` connects to `host.docker.internal:2334` by default.
   Set `JLINK_GDB_SERVER` for another address, for example a USB-over-TCP bridge on another PC.
3. Open the board's virtual COM port at 115200 8N1 on Windows.
4. Reset the board. The console traces the wireless stack start, then `ble` reports `advertising`.

### 3. App

1. In the app container, run `./gradlew :androidApp:assembleDebug`.
2. On Windows, run `adb devices`. The phone must show as `device`.
3. Run `adb install -r androidApp\build\outputs\apk\debug\androidApp-debug.apk` from the app folder.
4. Optional: run `adb logcat -s Kable:* AndroidRuntime:*` to see the link log.

---

## Link checks

Run them in order. Each check names what the operator sees.

| # | Action                                       | Pass when                                                                          |
|---|----------------------------------------------|------------------------------------------------------------------------------------|
| 1 | Connect screen: *Scan*; allow the permission | `inverted-pendulum` and *Pendulum demo* show in the list                           |
| 2 | Select `inverted-pendulum`                   | Checking, then pairing; Android shows a pair request; accept it                     |
| 3 | Wait                                         | Link ready; robot details show protocol `1.0` and the firmware version              |
| 4 | Console: `ble`                               | `connected` and an MTU of 36 or more                                               |
| 5 | Drive screen                                 | Telemetry updates; mode and latched cause match the console                        |
| 6 | Tuning screen                                | Strategy list and parameters load                                                  |
| 7 | Calibration screen                           | All values load                                                                    |
| 8 | Reset the board while connected              | The app shows the link loss, reconnects, and pairs again (the robot forgot the bond) |
| 9 | Turn Bluetooth off on the phone              | The connect screen says Bluetooth is off                                           |

An *incompatible robot* message at check 3 means the firmware has no protocol version: flash a build
that has [#104](https://github.com/embedded-pro/e-inverted-pendulum/issues/104).

---

## Constraints & Limitations

| Constraint      | Value / Description                                                                 |
|-----------------|-------------------------------------------------------------------------------------|
| Stale bond      | Android can keep a bond the robot forgot. If check 8 fails twice, remove the bond in Android's Bluetooth settings |
| Arming on bench | Without the motors and the inertial sensor the self-test fails, and the robot stays in FAULT |
| Serial port     | The serial console stays on Windows; the containers do not see the COM port         |

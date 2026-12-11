# ESP32 Servo Driver 

Waveshare Servo Driver with ESP32 (ST3215 / SC09)

Firmware for the [Waveshare Servo Driver with ESP32](https://www.waveshare.com/wiki/Servo_Driver_with_ESP32) board, based on Waveshare's sample program. It controls serial bus servos through a web page, JSON commands over USB serial, and ESP-NOW (leader/follower).

This repo keeps **one codebase for both servo types**. Each board runs only one type, so the type is chosen at compile time. All per-board settings, including the servo type, sit in one block at the top of `ServoDriver/ServoDriver.ino`.

## Quick start

1. Install the Arduino IDE and the ESP32 board package. On Linux, follow [docs/LINUX.md](docs/LINUX.md) for steps 1, 2 and 5 (IDE, libraries, serial port access, upload).
2. Install the libraries listed under [Requirements](#requirements).
3. Open `ServoDriver/ServoDriver.ino`.
4. Edit the **USER CONFIGURATION** block at the top:
   - Enable **exactly one** servo type:

     ```cpp
     #define SERVO_TYPE_ST        // ST3215
     // #define SERVO_TYPE_SC     // SC09
     ```

   - Set a unique `AP_SSID` for this board (see [Settings](#settings)).
5. Select **Tools > Board > ESP32 > ESP32 Dev Module** and the board's COM port, then upload.
6. Connect the servos, power the board (6-12 V, matching the servo voltage) and open the web page (see [Web interface](#web-interface)).

The build stops with a clear `#error` if both servo types, or neither, are enabled.

### Several boards

Repeat steps 3-5 for each board, changing the servo type and `AP_SSID` each time. Unique SSIDs let you tell the boards apart when you connect to their WiFi. A good habit is to label each board with its SSID and servo type.

## Settings

Everything below is in the USER CONFIGURATION block of `ServoDriver.ino`.

| Setting | Default | Meaning |
|---|---|---|
| `SERVO_TYPE_ST` / `SERVO_TYPE_SC` | ST enabled | Servo type connected to this board. Enable exactly one |
| `AP_SSID` | `ESP32_DEV` | Name of the board's WiFi access point. Use a unique name per board |
| `AP_PWD` | `12345678` | Access point password (at least 8 characters). Change it |
| `STA_SSID`, `STA_PWD` | placeholders | Your WiFi network, only used when `DEFAULT_WIFI_MODE` is 2. Do not commit real credentials |
| `DEFAULT_WIFI_MODE` | `1` | 1 = access point, 2 = join your WiFi (station) |
| `DEFAULT_ROLE` | `0` | ESP-NOW role: 0 = normal, 1 = leader, 2 = follower |
| `broadcastAddress` | a fixed MAC | MAC address of the device a leader controls via ESP-NOW |

Pins, command IDs and other hardware settings follow in the same file and normally stay as they are.

## Servo types

| | ST3215 | SC09 |
|---|---|---|
| Define in `ServoDriver.ino` | `SERVO_TYPE_ST` | `SERVO_TYPE_SC` |
| Library class | `SMS_STS` | `SCSCL` |
| Position range | 0-4095 (4096 steps) | 0-1023 (1024 steps) |
| Angle range | 360° | 210° |
| Middle position | 2047 | 511 |
| Default speed / max speed | 2000 / 4000 | 1500 / 1500 |
| Acceleration | 100 | 0 |

## Warning: do not flash the wrong type

Flashing the SC config onto a board with an ST3215 attached (or the other way round) gives wrong positions, wrong speeds and a wrong "middle". Worse, the **Set Servo Mode** and **Set Motor Mode** buttons write angle limits into the servo's EEPROM. The SC build writes limits of 20 and 1003 (servo mode) or 0 and 0 (motor mode), which cripples an ST3215's range of 0-4095.

If that happened:

1. Flash the correct config for the servo.
2. Press **Set Servo Mode** once. For the ST3215 this restores the max angle limit to 4095.
3. Check the min angle limit as well. It may still be 20 (about 2°) and can be reset to 0.
4. Move the servo to its mechanical center and press **Set Middle Position**.

## Requirements

| Library | Used for |
|---|---|
| SCServo (Waveshare's "ST/SC serial bus servo control library" for Arduino IDE) | Servo protocol (`SMS_STS`, `SCSCL`) |
| Adafruit SSD1306 and Adafruit GFX | OLED display |
| Adafruit NeoPixel | RGB LEDs |
| ArduinoJson | JSON serial commands |

`WiFi`, `WebServer`, `esp_now` and `Preferences` come with the ESP32 board package. Library versions are not pinned yet. Add the versions you build with here once you have a working build.

Waveshare's resources (sample program, libraries, open-source robot structures) are linked from the [product wiki](https://www.waveshare.com/wiki/Servo_Driver_with_ESP32).

## Web interface

By default (`DEFAULT_WIFI_MODE 1`) the board starts its own WiFi access point:

- Connect to the SSID you set in `AP_SSID` with the password in `AP_PWD`
- Open the board's IP (shown on the OLED, normally `192.168.4.1`) in a browser

From the page you can search for servos, select the active servo, move it, change speed, set the middle position, set a new ID, switch between servo mode and motor mode, start USB serial forwarding, and choose the ESP-NOW role (Normal, Leader, Follower).

## JSON commands over USB serial

115200 baud, one JSON object per line (end with `\n`). These work while serial forwarding is off.

| Action | Command |
|---|---|
| Torque off | `{"T":210,"cmd":0}` |
| Torque on | `{"T":210,"cmd":1}` |
| Set middle | `{"T":502,"id":1}` |
| Move joint | `{"T":121,"id":1,"pos":90,"tim":0,"spd":1000}` |

Torque commands go to all servos (ID 254).

## Files

| File | Purpose |
|---|---|
| `ServoDriver.ino` | **User configuration (top of file)**, hardware settings, command IDs, `setup()` |
| `STSCTRL.h` | Servo type constants and servo helper functions |
| `CONNECT.h` | Web server, WiFi, ESP-NOW, button command handling |
| `BOARD_DEV.h` | OLED, servo search, background tasks, JSON serial control |
| `RGB_CTRL.h` | LED control |
| `PreferencesConfig.h` | ESP32 Preferences storage setup |
| `WEBPAGE.h` | The web page (HTML embedded in firmware) |

The Linux setup guide is in `docs/LINUX.md` at the repo root.

## Status and known issues

- **Not build-tested yet.** The type selector was added on top of Waveshare's newest sample files, and neither configuration has been compiled from this repo. The ST config in particular still needs a first test on hardware.
- **Joint command argument mapping.** In `BOARD_DEV.h`, `CMD_JOINT` calls `WriteServoPos(id, pos, spd, acc)`, but the function signature is `(ID, Position, time, Speed)`. So `"spd"` lands in the `time` parameter and `"acc"` in `Speed`, and the `"tim"` key documented above is never read. Check this before relying on joint speed.
- **Shared code calls both APIs.** `CONNECT.h` and `STSCTRL.h` call `st.WritePos(...)` and `st.WritePosEx(...)` for both types, chosen at run time by `SERVO_TYPE_SELECT`. If the ST build fails to compile on one of these calls, the method does not exist in the `SMS_STS` class and that branch needs a type-specific `#if`.
- **LED brightness** is 255 (full) in `RGB_CTRL.h`. Older versions used 3.
- **Licensing:** the code derives from Waveshare's sample program. Check its license terms before making the repo public.
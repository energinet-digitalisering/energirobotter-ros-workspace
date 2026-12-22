# Setup on Linux

Waveshare's [ST3215 guide](https://www.waveshare.com/wiki/ST3215_Servo) (Compile Arduino IDE, Upload demo, ESP32 Flash Download Tool) covers Windows only: Windows installer, `C:\Users\...` paths, COM ports and a `.exe` flash tool. This page is the Linux equivalent for this repo.

It is written from Waveshare's guide plus the Arduino and Espressif documentation. It has not been tested on a specific distribution.

## 1. Install the Arduino IDE 2

1. Download the **Linux AppImage (64-bit)** from <https://www.arduino.cc/en/software>. Waveshare's guide uses IDE 2.1.0; a current 2.x release is fine.
2. Make it executable and start it:

   ```bash
   chmod +x arduino-ide_*_Linux_64bit.AppImage
   ./arduino-ide_*_Linux_64bit.AppImage
   ```

If it does not start:

| Error | Fix |
|---|---|
| `dlopen(): error loading libfuse.so.2` | `sudo apt-get install libfuse2` (Debian/Ubuntu), then start it again |
| `chrome-sandbox` error (reported on Ubuntu 24.04) | Start it with `./arduino-ide_*_Linux_64bit.AppImage --no-sandbox` |

`--no-sandbox` turns off the sandbox of the IDE's Electron window, so use it only if you need to.

## 2. Add the ESP32 board package

1. **File > Preferences**, and in *Additional boards manager URLs* add:

   ```
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```

   Waveshare's guide uses the older `dl.espressif.com` address. The URL above is the stable-release URL in Espressif's current documentation.

2. **Tools > Board > Boards Manager**, search for `esp32`, and install **esp32 by Espressif Systems**.

Skip Waveshare's step of copying package files into `AppData\Local\Arduino15`. The Boards Manager downloads the package for you and stores it in `~/.arduino15`.

## 3. Install the libraries

In **Tools > Manage Libraries** install:

- **Adafruit SSD1306** (accept the dependencies, such as Adafruit GFX)
- **Adafruit NeoPixel**
- **ArduinoJson**

**SCServo** is not installed this way. Get Waveshare's `ServoDriverST` download from the [Waveshare wiki](https://www.waveshare.com/wiki/ST3215_Servo) (or download directly [here](https://files.waveshare.com/wiki/ST3215_Servo/ST_Servo.zip)), unzip it, and copy the `SCServo` folder into your sketchbook's `libraries` folder. That is the Linux equivalent of Waveshare's `Documents\Arduino\libraries`:

```bash
mkdir -p ~/Arduino/libraries
cp -r SCServo ~/Arduino/libraries/
```

`~/Arduino` is the default sketchbook location. Check yours under **File > Preferences > Sketchbook location**. Restart the IDE afterwards. You should then have `~/Arduino/libraries/SCServo/SCServo.h`.

## 4. Serial port access

1. Plug the board in with a USB-C data cable and find its port:

   ```bash
   ls /dev/ttyUSB* /dev/ttyACM*
   dmesg | tail
   ```

   The port is usually `/dev/ttyUSB0` or `/dev/ttyACM0`. Do not pick `/dev/ttyS*` ports. Those are the PC's own serial ports (Waveshare's guide gives the same warning about COM1).

2. Allow your user to open serial ports. On Debian, Ubuntu and Fedora the group is `dialout`; on Arch-based distributions it is `uucp`:

   ```bash
   sudo usermod -a -G dialout $USER
   ```

   Log out and back in (or reboot), then check with `groups`.

3. If the port appears and disappears right after plugging in, the `brltty` braille service on some Ubuntu releases can grab USB serial chips. Check `dmesg` for `brltty`, and if it is the cause, remove it with `sudo apt remove brltty`.

## 5. Build and upload

1. Open `ServoDriver/ServoDriver.ino` (the folder name must match the `.ino` name, which it does).
2. Edit the **USER CONFIGURATION** block at the top: servo type and a unique `AP_SSID`. See the main [README](../README.md).
3. Set up **Tools**:
   - **Board:** esp32 > **ESP32 Dev Module**
   - **Port:** your `/dev/ttyUSB0` or `/dev/ttyACM0`
   - **Partition Scheme:** **Huge APP (3MB No OTA/1MB SPIFFS)**
   - **PSRAM:** leave it on *Disabled*. Waveshare's guide says to enable it, but this sketch does not use PSRAM, and I could not confirm that the board's ESP32 module has any. Enable it only if you want to match Waveshare's setup exactly, and set it back to Disabled if the board then fails to boot.
4. Click **Upload**. The upload worked if the output ends with `Leaving... Hard resetting via RTS pin...`.
5. Optional: open **Tools > Serial Monitor** at 115200 baud to see the boot output.

The board has an automatic download circuit, so you should not need to hold any button while uploading.

## Optional: build and upload from the command line

[`arduino-cli`](https://arduino.github.io/arduino-cli/latest/installation/) is useful when you flash several boards. After installing it, from the repo root:

```bash
URL=https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index --additional-urls $URL
arduino-cli core install esp32:esp32 --additional-urls $URL
arduino-cli lib install "Adafruit SSD1306" "Adafruit NeoPixel" ArduinoJson

# SCServo copied to ~/Arduino/libraries as in step 3

FQBN=esp32:esp32:esp32:PartitionScheme=huge_app
arduino-cli compile --fqbn $FQBN ServoDriver/ServoDriver
arduino-cli upload  --fqbn $FQBN -p /dev/ttyUSB0 ServoDriver/ServoDriver
```

Edit the servo type and `AP_SSID` in `ServoDriver.ino` before each board.

## Optional: flash a compiled binary with esptool

Waveshare's ESP32 Flash Download Tool is a Windows program. On Linux the equivalent is [esptool](https://docs.espressif.com/projects/esptool/):

```bash
pip install esptool
```

In the Arduino IDE, use **Sketch > Export Compiled Binary**. The build folder inside the sketch folder then contains a `*.ino.merged.bin`, which you flash at address 0:

```bash
esptool --chip esp32 --port /dev/ttyUSB0 --baud 921600 write_flash 0x0 ServoDriver.ino.merged.bin
```

Older esptool versions use `esptool.py` as the command name. Each binary contains that board's servo type and `AP_SSID`, so build one per board configuration. I have not checked the layout of Waveshare's prebuilt flash packages, so use those only with Waveshare's own tool.

## Troubleshooting

| Problem | Try |
|---|---|
| `Permission denied` on `/dev/ttyUSB0` | Add yourself to `dialout` (or `uucp`) and log in again (step 4) |
| No port appears | Use a USB-C **data** cable, check `dmesg`, and see the `brltty` note in step 4 |
| `Failed to connect to ESP32` | Try another cable or USB port, and lower **Tools > Upload Speed** to 115200 |
| `SCServo.h: No such file or directory` | The `SCServo` folder is not in `~/Arduino/libraries/`, or the IDE was not restarted (step 3) |
| Build error about `WritePos` or `WritePosEx` | See "Known issues" in the main [README](../README.md) |

## References

- [Waveshare ST3215 guide](https://www.waveshare.com/wiki/ST3215_Servo)
- [Espressif: installing the Arduino-ESP32 core](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html)
- [Arduino support: libfuse error](https://support.arduino.cc/hc/en-us/articles/8327482047772-If-you-get-an-dlopen-error-loading-libfuse-so-2-error)
- [Arduino forum: chrome-sandbox error on Ubuntu 24.04](https://forum.arduino.cc/t/chrome-sandbox-error-in-ide-2-3-in-ubuntu-24-04/1247330)

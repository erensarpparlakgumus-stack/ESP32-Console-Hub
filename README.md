# ESP32 Console Hub

ESP32-WROOM-32 handheld console and IoT hub firmware (v7.6.0), with the
matching v11 wiring schematic and telephone enclosure model.

## Files

- `firmware/ESP32_Console_Hub/` - Arduino sketch and bundled Peanut-GB header.
- `firmware/ESP32_Console_Hub_v7.6.0_firmware.bin` - prebuilt firmware image.
- `hardware/ESP32_Baglanti_Semasi_v11.png` - wiring schematic.
- `hardware/telephone.stl` - 3D-printable enclosure model.

## Build and flash

Open `firmware/ESP32_Console_Hub/ESP32_Console_Hub.ino` in Arduino IDE and
select **ESP32 Dev Module** (ESP32-WROOM-32) with the
**Huge APP (3MB No OTA/1MB SPIFFS)** partition scheme. The default 4MB
partition leaves too little room for this firmware. Install the Adafruit GFX,
Adafruit ST7735 and ArduinoJson libraries, then compile and upload.

The firmware generates and stores a unique 12-character access-point password
on first boot. Connect a serial monitor at 115200 baud to read the SSID and
password printed during startup. The password remains the same across reboots
while Preferences storage is available.

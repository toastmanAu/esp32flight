# esp32flight on the LilyGO T-Display-S3-Long

The full [esp32flight](../README.md) firmware with screens of its own for the
3.4" bar display, 640x180.

![Main screen, wide map, route map of a tracked flight](t-display-long.png)

*Simulator pictures with made-up traffic.*

## Hardware

LilyGO **T-Display-S3-Long**: ESP32-S3, 16 MB flash, 8 MB PSRAM, AXS15231B display.
The board comes with one of two touch chips, told apart at start. The one built
into the display (AXS15231B) is tested; the CST3530 is supported but untested.

## Build and flash

Needs [ESP-IDF](https://docs.espressif.com/projects/esp-idf/) 5.5, ImageMagick and
Node. The browser installer of the main project has no build for this board.

```sh
# once: airline logos, airports, flags, fonts
./tools/fetch_logos.sh
./tools/fetch_airports.sh
./tools/fetch_flags.sh
./tools/gen_fonts.sh

./tools/build_tdlong.sh -p /dev/ttyACM0 flash
```

This replaces what is on the board. To be able to go back, save it first:

```sh
esptool.py -p /dev/ttyACM0 read_flash 0 0x1000000 backup.bin
```

To have the USB connector on the other side, turn on "T-Display-S3-Long: rotate the
picture by 180 degrees" with `./tools/build_tdlong.sh menuconfig`, and flash again.

**Updates:** the board can announce new releases of the main project. Those files are
for other boards: do not install them here. Update with `build-tdlong/esp32flight.bin`,
over USB, or in the web panel after allowing updates in the settings on the display.

## Set up

1. The first start opens the settings. Pick your 2.4 GHz network, enter its password
   on the display and save.
2. Everything else is easier in the web panel, at `http://esp32flight.local` from the
   same network. It has no password until you set one there.
3. Enter your location. Without it the board guesses from your internet address, which
   can be a different city, with the wrong planes and possibly the wrong time.

## Use

| | |
|---|---|
| Swipe left or right, or press BOOT | next view: main screen, wide map, statistics |
| Tap the small radar | wide map |
| Tap an aircraft on the wide map, or a row of the list | select it |
| Tap empty space on the wide map | back to the main screen |
| Tap the flight details | route map; swipe to move it, + and - to zoom |
| Tap the airline logo | photo of the aircraft |
| Hold an aircraft, a row or the flight details | track that flight |
| Hold BOOT | screen off or on |

After 10 minutes without a touch the wide map becomes the screensaver, except while a
flight is tracked.

On the maps, the colour is the altitude and the selected aircraft is orange. Callsigns
are shown where there is room, for the nearest aircraft first.

## Track a flight

Hold a flight on the display, or enter it under "Track a flight" in the web panel: as on
the ticket (CX174), by its radio callsign (CPA174), or by registration. It can be
anywhere in the world.

- It stays first in the list, marked with an eye, with the aircraft near you below it.
- Out of range it sits at the edge of the map, in its direction.
- Out of reach of any receiver, such as over an ocean, it is moved along its route at
  its last speed, and shown with the time it was last seen. This needs a known route.
- "Not in sight yet" means no receiver has heard it since you chose it. It is looked
  for about once a minute.

Holding never stops or changes tracking. To do that, use the web panel or the settings
on the display. The web panel keeps the last flight: "Track" loads it again.

## If the touch goes wild

Phantom touches, or a keyboard that types by itself, can come from dirt: on our board
they stopped after dust was cleaned off its back.

## Data

The same services as the main project, [listed here](../README.md). Tracking asks
[adsb.fi](https://adsb.fi) first (personal, non-commercial use) and
[adsb.lol](https://adsb.lol) when that does not answer. Maps are
© [OpenStreetMap contributors](https://www.openstreetmap.org/copyright).

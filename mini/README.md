# esp32flight mini

A small flight radar for the round Sunton ESP32-2424S012: live aircraft around
you on a real map, on a 240x240 display. It is a separate, much smaller firmware
that borrows the fonts and geometry code of [esp32flight](../README.md).

![Radar on the dark and light map, flight details, route map, clock](docs/views.png)

*Simulator pictures with made-up traffic.*

## Hardware

Sunton **ESP32-2424S012** with touch: ESP32-C3, 4 MB flash, no PSRAM, GC9A01
display, CST816D touch. The pins are at the top of [`main/board.c`](main/board.c).

## Build and flash

Needs [ESP-IDF](https://docs.espressif.com/projects/esp-idf/) 5.5.

```sh
cd mini
idf.py -p /dev/ttyACM0 flash
```

This replaces what is on the board. To be able to go back, save it first:

```sh
esptool.py -p /dev/ttyACM0 read_flash 0 0x400000 backup.bin
```

## Set up

1. Scan the QR code on the display to join the board's own Wi-Fi. The password
   is new at every start.
2. The setup page opens by itself; if not, go to `http://192.168.4.1`.
3. Pick your 2.4 GHz network, enter its password and save.

The same page is later available on your home network, at the address the display
shows while starting. It has no password, so anyone on that network can change
the settings; it never shows the Wi-Fi password.

At the top is the **flight tracker**: enter a flight, as on the ticket (CX174) or
by its radio callsign (CPA174), and it is followed at once. The last one is
remembered, so if you lose it, "Track / reload" brings it back.

Below it are the **saved flights**, up to six, to switch between here or on the
display. With a date, a flight is followed by itself on that day: from an hour before
departure until half an hour after landing. Enter date and time as on the ticket, in the
local time of the airport it leaves from. The time may be left out, but it keeps the same
flight of the day before apart, which may still be in the air. A flight that is due takes
over from the one being followed. One that is over is removed a day later.

| Setting | |
|---|---|
| Radar range | 10 to 250 km. At 40 to 60 km there is less crowding |
| Units | feet and knots, or metres and km/h |
| Map | dark, light or off |
| Latitude, longitude | leave empty to be found by internet address, which can be many km out |

## Use

| | |
|---|---|
| Swipe left or right, or press BOOT | next view: radar, flight details, route, saved flights, clock |
| Tap an aircraft on the radar | select it for 30 seconds; otherwise the nearest is |
| Tap the flight details | next aircraft |
| Tap a saved flight | follow it; tap it again for its route. Drag the list up for more |
| Hold an aircraft, or its details, for a second | follow it (marked with an eye). To stop, use the settings page |
| Hold BOOT for 5 seconds | forget the Wi-Fi and set up again |

The top of the radar shows the number of aircraft in range (24+ when there are
more than it keeps) and the time. Aircraft are named where there is room, the
nearest first; the selected one is named at the bottom.

On the radar, the colour is the altitude, from green when low to violet at cruise.
Military aircraft are yellow (brown on the light map) and the selected one is
orange. The ring around the flight details is the progress along the route.

A followed flight stays selected wherever it goes, on the ground too, as long as
receivers somewhere hear it. Out of range it sits at the rim of the radar, in its
direction. Over oceans it can be "not in sight" for hours; it comes back by itself.

The route view shows the whole trip, the distance left and the time that takes at
the present speed. While a followed flight is not in sight, it is moved along the
route at its last speed, and the distance is marked with a "~". Only a followed
flight gets a map there: the nearest one changes too often to fetch one each time.

"offline" means there is no Wi-Fi; "no data" means the Wi-Fi works but the
aircraft services do not answer. Both clear by themselves.

## How it fits

- Aircraft are parsed one at a time as the answer arrives, and the nearest 24 are kept.
- Map tiles are unpacked row by row while they download, scaled to the radar and
  stored in flash, one map for the radar and one for the route. A new one is only
  fetched when the location, range, map style or followed route changes.

## Data

| | |
|---|---|
| Aircraft | [adsb.fi](https://adsb.fi), every 10 seconds (personal, non-commercial use); [adsb.lol](https://adsb.lol) as a stand-in |
| Routes | [adsbdb.com](https://www.adsbdb.com) |
| Map | © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright) |
| Location and time zone | [ip-api.com](https://ip-api.com); the time zone of a location you enter: [Open-Meteo](https://open-meteo.com) |

These services see your internet address, and the aircraft, map and time zone
services also the area you are looking at.

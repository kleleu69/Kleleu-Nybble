# Kleleu Nybble

Firmware for a Petoi **Nybble** robot cat on a **NyBoard V0_2**, with the RGB ultrasonic sensor mounted as its eyes.
It wanders around the house, avoids obstacles, and lies down to sleep after 10 minutes.

Based on [PetoiCamp/OpenCat-Quadruped-Robot](https://github.com/PetoiCamp/OpenCat-Quadruped-Robot) (OpenCat 2.0, MIT license).
The original upstream README is kept as [UPSTREAM_README.md](UPSTREAM_README.md).

## Hardware

| Item | Setting |
|------|---------|
| Robot | Petoi Nybble (`#define NYBBLE`) |
| Board | NyBoard V0_2: ATmega328P at 20 MHz, 30,720-byte flash limit, PCA9685 servo driver, I²C EEPROM at 0x50 |
| Serial | 57600 baud through the FTDI uploader |
| Eyes | Petoi RGB ultrasonic module: signal on **D6**, RGB LEDs on **D7** |
| IR remote | Receiver on D4 |
| I²C switch (SW2) | Set to **Ar** (Arduino) |

Turning on wander mode disables the gyro code to save flash, so there is no fall recovery.
NyBoard V0_x also has no battery-voltage detection.

## Wander and sleep behaviour (`src/wander.h`)

| Distance seen by the eyes | Action | Eye colour |
|---|---|---|
| more than 40 cm | Walk forward (`wkF`). Every 8–20 s it takes a random curve (`wkL`/`wkR`) to explore | green |
| 18–40 cm | Turn in place (`vtL`/`vtR`) until the path is clear | yellow |
| less than 18 cm | Meow, back up (`bk`) for 1.5 s, then turn in place | red |

- Wandering starts by itself 5 s after boot (`WANDER_AUTOSTART`).
- After **10 minutes without any user command** (`WANDER_SLEEP_MS`), the cat plays `rest`, shuts off the servos, dims its eyes to blue, and stops wandering.
- Any serial or IR command wakes it and gives you manual control, which stops wandering.
- `w` (serial) or **IR key 9** toggles wandering on/off. Turning it off makes the cat stand (`up`).
- Tunable values are at the top of `src/wander.h` and in `OpenCat.ino`: `WANDER_CLEAR_CM`, `WANDER_STOP_CM`, `WANDER_SLEEP_MS`, and the pins.

## IR remote keys ("Car MP3" 21-key remote)

| Key | Action | | Key | Action |
|---|---|---|---|---|
| CH− | rest, servos off | | 0 | gait: step in place |
| CH | forward | | 100+ | gait: crawl |
| CH+ | gyro off (no effect here) | | 200+ | gait: walk |
| ⏮ PREV | turn left | | 1 | gait: trot |
| ⏭ NEXT | stand up | | 2 | sit |
| ⏯ PLAY | turn right | | 3 | stretch (front legs out, rear up) |
| − VOL− | pause, servos off | | 4 | say hi |
| + VOL+ | backward | | 5 | push-ups |
| EQ | calibration pose | | 6 | pee (stands on 3 legs) |
| | | | 7 | wash face |
| | | | 8 | butt up |
| | | | 9 | **wander on/off** |

Choose a gait (0, 100+, 200+ or 1), then a direction (CH, PREV, PLAY or VOL+). Any key stops wandering and wakes the cat.

## Build and upload

1. In the Arduino IDE, install the NyBoard board package. Select **NyBoard (ATmega328P, 20 MHz)** and the FTDI COM port. Set the power jumper as Petoi's guide describes.
2. **Configure the board once:** comment out `#define MAIN_SKETCH` in `OpenCat.ino` and upload. Open the serial monitor at 57600 baud and follow the prompts:
   - reset joint offsets: **Y**
   - calibrate the IMU with the board lying flat: **Y**
   - the skills are then written to the I²C EEPROM
3. Uncomment `#define MAIN_SKETCH` and upload again. Program storage use is about 26 KB of 30 KB.
4. Calibrate the joints:
   - Send `c` to enter calibration posture.
   - Adjust a joint with `c<joint> <offset>`, for example `c8 5`.
   - Save with `s`.
   - Test with `ksit`, `kup`, `kwkF`.

### This cat's saved values

- **Joint offsets** (in the board's EEPROM): j0 +10, j1 +10, j8 −5, j9 −10, j10 +15, j11 +10, j12 +20, j13 +30, j14 −30, j15 −35, all others 0. Re-enter these with `c<joint> <offset>` and `s` if the EEPROM is ever reset.
- These include the change between the old firmware and OpenCat 2.0. The new `middleShift` adds ±10° on the thighs and ±30° on the shins.
- **If uploads hang** (COM6 sends only `0x00` and avrdude never syncs), the board is in a watchdog reset loop. Unplug USB *and* the battery for about 5 s, then retry.

## Serial commands

| Command | Action |
|---|---|
| `w` | Toggle wandering |
| `d` | Rest and shut off servos (sleep) |
| `kup`, `ksit`, `kwkF`, `kbk`, `kvtL`, … | Skills |
| `c`, `s`, `a` | Calibrate, save, abort |
| `?` | Model and version |

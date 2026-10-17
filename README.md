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

Turning on wander mode disables Petoi's full gyro code to save flash. A lightweight IMU reader in `src/wander.h` replaces it for capsize recovery (see below).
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

## Follow mode (IR key −, serial `f`)

The cat keeps a target (your hand, a person) about **30 cm** in front of its eyes (`FOLLOW_CM`, ±`FOLLOW_BAND`):

- farther than 36 cm: walks forward (green eyes)
- closer than 24 cm: backs up (red eyes)
- in between: stands still
- target lost (more than 120 cm away): turns in place to search, then waits

Press − again to stop. Any other key also stops it.

## Capsize recovery

When idle, wandering or following, the cat reads the MPU6050 every 100 ms. If its belly points less than about 0.4 g downward for 0.5 s, meaning it is on its side or on its back:

1. It plays Petoi's `rc` roll-over with a much stronger **tail swing** (joint 2) to lever itself up, then stands with `up`.
2. It alternates sides between attempts.
3. After 4 failed tries it gives up: purple eyes, meows, and rests.

Recovery is disabled after `d` (rest).

## Wider stride

`GAIT_SPAN_PERCENT` in `OpenCat.ino` (default 130) scales each joint's swing around its mean across a gait cycle. Gaits get 30% more stride and postures are unchanged. Set it to 100 to get Petoi's original gaits back.

## IR remote keys ("Car MP3" 21-key remote)

| Key | Action | | Key | Action |
|---|---|---|---|---|
| CH− | rest, servos off | | 0 | gait: step in place |
| CH | forward | | 100+ | gait: crawl |
| CH+ | gyro off (no effect here) | | 200+ | gait: walk |
| ⏮ PREV | turn left | | 1 | gait: trot |
| ⏭ NEXT | stand up | | 2 | sit |
| ⏯ PLAY | turn right | | 3 | stretch (front legs out, rear up) |
| − VOL− | **follow on/off** | | 4 | say hi |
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
3. Uncomment `#define MAIN_SKETCH` and upload again. Program storage use is about 28.7 KB of 30 KB.
4. Calibrate the joints:
   - Send `c` to enter calibration posture.
   - Adjust a joint with `c<joint> <offset>`, for example `c8 5`.
   - Save with `s`.
   - Test with `ksit`, `kup`, `kwkF`.

### This cat's saved values

- **Joint offsets** (in the board's EEPROM): j0 +10, j1 +10, j8 −5, j9 −10, j10 +15, j11 +10, j12 +20, j13 +30, j14 −30, j15 −35, all others 0. Re-enter these with `c<joint> <offset>` and `s` if the EEPROM is ever reset.
- These include the change between the old firmware and OpenCat 2.0. The new `middleShift` adds ±10° on the thighs and ±30° on the shins.
- **IMU offsets** (after `l` with the body level): 2122 −3497 1526 / 17 −38 45. Flat reading: 0 0 99.
- **If uploads hang** (COM6 sends only `0x00` and avrdude never syncs), the board is in a watchdog reset loop. Unplug USB *and* the battery for about 5 s, then retry.

## Serial commands

| Command | Action |
|---|---|
| `w` | Toggle wandering |
| `f` | Toggle follow mode |
| `v` | Print IMU id, offsets, accel (g×100, flat = `0 0 100`) and gyro (deg/s) |
| `l` | Re-level the IMU: put the cat's body level and still first. Saves the new offsets to EEPROM |
| `d` | Rest and shut off servos (sleep) |
| `kup`, `ksit`, `kwkF`, `kbk`, `kvtL`, … | Skills |
| `c`, `s`, `a` | Calibrate, save, abort |
| `?` | Model and version |

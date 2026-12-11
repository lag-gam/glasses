# Head-Tilt and Blink Glasses

EE 186 final project (Spec Rev 2). A Nucleo-L4R5ZI reads head tilt and both eyelids, decides the gesture, and sends mouse reports to a XIAO ESP32-C3. The ESP32 appears to the laptop as a normal Bluetooth mouse named **Gesture Glasses**.

The gesture logic does not touch hardware. `test/` drives it with simulated sensors, so the behavior can be checked on a laptop before anything is wired.

## Gestures

Defaults live in `firmware/stm32/app/config.h`.

| Gesture | What happens |
|---|---|
| Turn or nod the head | Cursor follows the rotation, like pointing with your nose. It stops when the head stops. Slow movement is fine (6 px per degree) and fast movement covers distance (up to 40 px per degree). |
| Eyes closed about half a second (350 to 900 ms) | Left click, sent when the eyes open. A short beep at 350 ms says it is armed. |
| Eyes closed about a second (900 ms to 1.8 s) | Right click, sent when the eyes open. A lower beep at 900 ms says it has switched to right. |
| Eyes closed 1.8 s | Toggle left-button drag. A left click also ends a drag. |
| Blink under 350 ms | Nothing. |
| Two blinks, at most 250 ms apart (off by default) | Double left click. |
| Three blinks (off by default) | Recenter the tilt-mode neutral pose. |
| Eyes closed 3.2 s (off by default) | Pause, or resume if paused. |
| Double nod | Toggle scroll mode. Tilt then drives the wheel and horizontal pan. |
| Head shake, or a short press of B1 | Pause or resume. |
| Hold B1 for 1.2 s, or type `c` | Calibrate. 2 s eyes open looking ahead, then 2 s eyes closed. |

The cursor freezes while the eyes are closed, so a click does not move the pointer. The first 0.5 s of IMU data at boot becomes a temporary neutral pose.

The cursor uses the gyro, so the pose the head rests in does not matter and a still head never drifts. Left and right are measured around gravity, which works however the IMU is mounted. Up and down need one more axis: type `n` and look up once, and the firmware learns it from that movement. The axis used at power-up is `PTR_LEFT_X/Y/Z` in `config.h`, and `y` flips it if up and down are reversed. Gyro bias is re-estimated whenever the IMU is still for a second. Ear-to-shoulder tilt does nothing. The older tilt control (hold a tilt to keep the cursor moving, 4° dead zone, up to 1400 px/s at 25°) is still there behind `t`, and it is the one that needs the axis map in `config.h`.

Blinks are detected as a pulse away from each eye's resting level, in either direction, so there is no calibration step in normal use. Each sensor is handled on its own. Its resting level is followed with a time constant of about 0.3 s and its noise is measured while the eye is open. A pulse starts when the signal leaves the resting level by four times the noise, and at least 6 counts, and ends when it falls back to half of its own peak. The last six pulse heights are kept, and the second largest is taken as that sensor's blink size, which follows the sensor when it shifts and ignores one outsized jolt. A pulse counts as a closure when it reaches 60% of that size within 150 ms. The LED is purple until one sensor has seen two pulses and a beep marks the moment. A closure that lasts over 4 s is treated as the sensor having moved, and the resting level is reset. The button calibration still works, and once it has run the blink size stays fixed until the next power-up.

The last three rows are switched on with `o` on the console. "Eyes closed" means either sensor sees a closure, so a click does not depend on telling the eyes apart or on both sensors working. A closure is ignored if the head turned faster than 30°/s during it, because that is usually the frame shifting on the face.

## Layout

```
shared/proto.{h,c}                UART frames between the two boards
firmware/stm32/app/               gesture logic (no hardware calls)
  config.h                        every threshold and timing
  eye.c                           blink pulses and timed closures
  head.c                          tilt, cursor, nod, shake
  app.c                           armed / paused / calibrating
firmware/stm32/hw/                NUCLEO-L4R5ZI drivers and main loop
firmware/stm32/STM32CubeIDE/     CubeIDE project for that firmware
firmware/esp32c3/gesture_mouse/   XIAO ESP32-C3 BLE HID mouse
test/                             simulated sensor tests
```

Interrupts only set flags. The main loop does the work and sleeps with `__WFI` between SysTicks. If the MPU-6050 interrupt wire is missing, the loop polls the IMU at 50 Hz so the cursor still works.

| Source | Rate | Path |
|---|---|---|
| MPU-6050 INT (PE7) | 100 Hz | I2C1 burst of 14 bytes, then `app_on_imu` |
| Eye sensors (PA3, PC0) | 200 Hz | TIM6 starts an ADC1 scan, 16x oversampled. Every 50 ms, 10 pairs go to `app_on_eyes` |
| B1 (PC13) | edge | 30 ms debounce, then `app_on_button` |
| ESP32 (USART2, PD5/PD6) | on change, and every 500 ms | `PKT_LINK` sets linked or not linked |
| ST-LINK console (LPUART1) | when you type | commands below |

A frame is `0xA5`, type, length, payload, CRC-8/ATM. The STM32 sends mouse reports and a ping. The ESP32 sends whether a host is connected. `shared/proto.*` is the source; the copies in the ESP32 sketch have to be updated by hand if that file changes.

## LED

| State | Color |
|---|---|
| No ESP32 link | Blue, blinking |
| Armed, eyes not learned yet | Purple |
| Armed, cursor mode | Green |
| Scroll mode | Cyan |
| Paused | Red |
| Calibrating, and linked | Yellow, blinking |

Blue overrides every other color, including calibration yellow. Pair first, then calibrate, or listen for the beeps.

## Build and test on a laptop

```
make -C test
```

The tests cover blinks, timed left and right clicks, the cue beeps, drag, the tilt speed curve and dead zone, double nod and scroll direction, shake pause, button pause, the multi-blink extras, button calibration, learning blink size from small and large signals, a single working sensor, drift, closures during head movement, the link-timeout LED, protocol framing, and pointer mode on a tilted, biased and re-mounted IMU. All 80 checks pass.

## Build the STM32 firmware

Command line, from `firmware/stm32`. Needs `arm-none-eabi-gcc` and `git`. STM32CubeIDE's bundled compiler works too.

```
./fetch_deps.sh       # clones the ST HAL and CMSIS into ./deps
make                  # build/glasses.elf, .bin, .hex
make flash            # st-flash or STM32_Programmer_CLI
```

The command-line build is about 41 KB of flash and 12 KB of RAM.

STM32CubeIDE: run `./fetch_deps.sh` first, then import `firmware/stm32/STM32CubeIDE`. The project is the NUCLEO-L4R5ZI. `board.c` configures every peripheral, so there is no `.ioc` file.

## Build the ESP32-C3 bridge

1. Arduino IDE: add the Espressif boards (esp32 core 3.x) and select **XIAO_ESP32C3**.
2. Library Manager: install **NimBLE-Arduino** 2.x.
3. Open `firmware/esp32c3/gesture_mouse/gesture_mouse.ino` and flash it over USB-C.
4. Unplug the USB-C cable before wiring the XIAO to the Nucleo's 3V3. Both at once back-feeds the Nucleo rail.
5. Pair **Gesture Glasses** like any Bluetooth mouse.

## Debug console

Plug CN1 into a laptop and open the ST-LINK serial port at 115200 8N1.

| Key | Action |
|---|---|
| `h` | help |
| `r` | 50 Hz CSV: `t, ax, ay, az, gx, gy, gz, eyeL, eyeR, pitch, roll, closeL, closeR, gate, mode` |
| `s` | state, angles, eye levels, I2C and link error counts |
| `p` | pause / resume |
| `c` | calibrate |
| `m` | toggle cursor / scroll mode |
| `z` | recenter the neutral head pose (tilt mode) |
| `t` | toggle pointer / tilt mode |
| `n` | learn the up/down axis: press, then look up once |
| `y` | flip up/down |
| `e` | 200 Hz eye stream: `E,left,right` |
| `o` | switch the multi-blink and long-close gestures on or off |
| `b` | test beep |

Angles in the CSV are tenths of a degree. `closeL` and `closeR` are percent closed: 0 is the calibrated open level and 100 is closed. The classifier calls an eye closed above 60 and open again below 40.

## Bring-up

1. Flash the STM32 with nothing attached. Expect a beep, the help text, and `MPU-6050 not responding`. The LED blinks blue.
2. Add the MPU-6050 (SCL PB8, SDA PB9, INT PE7, 3V3). Reset and check `WHO_AM_I=0x68`. Press `r` and tilt.
3. Set the axis mapping in `config.h`. With your head level, the accel axis near +16384 is UP. Look down: the axis that goes negative is FWD. Rebuild if the console warns that the mapping is not a proper rotation.
4. Add the eye sensors. Watch `eyeL` and `eyeR` while blinking; a few hundred counts of change is enough. Blink twice and the LED leaves purple.
5. Add the ESP32-C3 and pair it. The LED goes green.
6. Add the LED (PE9 red, PE11 green, PE13 blue) and the piezo (PA4). Check each color and `b`.

## Where the work stands

Phases 1–7 are on `main`: the UART frame, the eye classifier, head tracking, the state machine and host tests, the Nucleo drivers, the ESP32 bridge, and this CubeIDE project.

Still open, and not yet run on hardware:

- [Phase 8: bring-up on the Nucleo](https://github.com/lag-gam/glasses/issues/1)
- [Phase 9: IMU axis map and pitch direction](https://github.com/lag-gam/glasses/issues/2)
- [Phase 10: tune the thresholds from the debug stream](https://github.com/lag-gam/glasses/issues/3)
- [Phase 11: keep calibration across power-off](https://github.com/lag-gam/glasses/issues/4)

Every number in `config.h` is a starting point. The ESP32 sketch matches the NimBLE-Arduino 2.x API and has not been compiled in this tree.

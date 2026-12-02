# Head-Tilt and Blink Glasses: firmware

EE 186 final project (Spec Rev 2). Two firmwares plus host tests:

```
shared/proto.{h,c}          UART framing between the two boards
firmware/stm32/app/         gesture logic, no hardware calls (tested on a laptop)
  config.h                  every threshold and timing, tune here
  eye.c                     blink / wink / both-eyes-hold classifier
  head.c                    complementary filter, tilt -> cursor, nod / shake
  app.c                     state machine: armed / paused / calibrating, clicks, drag, LED
firmware/stm32/hw/          NUCLEO-L4R5ZI drivers and main loop (HAL)
firmware/esp32c3/gesture_mouse/   XIAO ESP32-C3 BLE HID mouse (Arduino)
test/                       simulated sensor tests for the app logic
```

## How it fits together

| Source | Rate | Path |
|---|---|---|
| MPU-6050 INT (PE7) | 100 Hz | EXTI flag, I2C1 burst read of 14 B, `app_on_imu` |
| Eye sensors (PA3, PC0) | 200 Hz | TIM6 TRGO starts ADC1 scan (16x oversampled), DMA ping-pong, every 50 ms 10 pairs go to `app_on_eyes` |
| B1 (PC13) | edge | EXTI flag, 30 ms debounce, `app_on_button` |
| ESP32 (USART2) | 2 Hz | `PKT_LINK` sets linked / not linked |

Interrupts only set flags. Everything else runs in the main loop, which sleeps with `__WFI` between SysTicks. If the MPU INT wire is missing, the loop falls back to polling the IMU at 50 Hz so the cursor still works.

## Gestures (defaults in `config.h`)

- **Cursor**: tilt relative to the calibrated neutral pose. 4° dead zone, speed curve up to 1400 px/s at 25°.
- **Left / right click**: one eye closed for 180 ms while the other stays open. Fires while the eye is still closed, so it feels immediate.
- **Blink rejection**: both eyes closing within 80 ms of each other never clicks. Blinks under 250 ms are logged as blinks; longer ones up to 600 ms do nothing.
- **Drag**: both eyes closed together for 600 ms toggles the left button. A left wink also ends a drag.
- **Scroll mode**: double nod (down-up-down-up within 1.1 s, each swing above 90 dps). Tilt then drives the wheel and horizontal pan.
- **Pause**: head shake (3 alternating yaw swings within 1 s) or a short B1 press.
- **Calibrate**: hold B1 for 1.2 s, or type `c` on the console. Beep, then 2 s eyes open looking straight ahead; low beep, then 2 s eyes closed; high beep means done. A long low tone means the open and closed eye levels were too close (sensor too far from the lid) and the old eye calibration is kept. The head pose and gyro bias are updated either way.
- The cursor freezes while an eye is closed and for 300 ms after a fast head movement, so clicks and nods do not drag the pointer.

At boot the first 0.5 s of IMU data becomes the neutral pose, so the cursor is usable before calibrating. Eye thresholds need a calibration.

## Building the STM32 firmware

Command line (needs `arm-none-eabi-gcc` and `git`):

```
cd firmware/stm32
./fetch_deps.sh       # clones ST HAL + CMSIS into ./deps
make                  # build/glasses.elf, .bin, .hex
make flash            # st-flash or STM32_Programmer_CLI
```

Current size: about 42 KB flash and 12 KB RAM.

In STM32CubeIDE: create a new empty STM32 project for the NUCLEO-L4R5ZI, answer **No** to "initialize peripherals with default mode", delete the generated `main.c`, `stm32l4xx_it.c`, `stm32l4xx_hal_msp.c` and `stm32l4xx_hal_conf.h`, copy in `app/`, `hw/*.c/h` (not the startup `.s`, CubeIDE has its own) and `shared/proto.{c,h}`, and add `app` and `shared` to the include paths. `board.c` does all peripheral setup, so no `.ioc` configuration is needed.

## Building the ESP32-C3 bridge

1. Arduino IDE: add the Espressif boards (esp32 core 3.x), select **XIAO_ESP32C3**.
2. Library Manager: install **NimBLE-Arduino** 2.x.
3. Open `firmware/esp32c3/gesture_mouse/gesture_mouse.ino`, flash over USB-C.
4. **Unplug the USB-C cable before wiring the XIAO to the Nucleo's 3V3.** Both at once back-feeds the Nucleo rail.
5. On the laptop, pair with "Gesture Glasses" like any Bluetooth mouse.

If you edit `shared/proto.*`, copy the files into the sketch folder again.

## Debug console

Plug CN1 into a laptop instead of the power bank, open the ST-LINK COM port at 115200 8N1.

| Key | Action |
|---|---|
| `h` | help |
| `r` | toggle 50 Hz CSV stream: `t, ax, ay, az, gx, gy, gz, eyeL, eyeR, pitch, roll, closeL, closeR, gate, mode` (raw counts; angles in 0.1°; closure in %) |
| `s` | status: state, angles, eye levels, I2C/link error counts |
| `p` / `c` / `m` / `b` | pause, calibrate, toggle scroll mode, test beep |

Paste the CSV into a spreadsheet or Python to choose thresholds. `closeL` / `closeR` are what the blink classifier sees: 0 is your calibrated open level and 100 is closed. It calls the eye closed above 60 and open again below 40.

## Bring-up order

1. Flash the STM32 with nothing attached. Expect a beep, the help text on the console, and "MPU-6050 not responding". LED blinks blue because there is no ESP yet.
2. Add the MPU-6050. Reset and check `WHO_AM_I=0x68`. Press `r` and tilt.
3. **Set the axis mapping** in `config.h` (instructions in the file). With your head level, the UP axis reads about +16384 (1 g). Rebuild. If the console prints the "not a proper rotation" warning, flip one sign.
4. Add the eye sensors. Watch `eyeL` / `eyeR` while blinking: you want a few hundred counts of change at least. Then calibrate.
5. Add the ESP32-C3 and pair it. The LED goes green.
6. Add the LED and buzzer and check every colour in the spec table.

## Tests

```
make -C test
```

These tests drive `app.c` with simulated eye and IMU signals: blinks (including a staggered one), winks, twitches, drag, the speed curve, the dead zone, double nod and scroll direction, shake pause, button pause, calibration with sensors whose output rises on closure, a failed calibration, the link timeout LED, and protocol framing with corrupted bytes. All 39 checks pass. They also pass under AddressSanitizer and UBSan.

## Not verified yet

- Nothing has run on real hardware. Every threshold in `config.h` is a starting point.
- The STM32 build compiles and links against the ST HAL with no warnings in project code. The ESP32 sketch is checked against the NimBLE-Arduino 2.6 API but has not been compiled here.
- Calibration lives in RAM, so it is lost at power-off. Saving it to a flash page is the natural next step.
- The spec says blue (not linked) overrides every other colour, calibration yellow included. The code follows the spec, so calibrate after pairing, or listen for the beeps.

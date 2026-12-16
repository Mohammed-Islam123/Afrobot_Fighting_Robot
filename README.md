# Afrobot Fighting Robot

Firmware for a fighting robot. An ESP32-S3 reads a FlySky radio receiver and drives a hoverboard motor board over UART. One GPIO output switches the weapon.

## How it works

```
FlySky transmitter --radio--> receiver --PWM, i-BUS or SBUS--> ESP32-S3 --UART--> hoverboard board --> wheels
                                                                    |
                                                                    +--GPIO 14--> weapon
```

The program is one loop in `src/main.cpp`.

1. Ask `rcRead()` (in `src/rc_input.cpp`) for a new frame. It returns the throttle, steering and weapon channel values, or nothing if no valid frame arrived.
2. Convert throttle and steering to values from -1000 to +1000. Sticks inside the deadzone count as 0.
3. Check the signal. It is good only if a valid frame has arrived at least once and the last one is less than 500 ms old.
4. Set the weapon pin. It is HIGH only when the signal is good and the weapon channel is at or below its threshold. Otherwise it is LOW.
5. Every 10 ms, send one frame to the hoverboard with the steer and speed values. When the signal is not good, it sends steer 0 and speed 0. It keeps sending, because the hoverboard firmware cuts the motors if frames stop.

The hoverboard firmware mixes speed and steer into left and right wheel speeds. The ESP32 does no wheel mixing.

## Radio modes

The mode is chosen at build time by the PlatformIO environment. Only that mode's code is compiled.

| Environment | Receiver output | Wires | Input pins | Raw range | Weapon ON at or below | Library |
|---|---|---|---|---|---|---|
| `esp32s3-pwm` | PWM, one wire per channel | 3 signal | throttle 4, steering 5, weapon 6 | 1000 to 2000 us | 1500 | none, GPIO interrupts |
| `esp32s3-ibus` | i-BUS (FS-X6B) | 1 signal | RX 16 | 1000 to 2000 | 1500 | IBusBM |
| `esp32s3-sbus` | SBUS (FS-iA6B) | 1 signal | RX 16 | 200 to 1800 | 1000 | bolderflight SBUS |

Serial modes read channels 2, 4 and 6 for throttle, steering and weapon. In PWM mode, the receiver output you connect to each pin decides the channel, so wire your throttle, steering and weapon channels to pins 4, 5 and 6.

The FS-X6B documents PWM, PPM and i-BUS outputs, and no SBUS. Use PWM or i-BUS with it.

## Failsafe

The robot stops the wheels and switches the weapon off when any of these is true.

- Power-up, until the first valid frame arrives.
- No valid frame for 500 ms (`SIGNAL_TIMEOUT_MS`).
- SBUS only. The receiver sets its failsafe flag, which counts as no valid frame.
- PWM only. A pulse is outside 800 to 2200 us, which also counts as no valid frame.

i-BUS and PWM have no failsafe flag. If the receiver keeps sending the last values when the radio drops, the robot would keep moving. Set failsafe in the transmitter: throttle and steering centered, and the weapon channel on its OFF side (above the weapon threshold). Then run bench check 6.

## Files

| File | Purpose |
|---|---|
| `src/config.h` | Every tunable value. Edit this file, not the code. |
| `src/main.cpp` | Stick conversion, failsafe, weapon, send loop. Same for every mode. |
| `src/rc_input.h`, `src/rc_input.cpp` | Radio input for the three modes behind one function, `rcRead()`. |
| `src/hoverboard.h`, `src/hoverboard.cpp` | UART driver. `send(steer, speed)` writes one frame. |
| `platformio.ini` | One environment per radio mode, plus a debug environment for each. |

## Settings in `src/config.h`

| Setting | Default | Meaning |
|---|---|---|
| `RC_MODE` | set by the environment | 1 SBUS, 2 i-BUS, 3 PWM. Do not edit. |
| `RC_RX_PIN` | 16 | Receiver signal pin in SBUS and i-BUS modes. |
| `PWM_THROTTLE_PIN`, `PWM_STEERING_PIN`, `PWM_WEAPON_PIN` | 4, 5, 6 | Signal pins in PWM mode. |
| `HOVER_RX_PIN`, `HOVER_TX_PIN` | 18, 8 | UART pins to the hoverboard board. TX goes to the board RX. |
| `WEAPON_PIN` | 14 | Weapon output. |
| `CH_THROTTLE`, `CH_STEERING`, `CH_WEAPON` | 2, 4, 6 | Transmitter channel numbers in SBUS and i-BUS modes, counted from 1. |
| `RC_MIN`, `RC_MAX` | per mode | Raw range mapped to full stick travel. |
| `WEAPON_ON_MAX_RAW` | per mode | The weapon is ON while its raw value is at or below this. |
| `SBUS_INVERTED` | true | SBUS only. Set false only for a non-inverted source. |
| `PWM_VALID_MIN_US`, `PWM_VALID_MAX_US` | 800, 2200 | PWM pulses outside this window are rejected. |
| `SIGNAL_TIMEOUT_MS` | 500 | Time without a valid frame before the robot stops. |
| `SPEED_LIMIT`, `STEER_LIMIT` | 1000, 1000 | Maximum command sent to the hoverboard. Lower them for testing. |
| `STICK_DEADZONE` | 50 | Dead band on the -1000 to 1000 scale (5% of travel). |
| `STEER_SIGN` | 1 | Set to -1 if the robot turns the wrong way. |
| `SEND_INTERVAL_MS` | 10 | Time between hoverboard frames. |
| `HOVER_BAUD` | 115200 | Hoverboard UART speed. Must match the board firmware. |

## Hoverboard protocol

The board must run the hoverboard-firmware-hack-FOC firmware with `VARIANT_USART` (the copy in `SAHM/resources`). The ESP32 sends 8 bytes, little endian, at 115200 baud, 8N1.

| Bytes | Field | Value |
|---|---|---|
| 0-1 | start | `0xABCD` |
| 2-3 | steer | -1000 to 1000 |
| 4-5 | speed | -1000 to 1000 |
| 6-7 | checksum | start XOR steer XOR speed |

The ESP32 does not read the feedback frames the board sends back.

## Wiring

| From | To |
|---|---|
| Receiver signal (PWM channels, or the i-BUS or SBUS output) | ESP32-S3 pins from the table above |
| ESP32-S3 GPIO 8 | Hoverboard board RX (sensor cable) |
| ESP32-S3 GPIO 18 | Hoverboard board TX (sensor cable) |
| ESP32-S3 GPIO 14 | Weapon driver input |
| All grounds | Common ground |

- Receiver signals are usually at the receiver supply voltage (often 5 V). The S3 pins take 3.3 V. Measure the signal, and use a voltage divider (for example 2.2k and 3.3k) or a level shifter on every signal wire.
- Do not use GPIO 0, 3, 45 or 46 (strapping), GPIO 19 or 20 (USB), or GPIO 26 to 37 (flash and PSRAM) on the ESP32-S3.

## Transmitter setup (FlySky)

1. Bind the receiver to the transmitter.
2. For i-BUS or SBUS, set the transmitter Output mode (System, RX Setup, Output mode) to the matching serial output.
3. Check that the three channels move as expected: throttle, steering and the weapon switch.
4. Set failsafe as described above.

## Build and upload

Needs PlatformIO. Use the environment that matches your wiring.

```bash
pio run -e esp32s3-pwm                 # build
pio run -e esp32s3-pwm -t upload       # flash over the USB port
pio device monitor                     # serial monitor, 115200 baud
```

The first build of the i-BUS or SBUS environment downloads its library into `.pio/libdeps`. On Linux the SBUS header is `sbus.h`, in lower case.

## Debug mode (see every channel)

Use it to find which transmitter control feeds which channel, and to check the radio link before the robot is wired up.

| Environment | Channels printed |
|---|---|
| `esp32s3-ibus-debug` | 14 |
| `esp32s3-sbus-debug` | 16 |
| `esp32s3-pwm-debug` | 3 (the wired pins 4, 5 and 6, shown as `CH1` to `CH3`) |

Debug builds are monitor only. They never send frames to the hoverboard, they never open its UART, and the weapon pin stays LOW. A normal upload contains no debug code.

Upload a debug build, for example `pio run -e esp32s3-ibus-debug -t upload`. The ESP32 then prints these lines 20 times a second at 115200 baud:

```
>CH1:1500
>CH2:1000
...
>speed:0
>steer:0
>weapon:0
>signalOk:1
```

`CH1` and up are the raw channel values, so move one control and watch which `CH` changes. `speed`, `steer` and `weapon` show what the robot would do with the current sticks. `signalOk` is 0 when no valid frame has arrived for 500 ms.

To plot the lines, install the Teleplot extension in VS Code, open its panel, choose the ESP32 serial port at 115200 baud and connect. It draws one graph per `>name:value` name. The `>name:value` line format is what Teleplot reads, so keep it if you add prints.

## Bench checklist before a fight

Test with the wheels off the ground.

1. Power up with the transmitter off. The wheels must not move and the weapon must stay off.
2. Turn the transmitter on with the sticks centered. The wheels must stay still.
3. Push throttle forward, then back. The robot must go forward, then reverse.
4. Steer right. The robot must turn right. If not, set `STEER_SIGN` to -1.
5. Flip the weapon switch. The weapon pin must follow it as described above.
6. Turn the transmitter off while driving and with the weapon on. The wheels and weapon must stop within about 500 ms.
7. If nothing responds in SBUS mode, set `SBUS_INVERTED` to false and test again.

## Known limits

- No smoothing. Throttle changes reach the motors instantly.
- The weapon is ON when its channel is at or below the threshold, so the low half of the channel starts the weapon. Which physical switch position that is depends on how the weapon channel is set up in the transmitter.
- Only the ESP32-S3 pin map exists. The classic ESP32 needs different pins, because GPIO 8 is flash there.
- Compile tested only. Nothing has run on the robot yet.

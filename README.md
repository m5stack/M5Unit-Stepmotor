# M5Unit-Stepmotor

## Overview

Unit Stepmotor is a compact I2C stepper gear motor unit with a 1:64 reduction ratio.
It supports multiple motion control modes, including speed control, position control, and encoder-based operation.
The device provides precise control of motor speed, target position, rotation turns, and angle, with real-time feedback for motor state, encoder value, RPM, position, turns, and angle.
It includes homing, stall protection, configurable calibration and driver modes, and position PID adjustment for more reliable motion control.
Integrated dual red indicator LEDs are available for status indication or user-defined interaction.
It is suitable for applications such as robotics, automation mechanisms, positioning platforms, and compact motion-control projects.

### SKU: U241

## Serial example

[Open the example](examples/unit_stepmotor_test/unit_stepmotor_test.ino) on an M5Stack Core ESP32.
Connect SDA to GPIO 21 and SCL to GPIO 22. The example uses address `0x60` at 100 kHz and a 115200 baud serial monitor.

**Keep the shaft clear before resetting the board.** The example homes the motor automatically.
By default it then moves two turns at up to 12 RPM. Set `TEST_MODE` to `TEST_SPEED_MODE` for continuous rotation at 12 RPM.
If you change the position or speed, allow enough time in `POSITION_TIMEOUT_MS` for the move.

For motion decisions, use `getMotorState(&state)` and `getMotorErrorCode(&error)` and check their return values.
The legacy no-argument getters return zero on I2C failure. `startMotorHoming()` confirms the write only;
check the motor state and error code before starting the next move.

## I2C Idle Sleep

Firmware V1 supports I2C idle sleep. Access the current I2C address to wake the unit.
Register `0x03` is a one-byte timeout in seconds: `0` disables idle sleep. The value is RAM-only
and is not stored by `0xF0`; it returns to `0` after reset. It can be written in any motor state,
including while the motor is running; the idle timer starts only after the motor stops and all
other sleep conditions are met. Frequent polling prevents sleep. If the shaft moves during sleep,
home or recalibrate before using absolute positions.

```cpp
unit.setI2CIdleSleepTimeout(5);  // 5 s idle timeout, RAM only

uint8_t timeout = 0;
if (unit.getI2CIdleSleepTimeout(&timeout)) {
    Serial.printf("I2C idle sleep timeout: %u s\r\n", timeout);
}
```

## Encoder LED Power

Register `0x04` controls the photoelectric encoder LED power: `1` enables the LED and `0`
disables it. The setting is RAM-only and is not stored by `0xF0`; it returns to `1` after reset.
The firmware accepts `0x04=0` only while the motor is `Ready`, not homing or calibrating, and both
the Speed and Position speed commands are zero. Disabling the LED stops stepper output and
disconnects the motor phases.

While `0x04=0`, the firmware ignores non-zero Speed or Position commands and homing requests. It
still accepts writing zero to those command registers. Encoder mode is independent of the LED
switch and can be entered, kept, or left while the LED is off, but encoder readings and positions
are invalid without the photoelectric feedback. Ignored writes are ACKed normally, so read back the
corresponding registers to confirm whether a command took effect. Register `0x0C` remains the normal
Ready/Running/Homing/Error state; there is no separate OFF state.

Entering I2C idle sleep temporarily disables the LED and restores the register value after wake-up.
If the output shaft moved while the LED was off, re-enable the LED and rerun homing or calibration.

```cpp
if (!unit.setEncoderLedPower(0)) {
    // Motor is not ready, I2C failed, or readback did not match the request.
}

uint8_t enabled = 0;
if (unit.getEncoderLedPower(&enabled)) {
    Serial.printf("Encoder LED power: %u\r\n", enabled);
}
```

## LED State Hold

Register `0x87` selects whether the two user-controlled LEDs keep their state while the device is
in I2C idle sleep. `1` keeps the state selected by `0x84`/`0x85`; `0` turns both LEDs off before
entering sleep. The setting only applies in user LED mode (`0x86=1`); in system LED mode both LEDs
always turn off during sleep. The value is RAM-only and is not stored by `0xF0`.

```cpp
unit.setLedMode(LED_USER_DEFINED);
unit.LedSetState(LED_RED_1, 1);
unit.LedSetState(LED_RED_2, 0);
if (!unit.setLedStateHold(1)) {
    // I2C failed or readback did not match the request.
}
```

## License

- [m5unit-stepmotor- MIT](LICENSE)

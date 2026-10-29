/*
 *SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 *SPDX-License-Identifier: MIT
 */

#include "Arduino.h"
#include "unit_stepmotor.h"

M5UnitStepMotor stepmotor;

enum UnitStepmotorTestMode {
    TEST_SPEED_MODE,
    TEST_POSITION_MODE,
};

static const UnitStepmotorTestMode TEST_MODE       = TEST_POSITION_MODE;
static const uint8_t I2C_ADDR                      = UNIT_STEPMOTOR_ADDR;
static const uint8_t I2C_SDA                       = 21;
static const uint8_t I2C_SCL                       = 22;
static const long I2C_FREQ                         = 100000;
static const int16_t TEST_RPM                      = 12;
static const int32_t TEST_POSITION_TURN            = 2;
static const uint16_t TEST_POSITION_ANGLE          = 0;
static const uint32_t PRINT_INTERVAL_MS            = 500;
static const uint8_t CONFIG_VERIFY_RETRY_COUNT     = 5;
static const uint16_t CONFIG_VERIFY_RETRY_DELAY_MS = 0;

static const char *motorStateName(MotorState_t state)
{
    switch (state) {
        case MOTOR_READY:
            return "READY";
        case MOTOR_RUNNING:
            return "RUNNING";
        case MOTOR_HOMING:
            return "HOMING";
        case MOTOR_ERROR:
            return "ERROR";
        default:
            return "UNKNOWN";
    }
}

static const char *motorErrorName(MotorErrorCode_t error)
{
    switch (error) {
        case ERR_NON:
            return "NONE";
        case ERR_JAM:
            return "JAM";
        case ERR_OVER_RANGE:
            return "OVER_RANGE";
        default:
            return "UNKNOWN";
    }
}

static const char *motorModeName(MotorMode_t mode)
{
    switch (mode) {
        case SPEED_MODE:
            return "SPEED";
        case POSITION_MODE:
            return "POSITION";
        case ENCODER_MODE:
            return "ENCODER";
        default:
            return "UNKNOWN";
    }
}

static const char *motorDriverModeName(MotorDriverMode_t mode)
{
    switch (mode) {
        case MOTOR_1PHASE:
            return "1PHASE";
        case MOTOR_2PHASE:
            return "2PHASE";
        case MOTOR_HALF_PHASE:
            return "HALF_PHASE";
        default:
            return "UNKNOWN";
    }
}

static const char *motorCalibrationModeName(MotorCalibrationMode_t mode)
{
    switch (mode) {
        case MOTOR_RELATIVE_MODE:
            return "RELATIVE";
        case MOTOR_ABSOLUTE_MODE:
            return "ABSOLUTE";
        case MOTOR_MEMORY_MODE:
            return "MEMORY";
        default:
            return "UNKNOWN";
    }
}

static void printMotorState(const char *prefix)
{
    MotorState_t state     = stepmotor.getMotorState();
    MotorErrorCode_t error = stepmotor.getMotorErrorCode();

    Serial.printf("%s state=%s(%d), error=%s(%d)\r\n", prefix, motorStateName(state), state, motorErrorName(error),
                  error);
}

static bool verifyMotorModeConfig(MotorMode_t expectedMotorMode, MotorDriverMode_t expectedDriverMode,
                                  MotorCalibrationMode_t expectedCalibrationMode)
{
    MotorMode_t actualMotorMode                  = stepmotor.getMotorMode();
    MotorDriverMode_t actualDriverMode           = stepmotor.getMotorDriverMode();
    MotorCalibrationMode_t actualCalibrationMode = stepmotor.getMotorCalibrationMode();

    for (uint8_t i = 0; i < CONFIG_VERIFY_RETRY_COUNT; i++) {
        if (actualMotorMode == expectedMotorMode && actualDriverMode == expectedDriverMode &&
            actualCalibrationMode == expectedCalibrationMode) {
            break;
        }

        actualMotorMode       = stepmotor.getMotorMode();
        actualDriverMode      = stepmotor.getMotorDriverMode();
        actualCalibrationMode = stepmotor.getMotorCalibrationMode();
    }

    bool motorModeOk       = (actualMotorMode == expectedMotorMode);
    bool driverModeOk      = (actualDriverMode == expectedDriverMode);
    bool calibrationModeOk = (actualCalibrationMode == expectedCalibrationMode);
    bool allOk             = motorModeOk && driverModeOk && calibrationModeOk;

    Serial.printf(
        "Motor mode config verify: %s\r\n"
        "  motor mode: expected=%s(%d/0x%02X), read=%s(%d/0x%02X), %s\r\n"
        "  driver mode: expected=%s(%d/0x%02X), read=%s(%d/0x%02X), %s\r\n"
        "  calibration mode: expected=%s(%d/0x%02X), read=%s(%d/0x%02X), %s\r\n",
        allOk ? "OK" : "FAIL", motorModeName(expectedMotorMode), expectedMotorMode, (uint8_t)expectedMotorMode,
        motorModeName(actualMotorMode), actualMotorMode, (uint8_t)actualMotorMode, motorModeOk ? "OK" : "FAIL",
        motorDriverModeName(expectedDriverMode), expectedDriverMode, (uint8_t)expectedDriverMode,
        motorDriverModeName(actualDriverMode), actualDriverMode, (uint8_t)actualDriverMode,
        driverModeOk ? "OK" : "FAIL", motorCalibrationModeName(expectedCalibrationMode), expectedCalibrationMode,
        (uint8_t)expectedCalibrationMode, motorCalibrationModeName(actualCalibrationMode), actualCalibrationMode,
        (uint8_t)actualCalibrationMode, calibrationModeOk ? "OK" : "FAIL");

    return allOk;
}

static void printMotorModeConfig(const char *prefix)
{
    MotorMode_t motorMode                  = stepmotor.getMotorMode();
    MotorDriverMode_t driverMode           = stepmotor.getMotorDriverMode();
    MotorCalibrationMode_t calibrationMode = stepmotor.getMotorCalibrationMode();

    Serial.printf("%s motor=%s(%d/0x%02X), driver=%s(%d/0x%02X), calibration=%s(%d/0x%02X)\r\n", prefix,
                  motorModeName(motorMode), motorMode, (uint8_t)motorMode, motorDriverModeName(driverMode), driverMode,
                  (uint8_t)driverMode, motorCalibrationModeName(calibrationMode), calibrationMode,
                  (uint8_t)calibrationMode);
}

static void waitMotorReadyAfterHoming()
{
    Serial.println("Start homing...");
    stepmotor.setMotorHoming(true);

    delay(500);  // Wait for homing to start

    while (true) {
        MotorState_t state     = stepmotor.getMotorState();
        MotorErrorCode_t error = stepmotor.getMotorErrorCode();

        Serial.printf("Homing state=%s(%d), error=%s(%d)\r\n", motorStateName(state), state, motorErrorName(error),
                      error);

        if (state == MOTOR_READY) {
            Serial.println("Homing finished, motor is READY.");
            delay(500);
            break;
        }

        delay(300);
    }
}

void runSpeedModeTest()
{
    Serial.println("Configure speed mode test.");
    stepmotor.setMotorMode(SPEED_MODE);
    stepmotor.setMotorSpeedRPM(TEST_RPM);

    Serial.printf("Speed mode RPM set to %d.\r\n", TEST_RPM);
    printMotorState("Speed test");
}

void runPositionModeTest()
{
    Serial.println("Configure position mode test.");
    stepmotor.setMotorMode(POSITION_MODE);
    printMotorModeConfig("Position test after setMotorMode");

    stepmotor.setMotorPositionTurn(TEST_POSITION_TURN);
    Serial.printf("Position turn readback=%ld.\r\n", (long)stepmotor.getMotorPositionTurn());

    stepmotor.setMotorPositionAngle(TEST_POSITION_ANGLE);
    Serial.printf("Position angle readback=%u.\r\n", stepmotor.getMotorPositionAngle());

    stepmotor.setMotorPositionRPM(TEST_RPM);
    Serial.printf("Position RPM readback=%u.\r\n", stepmotor.getMotorPositionRPM());

    Serial.printf("Position mode turn=%ld, angle=%u, RPM=%d. Readback: turn=%ld, angle=%u, RPM=%u.\r\n",
                  (long)TEST_POSITION_TURN, TEST_POSITION_ANGLE, TEST_RPM, (long)stepmotor.getMotorPositionTurn(),
                  stepmotor.getMotorPositionAngle(), stepmotor.getMotorPositionRPM());
    printMotorState("Position test");
}

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("Unit StepMotor serial test start.");

    while (!stepmotor.begin(&Wire, I2C_ADDR, I2C_SDA, I2C_SCL, I2C_FREQ)) {
        Serial.println("Unit StepMotor init failed, retry...");
        delay(1000);
    }

    Serial.println("Unit StepMotor init success.");

    Serial.println("Configure base motor mode: speed, 2phase, relative.");
    stepmotor.setMotorMode(SPEED_MODE);
    printMotorModeConfig("After setMotorMode");
    stepmotor.setMotorDriverMode(MOTOR_2PHASE);
    printMotorModeConfig("After setMotorDriverMode");
    stepmotor.setMotorCalibrationMode(MOTOR_RELATIVE_MODE);
    printMotorModeConfig("After setMotorCalibrationMode");
    verifyMotorModeConfig(SPEED_MODE, MOTOR_2PHASE, MOTOR_RELATIVE_MODE);
    printMotorState("After base config");

    waitMotorReadyAfterHoming();

    if (TEST_MODE == TEST_POSITION_MODE) {
        runPositionModeTest();
    } else {
        runSpeedModeTest();
    }
}

void loop()
{
    static uint32_t last_print_ms = 0;
    uint32_t now                  = millis();

    if (now - last_print_ms < PRINT_INTERVAL_MS) {
        delay(10);
        return;
    }
    last_print_ms = now;

    int32_t encoder        = stepmotor.getMotorEncoderValue();
    MotorState_t state     = stepmotor.getMotorState();
    MotorErrorCode_t error = stepmotor.getMotorErrorCode();

    Serial.printf("Encoder=%ld, state=%s(%d), error=%s(%d)", (long)encoder, motorStateName(state), state,
                  motorErrorName(error), error);

    if (TEST_MODE == TEST_POSITION_MODE) {
        Serial.printf(
            ", pos_rpm_set=%u, pos_rpm_real=%d, pos_set=%ld, pos_real=%ld, "
            "turn_set=%ld, turn_real=%ld, angle_set=%u, angle_real=%u\r\n",
            stepmotor.getMotorPositionRPM(), stepmotor.getRealTimeMotorPositionRPM(),
            (long)stepmotor.getMotorPosition(), (long)stepmotor.getRealTimeMotorPosition(),
            (long)stepmotor.getMotorPositionTurn(), (long)stepmotor.getRealTimeMotorPositionTurn(),
            stepmotor.getMotorPositionAngle(), stepmotor.getRealTimeMotorPositionAngle());
    } else {
        Serial.printf(", speed_rpm_set=%d, speed_rpm_real=%d\r\n", stepmotor.getMotorSpeedRPM(),
                      stepmotor.getRealTimeMotorSpeedRPM());
    }
}

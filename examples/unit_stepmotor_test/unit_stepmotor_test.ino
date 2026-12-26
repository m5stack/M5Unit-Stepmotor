/*
 *SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 *SPDX-License-Identifier: MIT
 */

#include "Arduino.h"
#include <M5Unit-StepMotor.h>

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
static const uint16_t CONFIG_VERIFY_RETRY_DELAY_MS = 10;
static const uint32_t HOMING_TIMEOUT_MS            = 15000;
static const uint32_t POSITION_TIMEOUT_MS          = 30000;  // Increase for longer moves.
static const int32_t POSITION_TOLERANCE_X100       = 80;     // V1 stops within 0.8 degrees.
static const int64_t TARGET_X100                   = TEST_POSITION_TURN * 36000LL + TEST_POSITION_ANGLE * 100LL;

static bool testRunning       = false;
static uint32_t moveStartedMs = 0;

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

static bool verifyMotorModeConfig(MotorMode_t expectedMode)
{
    // V1 clears the previous targets on a Speed/Position transition. Wait before writing a new target.
    for (uint8_t i = 0; i < CONFIG_VERIFY_RETRY_COUNT; ++i) {
        delay(CONFIG_VERIFY_RETRY_DELAY_MS);
        MotorMode_t mode;
        MotorDriverMode_t driver;
        MotorCalibrationMode_t calibration;
        if (stepmotor.getMotorConfig(&mode, &driver, &calibration) && mode == expectedMode && driver == MOTOR_2PHASE &&
            calibration == MOTOR_RELATIVE_MODE) {
            Serial.println("Motor mode config verify: OK");
            return true;
        }
    }
    Serial.println("Motor mode config verify: FAIL");
    return false;
}

static bool readMotorState(MotorState_t &state)
{
    MotorErrorCode_t error;
    if (!stepmotor.getMotorState(&state) || !stepmotor.getMotorErrorCode(&error)) {
        Serial.println("I2C status read failed.");
        return false;
    }
    if (state == MOTOR_ERROR || error != ERR_NON) {
        Serial.printf("Motor fault: state=%s, error=%s (%d)\r\n", motorStateName(state), motorErrorName(error), error);
        return false;
    }
    return true;
}

static bool homeMotor()
{
    uint8_t enabled;
    if (!stepmotor.getEncoderLedPower(&enabled) || !enabled) {
        Serial.println("Encoder LED off or unreadable. Check the unit before homing.");
        return false;
    }
    Serial.println("Start homing...");
    if (!stepmotor.startMotorHoming()) {
        Serial.println("Homing command failed.");
        return false;
    }

    const uint32_t start = millis();
    uint8_t readyCount   = 0;
    while (millis() - start < HOMING_TIMEOUT_MS) {
        delay(50);
        MotorState_t state;
        if (!readMotorState(state)) {
            return false;
        }
        // A short move can finish between polls. Never accept just the first Ready sample.
        readyCount = (state == MOTOR_READY) ? readyCount + 1 : 0;
        if (readyCount >= 2) {
            Serial.println("Homing finished, motor is READY.");
            return true;
        }
    }
    Serial.println("Homing timed out.");
    return false;
}

static void stopTest()
{
    testRunning = false;
    if (TEST_MODE == TEST_POSITION_MODE) {
        stepmotor.setMotorPositionRPM(0);
    } else {
        stepmotor.setMotorSpeedRPM(0);
    }
    delay(20);
    MotorState_t state;
    if (!stepmotor.getMotorState(&state) || state != MOTOR_READY) {
        Serial.println("Stop not confirmed. Check the motor and power supply.");
    }
}

static bool startPositionTest()
{
    stepmotor.setMotorMode(POSITION_MODE);
    if (!verifyMotorModeConfig(POSITION_MODE)) {
        return false;
    }

    // Set the absolute target before enabling motion. Angles are in whole degrees (0..359).
    stepmotor.setMotorPositionTurn(TEST_POSITION_TURN);
    stepmotor.setMotorPositionAngle(TEST_POSITION_ANGLE);
    delay(10);
    int32_t target;
    if (!stepmotor.getMotorPositionX100(&target) || target != TARGET_X100) {
        Serial.println("Position target verification failed.");
        return false;
    }
    stepmotor.setMotorPositionRPM(TEST_RPM);
    delay(10);
    return stepmotor.getMotorPositionRPM() == TEST_RPM;
}

void setup()
{
    Serial.begin(115200);
    delay(1000);
    Serial.println("Unit StepMotor serial test start.");
    while (!stepmotor.begin(&Wire, I2C_ADDR, I2C_SDA, I2C_SCL, I2C_FREQ)) {
        Serial.println("Unit StepMotor init failed, retry...");
        delay(1000);
    }

    stepmotor.setMotorMode(SPEED_MODE);
    stepmotor.setMotorDriverMode(MOTOR_2PHASE);
    stepmotor.setMotorCalibrationMode(MOTOR_RELATIVE_MODE);
    if (!verifyMotorModeConfig(SPEED_MODE)) {
        return;
    }
    if (!homeMotor()) {
        stepmotor.cancelMotorHoming();
        delay(20);
        MotorState_t state;
        if (!stepmotor.getMotorState(&state) || state != MOTOR_READY) {
            Serial.println("Homing stop not confirmed. Check the motor.");
        }
        return;
    }

    if (TEST_MODE == TEST_POSITION_MODE) {
        testRunning = startPositionTest();
    } else {
        // Speed mode was selected and verified before homing. This test runs continuously.
        stepmotor.setMotorSpeedRPM(TEST_RPM);
        delay(10);
        testRunning = stepmotor.getMotorSpeedRPM() == TEST_RPM;
    }
    if (!testRunning) {
        Serial.println("Motion setup failed.");
        stopTest();
        return;
    }
    moveStartedMs = millis();
}

void loop()
{
    static uint32_t lastPrintMs = 0;
    if (!testRunning) {
        delay(100);
        return;
    }
    const uint32_t now = millis();
    if (TEST_MODE == TEST_POSITION_MODE && now - moveStartedMs >= POSITION_TIMEOUT_MS) {
        Serial.println("Position timed out.");
        stopTest();
        return;
    }
    if (now - lastPrintMs < PRINT_INTERVAL_MS) {
        delay(10);
        return;
    }
    lastPrintMs = now;

    MotorState_t state;
    if (!readMotorState(state)) {
        stopTest();
        return;
    }
    Serial.printf("Encoder=%ld, state=%s", (long)stepmotor.getMotorEncoderValue(), motorStateName(state));
    if (TEST_MODE == TEST_POSITION_MODE) {
        int32_t position;
        if (!stepmotor.getRealTimeMotorPositionX100(&position)) {
            Serial.println(", position read failed.");
            stopTest();
            return;
        }
        Serial.printf(", pos_rpm_set=%u, pos_rpm_real=%d, pos_set=%ld, pos_real=%ld, turn_real=%ld, angle_real=%u\r\n",
                      stepmotor.getMotorPositionRPM(), stepmotor.getRealTimeMotorPositionRPM(),
                      (long)(TARGET_X100 / 100), (long)(position / 100), (long)stepmotor.getRealTimeMotorPositionTurn(),
                      stepmotor.getRealTimeMotorPositionAngle());
        const int64_t error = TARGET_X100 - position;
        if (state == MOTOR_READY && error >= -POSITION_TOLERANCE_X100 && error <= POSITION_TOLERANCE_X100) {
            Serial.println("Target reached.");
            stopTest();
        }
    } else {
        Serial.printf(", speed_rpm_set=%d, speed_rpm_real=%d\r\n", stepmotor.getMotorSpeedRPM(),
                      stepmotor.getRealTimeMotorSpeedRPM());
    }
}

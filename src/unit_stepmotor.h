/*
 *SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 *SPDX-License-Identifier: MIT
 */

#ifndef _M5_UNIT_STEPMOTOR_H_
#define _M5_UNIT_STEPMOTOR_H_

#include "Arduino.h"
#include "Wire.h"

#define UNIT_STEPMOTOR_ADDR (0x68)

#define UNIT_STEPMOTOR_MOTOR_CONFIG_ADDR                (0x00)
#define UNIT_STEPMOTOR_MOTOR_MODE_ADDR                  (0x00)
#define UNIT_STEPMOTOR_MOTOR_DRIVER_MODE_ADDR           (0x01)
#define UNIT_STEPMOTOR_MOTOR_CALIBRATION_MODE_ADDR      (0x02)
#define UNIT_STEPMOTOR_SAVE_CURRENT_ANGLE_ADDR          (0x0A)
#define UNIT_STEPMOTOR_MOTOR_RELEASE_STALL_PROTECT_ADDR (0x0B)
#define UNIT_STEPMOTOR_MOTOR_STATUS_ADDR                (0x0C)
#define UNIT_STEPMOTOR_MOTOR_ERROR_CODE_ADDR            (0x0D)
#define UNIT_STEPMOTOR_MOTOR_STALL_PROTECT_ADDR         (0x0F)

#define UNIT_STEPMOTOR_MOTOR_ID_ADDR     (0x10)
#define UNIT_STEPMOTOR_MOTOR_HOMING_ADDR (0x11)

#define UNIT_STEPMOTOR_MOTOR_SPEED_CTRL_ADDR    (0x20)
#define UNIT_STEPMOTOR_MOTOR_SPEED_RPM_SET_ADDR (0x20)
#define UNIT_STEPMOTOR_MOTOR_SPEED_RPM_GET_ADDR (0x30)

#define UNIT_STEPMOTOR_MOTOR_POSITION_CTRL_ADDR      (0x40)
#define UNIT_STEPMOTOR_MOTOR_POSITION_SET_ADDR       (0x40)
#define UNIT_STEPMOTOR_MOTOR_POSITION_TURN_SET_ADDR  (0x44)
#define UNIT_STEPMOTOR_MOTOR_POSITION_ANGLE_SET_ADDR (0x48)
#define UNIT_STEPMOTOR_MOTOR_POSITION_RPM_SET_ADDR   (0x4A)
#define UNIT_STEPMOTOR_MOTOR_POSITION_GET_ADDR       (0x50)
#define UNIT_STEPMOTOR_MOTOR_POSITION_TURN_GET_ADDR  (0x54)
#define UNIT_STEPMOTOR_MOTOR_POSITION_ANGLE_GET_ADDR (0x58)
#define UNIT_STEPMOTOR_MOTOR_POSITION_RPM_GET_ADDR   (0x5A)
#define UNIT_STEPMOTOR_MOTOR_POSITION_PID_ADDR       (0x60)

#define UNIT_STEPMOTOR_MOTOR_ENCODER_ADDR (0x80)

#define UNIT_STEPMOTOR_LED_ADDR         (0x84)
#define UNIT_STEPMOTOR_LED_RED_1_ADDR   (0x84)
#define UNIT_STEPMOTOR_LED_RED_2_ADDR   (0x85)
#define UNIT_STEPMOTOR_LED_MODE_ADDR    (0x86)
#define UNIT_STEPMOTOR_SAVED_ANGLE_ADDR (0x87)

#define UNIT_STEPMOTOR_MOTOR_ANGLE_CTRL_ADDR    UNIT_STEPMOTOR_MOTOR_POSITION_CTRL_ADDR
#define UNIT_STEPMOTOR_MOTOR_ANGLE_SET_ADDR     UNIT_STEPMOTOR_MOTOR_POSITION_SET_ADDR
#define UNIT_STEPMOTOR_MOTOR_ANGLE_RPM_SET_ADDR UNIT_STEPMOTOR_MOTOR_POSITION_RPM_SET_ADDR
#define UNIT_STEPMOTOR_MOTOR_ANGLE_GET_ADDR     UNIT_STEPMOTOR_MOTOR_POSITION_GET_ADDR
#define UNIT_STEPMOTOR_MOTOR_ANGLE_RPM_GET_ADDR UNIT_STEPMOTOR_MOTOR_POSITION_RPM_GET_ADDR
#define UNIT_STEPMOTOR_MOTOR_ROTATE_CNT_ADDR    UNIT_STEPMOTOR_MOTOR_POSITION_TURN_GET_ADDR

#define UNIT_STEPMOTOR_FLASH_WRITEBACK_ADDR    (0xF0)
#define UPGRADE_BOOTLOADER_REG                 (0xE0)
#define UNIT_STEPMOTOR_BOOTLOADER_VERSION_ADDR (0xFC)
#define JUMP_TO_BOOTLOADER_REG                 (0xFD)
#define UNIT_STEPMOTOR_FIRMWARE_VERSION_ADDR   (0xFE)
#define UNIT_STEPMOTOR_I2C_ADDRESS_ADDR        (0xFF)

#define DISABLE (0)
#define ENABLE  (1)

typedef enum {
    ERR_OK = 0,
    ERR_PARAM_INVALID,
    ERR_I2C_FAIL,
} StepMotor_ERR_Code_t;

typedef enum {
    SPEED_MODE    = 1,
    POSITION_MODE = 2,
    ENCODER_MODE  = 3,
} MotorMode_t;

typedef enum {
    MOTOR_1PHASE = 0,
    MOTOR_2PHASE,
    MOTOR_HALF_PHASE,
} MotorDriverMode_t;

typedef enum {
    MOTOR_RELATIVE_MODE = 0,
    MOTOR_ABSOLUTE_MODE,
    MOTOR_MEMORY_MODE,
} MotorCalibrationMode_t;

typedef enum {
    MOTOR_READY = 0,
    MOTOR_RUNNING,
    MOTOR_HOMING,
    MOTOR_ERROR,
} MotorState_t;

typedef enum {
    ERR_NON = 0,
    ERR_JAM,
    ERR_OVER_RANGE,
} MotorErrorCode_t;

typedef enum {
    LED_RED_1 = 0,
    LED_RED_2,
} LEDColor_t;

typedef enum {
    LED_SYSTEM_DEFAULT = 0,
    LED_USER_DEFINED,
} LedMode_t;

class M5UnitStepMotor {
private:
    uint8_t _addr;
    TwoWire *_wire;
    uint8_t _scl;
    uint8_t _sda;
    long _freq;

    void i2cBegin(TwoWire *wire, uint8_t sda, uint8_t scl, long freq = 100000);
    bool i2cExist(uint8_t addr);
    bool i2cWriteBytes(uint8_t addr, uint8_t reg, uint8_t *buffer, uint8_t length);
    bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t *buffer, uint8_t length);
    bool i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t data);
    uint8_t i2cReadByte(uint8_t addr, uint8_t reg);
    bool i2cWriteBitOn(uint8_t addr, uint8_t reg, uint8_t data);
    bool i2cWriteBitOff(uint8_t addr, uint8_t reg, uint8_t data);

public:
    bool begin(TwoWire *wire = &Wire, uint8_t addr = UNIT_STEPMOTOR_ADDR, uint8_t sda = 21, uint8_t scl = 22,
               long freq = 100000);

    bool setI2CAddress(uint8_t addr, bool save_to_flash = false);
    uint8_t getI2CAddress(void);

    void setMotorID(uint8_t id, bool save_to_flash = false);
    uint8_t getMotorID(void);
    void setMotorMode(MotorMode_t motor_mode, bool save_to_flash = false);
    MotorMode_t getMotorMode(void);
    void setMotorDriverMode(MotorDriverMode_t driver_mode, bool save_to_flash = false);
    MotorDriverMode_t getMotorDriverMode(void);
    void setMotorCalibrationMode(MotorCalibrationMode_t calibration_mode, bool save_to_flash = false);
    MotorCalibrationMode_t getMotorCalibrationMode(void);

    void setMotorStallProtection(uint8_t is_enable, bool save_to_flash = false);
    uint8_t getMotorStallProtection(void);
    void releaseMotorStallProtection(void);

    MotorState_t getMotorState();
    MotorErrorCode_t getMotorErrorCode(void);

    void setMotorHoming(bool is_enable);

    void setMotorSpeedRPM(int16_t rpm);
    int16_t getMotorSpeedRPM(void);
    int16_t getRealTimeMotorSpeedRPM(void);

    void setMotorPosition(int32_t position);
    int32_t getMotorPosition(void);
    int32_t getRealTimeMotorPosition(void);
    void setMotorPositionTurn(int32_t turn);
    int32_t getMotorPositionTurn(void);
    int32_t getRealTimeMotorPositionTurn(void);
    void setMotorPositionAngle(uint16_t angle);
    uint16_t getMotorPositionAngle(void);
    uint16_t getRealTimeMotorPositionAngle(void);
    void setMotorPositionRPM(uint16_t rpm);
    uint16_t getMotorPositionRPM(void);
    int16_t getRealTimeMotorPositionRPM(void);

    void setMotorEncoderValue(int32_t encode);
    int32_t getMotorEncoderValue(void);

    void saveCurrentAngleToFlash(void);
    uint16_t getSavedAngle(void);

    void setLedMode(LedMode_t mode, bool save_to_flash = false);
    LedMode_t getLedMode(void);
    void LedSetState(LEDColor_t led_index, uint8_t is_enable);
    uint8_t LedGetState(LEDColor_t led_index);

    uint8_t getFirmwareVersion(void);
    uint8_t getFirewareVersion(void);
    bool getBootloaderVersion(uint8_t *fw);
    void jumpBootloader(void);

    void setPositionPIDRaw(int32_t p, int32_t i, int32_t d);
    void getPositionPIDRaw(int32_t *p, int32_t *i, int32_t *d);
    void setPositionPID(float p, float i, float d);
    void getPositionPID(float *p, float *i, float *d);
};

#endif

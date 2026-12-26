/*
 *SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 *SPDX-License-Identifier: MIT
 */

#ifndef _M5_UNIT_STEPMOTOR_H_
#define _M5_UNIT_STEPMOTOR_H_

#include "Arduino.h"
#include "Wire.h"

#define UNIT_STEPMOTOR_ADDR (0x60)

#define UNIT_STEPMOTOR_MOTOR_CONFIG_ADDR                (0x00)
#define UNIT_STEPMOTOR_MOTOR_MODE_ADDR                  (0x00)
#define UNIT_STEPMOTOR_MOTOR_DRIVER_MODE_ADDR           (0x01)
#define UNIT_STEPMOTOR_MOTOR_CALIBRATION_MODE_ADDR      (0x02)
#define UNIT_STEPMOTOR_I2C_IDLE_SLEEP_TIMEOUT_ADDR      (0x03)
#define UNIT_STEPMOTOR_ENCODER_LED_POWER_ADDR           (0x04)
#define UNIT_STEPMOTOR_SAVE_CURRENT_ANGLE_ADDR          (0x0A)
#define UNIT_STEPMOTOR_MOTOR_RELEASE_STALL_PROTECT_ADDR (0x0B)
#define UNIT_STEPMOTOR_MOTOR_STATUS_ADDR                (0x0C)
#define UNIT_STEPMOTOR_MOTOR_ERROR_CODE_ADDR            (0x0D)
#define UNIT_STEPMOTOR_MOTOR_STALL_PROTECT_ADDR         (0x0F)

#define UNIT_STEPMOTOR_MOTOR_ID_ADDR            (0x10)
#define UNIT_STEPMOTOR_MOTOR_HOMING_ADDR        (0x11)
#define UNIT_STEPMOTOR_MOTOR_HOMING_CANCEL_ADDR (0x12)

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

#define UNIT_STEPMOTOR_LED_ADDR            (0x84)
#define UNIT_STEPMOTOR_LED_RED_1_ADDR      (0x84)
#define UNIT_STEPMOTOR_LED_RED_2_ADDR      (0x85)
#define UNIT_STEPMOTOR_LED_MODE_ADDR       (0x86)
#define UNIT_STEPMOTOR_LED_STATE_HOLD_ADDR (0x87)
#define UNIT_STEPMOTOR_SAVED_ANGLE_ADDR    (0x88)

#define UNIT_STEPMOTOR_UID_ADDR   (0xE0)
#define UNIT_STEPMOTOR_UID_LENGTH (12)

#define UNIT_STEPMOTOR_FLASH_WRITEBACK_ADDR    (0xF0)
#define UNIT_STEPMOTOR_BOOTLOADER_VERSION_ADDR (0xFC)
#define JUMP_TO_BOOTLOADER_REG                 (0xFD)
#define UNIT_STEPMOTOR_FIRMWARE_VERSION_ADDR   (0xFE)
#define UNIT_STEPMOTOR_I2C_ADDRESS_ADDR        (0xFF)

/* Bootloader 不是寄存器访问，而是固定从机地址 0x54 + 命令字
   （0x06 = 写 2KB 页，0x77 = 跳转 APP）。原 UPGRADE_BOOTLOADER_REG(0xE0)
   与 UID 起始地址冲突且从未使用，已移除。 */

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
    /* 0x03：I2C 空闲休眠时间，单位秒；0 表示禁用。任意电机状态下都可写入；
       运行期间不计时，待机条件满足后从完整设定值开始计时。
       该值仅保存在 RAM，不通过 0xF0 保存，复位后恢复为 0。 */
    bool setI2CIdleSleepTimeout(uint8_t seconds);
    bool getI2CIdleSleepTimeout(uint8_t *seconds);
    /* 0x04：光电编码器 LED 电源。1=开，0=关；仅 RAM 生效，不通过 0xF0 保存。
       固件仅在电机 READY、未回零/校准且 Speed/Position 速度为 0 时接受关闭。
       0x04=0 期间非零速度、位置启动和回零会被忽略；Encoder 模式不受 LED 开关限制，
       但关闭 LED 时编码器读数和位置无效。返回 false 表示状态不允许、
       I2C 写入失败或回读值与请求值不一致。 */
    bool setEncoderLedPower(uint8_t is_enable);
    bool getEncoderLedPower(uint8_t *is_enable);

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

    // Checked reads leave outputs unchanged on I2C failure. Use these before starting motion.
    bool getMotorConfig(MotorMode_t *mode, MotorDriverMode_t *driver, MotorCalibrationMode_t *calibration);
    bool getMotorState(MotorState_t *state);
    bool getMotorErrorCode(MotorErrorCode_t *error);
    MotorState_t getMotorState();
    MotorErrorCode_t getMotorErrorCode(void);

    /* 0x04=0 时，非零 Speed/Position 速度和回零请求会被固件忽略；
       Encoder 模式（0x00=3）不受光电 LED 开关限制。 */
    // Returns the I2C write result, not confirmation that the shaft has reached zero.
    bool startMotorHoming();
    void setMotorHoming(bool is_enable);
    void cancelMotorHoming(void);

    void setMotorSpeedRPM(int16_t rpm);
    int16_t getMotorSpeedRPM(void);
    int16_t getRealTimeMotorSpeedRPM(void);

    // Position X100: signed multi-turn position, 90 = 0.90 degrees. Reads leave output unchanged on failure.
    bool setMotorPositionX100(int32_t position_x100);
    bool getMotorPositionX100(int32_t *position_x100);
    bool getRealTimeMotorPositionX100(int32_t *position_x100);
    // Angle X100: single-turn angle, 0..35999. Writes wrap within the current target turn.
    bool setMotorPositionAngleX100(uint16_t angle_x100);
    bool getMotorPositionAngleX100(uint16_t *angle_x100);
    bool getRealTimeMotorPositionAngleX100(uint16_t *angle_x100);

    // Legacy position and angle APIs use whole degrees.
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

    /* 0x80 编码器计数只接受全 0 写入（把内部计数清零），其他值固件会忽略 */
    void resetMotorEncoder(void);
    int32_t getMotorEncoderValue(void);

    void saveCurrentAngleToFlash(void);
    uint16_t getSavedAngle(void);

    void setLedMode(LedMode_t mode, bool save_to_flash = false);
    LedMode_t getLedMode(void);
    /* 0x87：USER 模式下进入 I2C 空闲休眠时是否保持 LED 状态。
       1=保持 0x84/0x85 当前亮灭；0=休眠时两颗 LED 熄灭（PB0/PB1 输出高）。
       仅 USER 模式生效，系统控制模式休眠时始终熄灭。该值仅保存在 RAM，不通过 0xF0 保存。 */
    bool setLedStateHold(uint8_t hold);
    bool getLedStateHold(uint8_t *hold);
    void LedSetState(LEDColor_t led_index, uint8_t is_enable);
    uint8_t LedGetState(LEDColor_t led_index);

    /* 0xFE：读取固件版本。返回 bool 的版本可通过返回值判断 I2C 通信是否成功。 */
    bool getFirmwareVersion(uint8_t *version);
    uint8_t getFirmwareVersion(void);
    uint8_t getFirewareVersion(void);
    bool getBootloaderVersion(uint8_t *fw);
    bool getUID(uint8_t (&uid)[UNIT_STEPMOTOR_UID_LENGTH]);
    void jumpBootloader(void);

    void setPositionPIDRaw(int32_t p, int32_t i, int32_t d);
    void getPositionPIDRaw(int32_t *p, int32_t *i, int32_t *d);
    void setPositionPID(float p, float i, float d);
    void getPositionPID(float *p, float *i, float *d);
};

#endif

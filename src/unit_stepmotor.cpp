/*
 *SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 *SPDX-License-Identifier: MIT
 */

#include "unit_stepmotor.h"

#include <string.h>

static void encodeU16(uint8_t *buffer, uint16_t value)
{
    buffer[0] = value & 0xFF;
    buffer[1] = (value >> 8) & 0xFF;
}

static uint16_t decodeU16(const uint8_t *buffer)
{
    return (uint16_t)(((uint16_t)buffer[1] << 8) | buffer[0]);
}

static int16_t decodeI16(const uint8_t *buffer)
{
    return (int16_t)decodeU16(buffer);
}

static void encodeI32(uint8_t *buffer, int32_t value)
{
    uint32_t raw = (uint32_t)value;
    buffer[0]    = raw & 0xFF;
    buffer[1]    = (raw >> 8) & 0xFF;
    buffer[2]    = (raw >> 16) & 0xFF;
    buffer[3]    = (raw >> 24) & 0xFF;
}

static int32_t decodeI32(const uint8_t *buffer)
{
    uint32_t raw =
        ((uint32_t)buffer[3] << 24) | ((uint32_t)buffer[2] << 16) | ((uint32_t)buffer[1] << 8) | (uint32_t)buffer[0];
    return (int32_t)raw;
}

static int32_t clampPositionX100(int64_t value)
{
    if (value > 2100000000LL) {
        return 2100000000L;
    }
    if (value < -2100000000LL) {
        return -2100000000L;
    }
    return (int32_t)value;
}

static int32_t floatToScaledInt(float value, float scale)
{
    float scaled = value * scale;
    return (int32_t)(scaled + ((scaled >= 0.0f) ? 0.5f : -0.5f));
}

void M5UnitStepMotor::i2cBegin(TwoWire *wire, uint8_t sda, uint8_t scl, long freq)
{
    _wire = wire;
    _sda  = sda;
    _scl  = scl;
    _freq = freq;
    _wire->begin(sda, scl, freq);
}

bool M5UnitStepMotor::i2cExist(uint8_t addr)
{
    int error;
    _wire->beginTransmission(addr);
    error = _wire->endTransmission();
    if (error == 0) {
        return true;
    }
    return false;
}

bool M5UnitStepMotor::i2cWriteBytes(uint8_t addr, uint8_t reg, uint8_t *buffer, uint8_t length)
{
    _wire->beginTransmission(addr);
    _wire->write(reg);
    _wire->write(buffer, length);
    if (_wire->endTransmission() == 0) {
        return true;
    }
    return false;
}

bool M5UnitStepMotor::i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t *buffer, uint8_t length)
{
    _wire->beginTransmission(addr);
    _wire->write(reg);
    if (_wire->endTransmission() != 0) {
        return false;
    }

    uint8_t read_len = _wire->requestFrom(addr, length);
    if (read_len != length) {
        return false;
    }

    for (uint8_t i = 0; i < length; i++) {
        buffer[i] = _wire->read();
    }
    return true;
}

bool M5UnitStepMotor::i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t data)
{
    _wire->beginTransmission(addr);
    _wire->write(reg);
    _wire->write(data);
    if (_wire->endTransmission() == 0) {
        return true;
    }
    return false;
}

uint8_t M5UnitStepMotor::i2cReadByte(uint8_t addr, uint8_t reg)
{
    _wire->beginTransmission(addr);
    _wire->write(reg);
    _wire->endTransmission();

    if (_wire->requestFrom(addr, (uint8_t)1)) {
        return _wire->read();
    }
    return 0;
}

bool M5UnitStepMotor::i2cWriteBitOn(uint8_t addr, uint8_t reg, uint8_t data)
{
    uint8_t temp;
    uint8_t write_back;
    temp       = i2cReadByte(addr, reg);
    write_back = (temp | data);
    return i2cWriteByte(addr, reg, write_back);
}

bool M5UnitStepMotor::i2cWriteBitOff(uint8_t addr, uint8_t reg, uint8_t data)
{
    uint8_t temp;
    uint8_t write_back;
    temp       = i2cReadByte(addr, reg);
    write_back = (temp & (~data));
    return i2cWriteByte(addr, reg, write_back);
}

bool M5UnitStepMotor::begin(TwoWire *wire, uint8_t addr, uint8_t sda, uint8_t scl, long freq)
{
    i2cBegin(wire, sda, scl, freq);
    _addr = addr;
    return i2cExist(addr);
}

bool M5UnitStepMotor::setI2CAddress(uint8_t addr, bool save_to_flash)
{
    if (addr < 0x08 || addr > 0x77) {
        return false;
    }

    if (!i2cWriteByte(_addr, UNIT_STEPMOTOR_I2C_ADDRESS_ADDR, addr)) {
        return false;
    }

    _addr = addr;
    delay(500);

    if (save_to_flash) {
        if (!i2cWriteByte(_addr, UNIT_STEPMOTOR_FLASH_WRITEBACK_ADDR, 0x01)) {
            return false;
        }
        delay(500);
    }

    return true;
}

uint8_t M5UnitStepMotor::getI2CAddress(void)
{
    return i2cReadByte(_addr, UNIT_STEPMOTOR_I2C_ADDRESS_ADDR);
}

void M5UnitStepMotor::setMotorID(uint8_t id, bool save_to_flash)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_MOTOR_ID_ADDR, id);
    if (save_to_flash) {
        i2cWriteByte(_addr, UNIT_STEPMOTOR_FLASH_WRITEBACK_ADDR, 0x01);
        delay(500);
    }
}

uint8_t M5UnitStepMotor::getMotorID(void)
{
    return i2cReadByte(_addr, UNIT_STEPMOTOR_MOTOR_ID_ADDR);
}

void M5UnitStepMotor::setMotorMode(MotorMode_t motor_mode, bool save_to_flash)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_MOTOR_MODE_ADDR, motor_mode);
    if (save_to_flash) {
        i2cWriteByte(_addr, UNIT_STEPMOTOR_FLASH_WRITEBACK_ADDR, 0x01);
    }
}

MotorMode_t M5UnitStepMotor::getMotorMode(void)
{
    return (MotorMode_t)i2cReadByte(_addr, UNIT_STEPMOTOR_MOTOR_MODE_ADDR);
}

void M5UnitStepMotor::setMotorDriverMode(MotorDriverMode_t driver_mode, bool save_to_flash)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_MOTOR_DRIVER_MODE_ADDR, driver_mode);
    if (save_to_flash) {
        i2cWriteByte(_addr, UNIT_STEPMOTOR_FLASH_WRITEBACK_ADDR, 0x01);
    }
}

MotorDriverMode_t M5UnitStepMotor::getMotorDriverMode(void)
{
    return (MotorDriverMode_t)i2cReadByte(_addr, UNIT_STEPMOTOR_MOTOR_DRIVER_MODE_ADDR);
}

void M5UnitStepMotor::setMotorCalibrationMode(MotorCalibrationMode_t calibration_mode, bool save_to_flash)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_MOTOR_CALIBRATION_MODE_ADDR, calibration_mode);
    if (save_to_flash) {
        i2cWriteByte(_addr, UNIT_STEPMOTOR_FLASH_WRITEBACK_ADDR, 0x01);
    }
}

MotorCalibrationMode_t M5UnitStepMotor::getMotorCalibrationMode(void)
{
    return (MotorCalibrationMode_t)i2cReadByte(_addr, UNIT_STEPMOTOR_MOTOR_CALIBRATION_MODE_ADDR);
}

void M5UnitStepMotor::setMotorStallProtection(uint8_t is_enable, bool save_to_flash)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_MOTOR_STALL_PROTECT_ADDR, is_enable ? ENABLE : DISABLE);
    if (save_to_flash) {
        i2cWriteByte(_addr, UNIT_STEPMOTOR_FLASH_WRITEBACK_ADDR, 0x01);
    }
}

uint8_t M5UnitStepMotor::getMotorStallProtection(void)
{
    return i2cReadByte(_addr, UNIT_STEPMOTOR_MOTOR_STALL_PROTECT_ADDR);
}

void M5UnitStepMotor::releaseMotorStallProtection(void)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_MOTOR_RELEASE_STALL_PROTECT_ADDR, ENABLE);
}

MotorState_t M5UnitStepMotor::getMotorState()
{
    return (MotorState_t)i2cReadByte(_addr, UNIT_STEPMOTOR_MOTOR_STATUS_ADDR);
}

MotorErrorCode_t M5UnitStepMotor::getMotorErrorCode(void)
{
    return (MotorErrorCode_t)i2cReadByte(_addr, UNIT_STEPMOTOR_MOTOR_ERROR_CODE_ADDR);
}

void M5UnitStepMotor::setMotorHoming(bool is_enable)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_MOTOR_HOMING_ADDR, is_enable ? ENABLE : DISABLE);
}

void M5UnitStepMotor::cancelMotorHoming(void)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_MOTOR_HOMING_CANCEL_ADDR, ENABLE);
}

void M5UnitStepMotor::setMotorSpeedRPM(int16_t rpm)
{
    uint8_t write_buf[2];
    encodeU16(write_buf, (uint16_t)((int16_t)(rpm * 100)));
    i2cWriteBytes(_addr, UNIT_STEPMOTOR_MOTOR_SPEED_RPM_SET_ADDR, write_buf, 2);
}

int16_t M5UnitStepMotor::getMotorSpeedRPM(void)
{
    uint8_t read_buf[2] = {0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_SPEED_RPM_SET_ADDR, read_buf, 2);
    return decodeI16(read_buf) / 100;
}

int16_t M5UnitStepMotor::getRealTimeMotorSpeedRPM(void)
{
    uint8_t read_buf[2] = {0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_SPEED_RPM_GET_ADDR, read_buf, 2);
    return decodeI16(read_buf) / 100;
}

void M5UnitStepMotor::setMotorPosition(int32_t position)
{
    uint8_t write_buf[4];
    encodeI32(write_buf, clampPositionX100((int64_t)position * 100));
    i2cWriteBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_SET_ADDR, write_buf, 4);
}

int32_t M5UnitStepMotor::getMotorPosition(void)
{
    uint8_t read_buf[4] = {0, 0, 0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_SET_ADDR, read_buf, 4);
    return decodeI32(read_buf) / 100;
}

int32_t M5UnitStepMotor::getRealTimeMotorPosition(void)
{
    uint8_t read_buf[4] = {0, 0, 0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_GET_ADDR, read_buf, 4);
    return decodeI32(read_buf) / 100;
}

void M5UnitStepMotor::setMotorPositionTurn(int32_t turn)
{
    uint8_t write_buf[4];
    encodeI32(write_buf, turn);
    i2cWriteBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_TURN_SET_ADDR, write_buf, 4);
}

int32_t M5UnitStepMotor::getMotorPositionTurn(void)
{
    uint8_t read_buf[4] = {0, 0, 0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_TURN_SET_ADDR, read_buf, 4);
    return decodeI32(read_buf);
}

int32_t M5UnitStepMotor::getRealTimeMotorPositionTurn(void)
{
    uint8_t read_buf[4] = {0, 0, 0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_TURN_GET_ADDR, read_buf, 4);
    return decodeI32(read_buf);
}

void M5UnitStepMotor::setMotorPositionAngle(uint16_t angle)
{
    /* 协议 4.14：0x48 ~ 0x49 为 degree x100，取值必须落在 0 ~ 35999。
       传 360 及以上固件会规范化为下一圈的 0.00 度，这里提前取模，
       保证写下去的永远是合法值。 */
    uint32_t angle_x100 = ((uint32_t)angle * 100U) % 36000U;

    uint8_t write_buf[2];
    encodeU16(write_buf, (uint16_t)angle_x100);
    i2cWriteBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_ANGLE_SET_ADDR, write_buf, 2);
}

uint16_t M5UnitStepMotor::getMotorPositionAngle(void)
{
    uint8_t read_buf[2] = {0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_ANGLE_SET_ADDR, read_buf, 2);
    return decodeU16(read_buf) / 100;
}

uint16_t M5UnitStepMotor::getRealTimeMotorPositionAngle(void)
{
    uint8_t read_buf[2] = {0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_ANGLE_GET_ADDR, read_buf, 2);
    return decodeU16(read_buf) / 100;
}

void M5UnitStepMotor::setMotorPositionRPM(uint16_t rpm)
{
    uint8_t write_buf[2];
    encodeU16(write_buf, rpm * 100);
    i2cWriteBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_RPM_SET_ADDR, write_buf, 2);
}

uint16_t M5UnitStepMotor::getMotorPositionRPM(void)
{
    uint8_t read_buf[2] = {0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_RPM_SET_ADDR, read_buf, 2);
    return decodeU16(read_buf) / 100;
}

int16_t M5UnitStepMotor::getRealTimeMotorPositionRPM(void)
{
    uint8_t read_buf[2] = {0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_RPM_GET_ADDR, read_buf, 2);
    return decodeI16(read_buf) / 100;
}

void M5UnitStepMotor::resetMotorEncoder(void)
{
    /* 协议 4.17：0x80 ~ 0x83 只有写入全 0 才有效，作用是把编码器坐标清零 */
    uint8_t write_buf[4] = {0, 0, 0, 0};
    i2cWriteBytes(_addr, UNIT_STEPMOTOR_MOTOR_ENCODER_ADDR, write_buf, 4);
}

int32_t M5UnitStepMotor::getMotorEncoderValue(void)
{
    uint8_t read_buf[4] = {0, 0, 0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_ENCODER_ADDR, read_buf, 4);
    return decodeI32(read_buf);
}

void M5UnitStepMotor::saveCurrentAngleToFlash(void)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_SAVE_CURRENT_ANGLE_ADDR, ENABLE);
}

uint16_t M5UnitStepMotor::getSavedAngle(void)
{
    uint8_t read_buf[2] = {0, 0};
    i2cReadBytes(_addr, UNIT_STEPMOTOR_SAVED_ANGLE_ADDR, read_buf, 2);
    return decodeU16(read_buf) / 100;
}

void M5UnitStepMotor::setLedMode(LedMode_t mode, bool save_to_flash)
{
    i2cWriteByte(_addr, UNIT_STEPMOTOR_LED_MODE_ADDR, mode);
    if (save_to_flash) {
        i2cWriteByte(_addr, UNIT_STEPMOTOR_FLASH_WRITEBACK_ADDR, 0x01);
        delay(500);
    }
}

LedMode_t M5UnitStepMotor::getLedMode()
{
    return (LedMode_t)i2cReadByte(_addr, UNIT_STEPMOTOR_LED_MODE_ADDR);
}

void M5UnitStepMotor::LedSetState(LEDColor_t led_index, uint8_t is_enable)
{
    uint8_t reg = (led_index == LED_RED_1) ? UNIT_STEPMOTOR_LED_RED_1_ADDR : UNIT_STEPMOTOR_LED_RED_2_ADDR;
    i2cWriteByte(_addr, reg, is_enable ? ENABLE : DISABLE);
}

uint8_t M5UnitStepMotor::LedGetState(LEDColor_t led_index)
{
    uint8_t reg = (led_index == LED_RED_1) ? UNIT_STEPMOTOR_LED_RED_1_ADDR : UNIT_STEPMOTOR_LED_RED_2_ADDR;
    return i2cReadByte(_addr, reg);
}

void M5UnitStepMotor::setPositionPIDRaw(int32_t p, int32_t i, int32_t d)
{
    uint8_t write_buf[12];
    encodeI32(&write_buf[0], p);
    encodeI32(&write_buf[4], i);
    encodeI32(&write_buf[8], d);
    i2cWriteBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_PID_ADDR, write_buf, 12);
}

void M5UnitStepMotor::getPositionPIDRaw(int32_t *p, int32_t *i, int32_t *d)
{
    uint8_t read_buf[12] = {0};
    if (i2cReadBytes(_addr, UNIT_STEPMOTOR_MOTOR_POSITION_PID_ADDR, read_buf, 12)) {
        if (p) {
            *p = decodeI32(&read_buf[0]);
        }
        if (i) {
            *i = decodeI32(&read_buf[4]);
        }
        if (d) {
            *d = decodeI32(&read_buf[8]);
        }
    }
}

void M5UnitStepMotor::setPositionPID(float p, float i, float d)
{
    setPositionPIDRaw(floatToScaledInt(p, 100000.0f), floatToScaledInt(i, 10000000.0f), floatToScaledInt(d, 100000.0f));
}

void M5UnitStepMotor::getPositionPID(float *p, float *i, float *d)
{
    int32_t p_raw = 0;
    int32_t i_raw = 0;
    int32_t d_raw = 0;
    getPositionPIDRaw(&p_raw, &i_raw, &d_raw);

    if (p) {
        *p = (float)p_raw / 100000.0f;
    }
    if (i) {
        *i = (float)i_raw / 10000000.0f;
    }
    if (d) {
        *d = (float)d_raw / 100000.0f;
    }
}

uint8_t M5UnitStepMotor::getFirmwareVersion()
{
    return i2cReadByte(_addr, UNIT_STEPMOTOR_FIRMWARE_VERSION_ADDR);
}

uint8_t M5UnitStepMotor::getFirewareVersion()
{
    return getFirmwareVersion();
}

bool M5UnitStepMotor::getBootloaderVersion(uint8_t *fw)
{
    uint8_t read_data;
    if (i2cReadBytes(_addr, UNIT_STEPMOTOR_BOOTLOADER_VERSION_ADDR, &read_data, 1)) {
        *fw = read_data;
        return true;
    }
    return false;
}

bool M5UnitStepMotor::getUID(uint8_t (&uid)[UNIT_STEPMOTOR_UID_LENGTH])
{
    if (!i2cReadBytes(_addr, UNIT_STEPMOTOR_UID_ADDR, uid, UNIT_STEPMOTOR_UID_LENGTH)) {
        memset(uid, 0, sizeof(uid));
        return false;
    }
    return true;
}

void M5UnitStepMotor::jumpBootloader(void)
{
    uint8_t value = 1;
    i2cWriteBytes(_addr, JUMP_TO_BOOTLOADER_REG, &value, 1);
}

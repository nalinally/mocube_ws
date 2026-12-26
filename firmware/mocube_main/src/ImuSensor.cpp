#include "ImuSensor.h"

namespace {

// BMI270_Class は測定範囲を変えないので、BMI270 の初期値のまま
constexpr float ACCEL_G_PER_LSB = 8.0f / 32768.0f;       // ±8 g
constexpr float GYRO_DPS_PER_LSB = 2000.0f / 32768.0f;   // ±2000 deg/s

constexpr uint8_t REG_CHIP_ID = 0x00;          // BMI270 なら 0x24
constexpr uint8_t REG_INTERNAL_STATUS = 0x21;  // 下位 4 bit が 1 なら初期化成功

}  // namespace

void ImuSensor::begin()
{
    if (config::IMU_REPORT_INTERVAL_MS == 0) {
        return;
    }
    _lastBegin = millis();
    _isAtomS3 = M5.getBoard() == m5::board_t::board_M5AtomS3;
    if (_isAtomS3) {
        _mpu6886.begin();
        _lastSample = _lastBegin;  // 起動にかかった時間を「読めていない時間」に数えない
        return;
    }
    _ready = M5.getBoard() == m5::board_t::board_M5AtomS3R &&
             _bmi270.begin() != m5::IMU_Base::imu_spec_none &&
             (_bmi270.readRegister8(REG_INTERNAL_STATUS) & 0x0F) == 1;
    Serial.println(_ready ? String("IMU: ready") : "IMU: " + describeFailure());
}

bool ImuSensor::update(unsigned long now)
{
    if (config::IMU_REPORT_INTERVAL_MS == 0) {
        return false;
    }
    if (_isAtomS3) {
        if (!_mpu6886.update(now, _sample.accel, _sample.gyro)) {
            return false;
        }
        _lastSample = now;
        return true;
    }
    if (now - _lastSample >= RESTART_MS && now - _lastBegin >= RESTART_MS) {
        begin();
        return false;
    }
    if (!_ready || now - _lastPoll < config::IMU_REPORT_INTERVAL_MS) {
        return false;
    }

    m5::IMU_Base::imu_raw_data_t raw;
    constexpr int WANTED = m5::IMU_Base::imu_spec_accel | m5::IMU_Base::imu_spec_gyro;
    if ((_bmi270.getImuRawData(&raw) & WANTED) != WANTED) {
        return false;  // まだ新しい値が無い。次の loop でやり直す
    }
    _lastPoll = now;
    _lastSample = now;
    for (int i = 0; i < 3; ++i) {
        _sample.accel[i] = raw.accel.value[i] * ACCEL_G_PER_LSB;
        _sample.gyro[i] = raw.gyro.value[i] * GYRO_DPS_PER_LSB;
    }
    return true;
}

String ImuSensor::describeFailure()
{
    if (_isAtomS3) {
        return String("board=") + static_cast<int>(M5.getBoard()) + "," + _mpu6886.describeFailure();
    }
    return String("ready=") + _ready + ",board=" + static_cast<int>(M5.getBoard()) +
           ",chipId=0x" + String(_bmi270.readRegister8(REG_CHIP_ID), HEX) +
           ",status=0x" + String(_bmi270.readRegister8(REG_INTERNAL_STATUS), HEX);
}

#pragma once

#include <Arduino.h>
#include <M5Unified.h>
#include <utility/imu/BMI270_Class.hpp>

#include "Config.h"

/**
 * AtomS3R 内蔵の IMU (BMI270) を読む。
 *
 * IMU は内部 I2C (SDA = G45, SCL = G0, アドレス 0x68) にあり、赤外線受信のピンとは別なので、
 * M5Unified の I2C と BMI270 のドライバをそのまま使える。ただし M5.Imu は使わない
 * (入れている版の M5.Imu は BMI270 を 0x69 で探すので、0x68 の AtomS3R では見つからない)。
 *
 * AtomS3 (R の付かないほう) の IMU は MPU6886 で、赤外線受信 (G38 / G39) とピンが重なる。対応していない。
 */
class ImuSensor {
public:
    // IMU の軸のままの値 (取り付けの傾きの補正は PC で行う)
    struct Sample {
        float accel[3];  // [g]
        float gyro[3];   // [deg/s]
    };

    // M5.begin() の後に呼ぶ。BMI270 の設定ファイル (8 KB) を送るので 0.2 秒ほどかかる
    void begin();

    // 毎 loop 呼ぶ。新しい値が揃ったら true (config::IMU_REPORT_INTERVAL_MS ごと)
    bool update(unsigned long now);

    const Sample& sample() const { return _sample; }

    // 値が ms ミリ秒以上揃っていないか
    bool isStalled(unsigned long now, unsigned long ms) const
    {
        return config::IMU_REPORT_INTERVAL_MS != 0 && now - _lastSample >= ms;
    }

    // 読めない理由。名前=値 をカンマでつないだもの (IMUERR で送る)
    String describeFailure();

private:
    static constexpr uint8_t ADDRESS = 0x68;
    // これだけ値が来なければ初期化しなおす (その間 0.2 秒ほど loop が止まる)
    static constexpr unsigned long RESTART_MS = 10000;

    m5::BMI270_Class _bmi270{ADDRESS, 400000, &m5::In_I2C};
    bool _ready = false;
    unsigned long _lastBegin = 0;
    unsigned long _lastPoll = 0;
    unsigned long _lastSample = 0;
    Sample _sample = {};
};

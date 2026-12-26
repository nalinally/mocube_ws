#pragma once

#include <Arduino.h>

#include "Config.h"
#include "NeighborDetector.h"

/**
 * AtomS3 (R の付かないほう) 内蔵の IMU (MPU6886) を読む。ImuSensor が機種を見て使う。
 *
 * IMU の I2C (SDA = G38, SCL = G39) は、赤外線受信の ch1 / ch2 と同じピンにつながっている。
 * M5.Imu で普通に読むと、I2C の波形が赤外線のエッジとして数えられ、赤外線の信号で I2C も壊れる。
 * そこで、2 本とも HIGH で、NEC の間隔から次の mark までに余裕があると分かる瞬間にだけ
 * (IrNecReceiver::pauseSharedPins)、受信の割り込みを止めて短い I2C (約 0.25 ms) を自前で送る。
 * それでも途中で赤外線が来たら (フレームの合間に次のフレームが始まったとき)、線の食い違いを見つけてすぐやめ、
 * 値を捨てて次の loop でやり直す。気づかずに続けると、読み取りのつもりの通信が IMU への書き込みになりうる。
 * やめたときは IMU が SDA を LOW のまま離さないことがあるので、クロックを送って離させる (recoverBus)。
 *
 * 初期化も 1 loop に 1 レジスタずつ進めるので、loop を止めない。
 */
class Mpu6886Reader {
public:
    // 最後に値が揃ってからの、読めなかった理由ごとの回数
    struct Failures {
        // 線が LOW のままで通信を始められなかった。回路の電源が入っていないと、電源の無い受信モジュールに
        // 引かれて LOW になりうる
        uint32_t sdaLow = 0;
        uint32_t sclLow = 0;
        uint32_t busy = 0;         // 赤外線の合間が無かった
        uint32_t noAck = 0;        // IMU が応答しなかった
        uint32_t interrupted = 0;  // 途中で赤外線が来た
        uint32_t slow = 0;         // 時間がかかりすぎた
        uint32_t lastUs = 0;       // 最後の読み取りにかかった時間 [us]
        int whoAmI = -1;           // 読めた WHO_AM_I (まだなら -1。MPU6886 なら 25)
    };

    explicit Mpu6886Reader(NeighborDetector& neighbors) : _neighbors(neighbors) {}

    // NeighborDetector::begin() の後に呼ぶ (先だとピンの設定が上書きされる)
    void begin();

    // 毎 loop 呼ぶ。加速度 [g] と角速度 [deg/s] (3 軸ずつ) が揃ったら書き込んで true
    // (config::IMU_REPORT_INTERVAL_MS ごと)
    bool update(unsigned long now, float* accel, float* gyro);

    // 読めない理由ごとの回数。名前=値 をカンマでつないだもの
    String describeFailure() const;

private:
    NeighborDetector& _neighbors;
    float _accel[3] = {};           // 先に読んだ加速度 (角速度が揃うまで持つ)
    Failures _failures;

    int _step = 0;                  // 初期化の進み具合
    unsigned long _waitUntil = 0;   // この時刻まで初期化・読み取りをしない
    unsigned long _lastSample = 0;
    unsigned long _lastCheck = 0;
    unsigned long _lastIdle = 0;    // SDA が最後に HIGH だった時刻
    bool _needsRecovery = false;    // 通信を途中でやめた。IMU が SDA を離していないかもしれない
    bool _slaveSending = false;     // 途中でやめたとき、IMU がデータを送っていた
    bool _haveAccel = false;        // 加速度は読めて、角速度がまだ
    bool _reportedMissing = false;

    void initialize(unsigned long now);
    void recoverBus();

    // 赤外線の空きを待たずに 1 回だけ試す。読めなければ false
    bool readRegisters(uint8_t reg, uint8_t* data, size_t length);
    bool writeRegister(uint8_t reg, uint8_t value);
    // 通信を終えて受信を再開する。通信がうまくいき、途中で赤外線も来ていなければ true
    bool finish(bool ok);
};

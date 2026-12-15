#pragma once

#include <Arduino.h>
#include <IcsHardSerialClass.h>

#include "Config.h"
#include "Protocol.h"

/**
 * ICS (Serial1) 経由で KRS サーボを動かし、最後に送った指令を覚えておく。
 * ここで覚えている状態は「送った指令」であって、サーボから読み返した値ではない。
 */
class ServoController {
public:
    enum class Mode {
        Free,      // 脱力 (setFree)
        Position,  // 角度指令中 (setPos)
    };

    // サーボへの書き込みが返事を受け取れたか
    enum class Result {
        NotTried,  // まだ書き込んでいない
        Ok,
        Failed,    // KRS_TIMEOUT_MS 以内に返事が無かった (電源が入っていない / 配線 / ID 違い)
    };

    ServoController();

    void begin();

    // 全サーボに config::KRS_STRETCH (ストレッチ) と config::KRS_CURRENT_LIMIT (電流制限) を書き込む。
    // サーボが起動しきってから呼ぶこと。両方書き込めたサーボの数を返す (stretchResult はその結果)
    int applyStretch();

    // setPosWd の指令が途絶えたサーボを止める。Wi-Fi が切れている間も呼ぶこと
    void update(unsigned long now);

    // deg: -KRS_MAX_DEG..KRS_MAX_DEG (0 が中央)。ICS のポジションへは degPos() で変換する
    bool setPosition(int servoId, float deg);
    // setPosition と同じだが、KRS_WATCHDOG_MS の間に更新が無ければ 0 にする。deg が 0 なら監視しない
    bool setPositionWithWatchdog(int servoId, float deg, unsigned long now);
    bool setFree(int servoId);
    void setFreeAll();
    // 全サーボに電流制限 (1..63、1 ≒ 0.1 A) を書き込む。範囲外なら何もせず -1、それ以外は書き込めたサーボの数。
    // 返事の無いサーボは 1 台ごとに KRS_TIMEOUT_MS 止まる
    int setCurrentLimitAll(int limit);

    // "KRS,setPos,<servo>,<deg>" / "KRS,setPosWd,<servo>,<deg>"
    // "KRS,setFree,<servo>" / "KRS,setFreeAll" / "KRS,setCurAll,<limit>"
    void handleCommand(const protocol::Packet& packet);

    Mode mode(int servoId) const { return _modes[servoId]; }
    Result stretchResult(int servoId) const { return _stretchResults[servoId]; }
    // 最後の setPos / setPosWd / setFree の結果
    Result commandResult(int servoId) const { return _commandResults[servoId]; }
    float position(int servoId) const { return _positions[servoId]; }  // [deg]

    // 最後の指令に返事があったサーボの電流を getCur で読む。読んだサーボの数を返す
    int readCurrents();
    // readCurrents で読んだ ICS の電流値 (0..63 正転 / 64..127 逆転)。読まなかった・読めなかったら -1
    int current(int servoId) const { return _currents[servoId]; }

private:
    IcsHardSerialClass _krs;

    Mode _modes[config::KRS_SERVO_COUNT];
    float _positions[config::KRS_SERVO_COUNT];  // [deg]
    bool _watched[config::KRS_SERVO_COUNT];  // setPosWd の監視中か
    unsigned long _lastUpdate[config::KRS_SERVO_COUNT];  // 監視中の指令を最後に受けた時刻 [ms]
    Result _stretchResults[config::KRS_SERVO_COUNT];
    Result _commandResults[config::KRS_SERVO_COUNT];
    int _currents[config::KRS_SERVO_COUNT];

    static Result toResult(int icsReturn);

    static bool isValidId(int servoId);
};

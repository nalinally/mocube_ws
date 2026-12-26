#pragma once

#include <Arduino.h>

// ============================================================
// PC (device_manager) とのUDPテキストプロトコル。
// 1パケット = "COMMAND,arg1,arg2,..." の1行 (カンマ区切り)。
// 仕様の一覧はワークスペース直下の README.md を参照。
//
// モジュール -> PC (ブロードキャスト):
//   REGISTER,<MAC>
//   HEARTBEAT,<MAC>
//   NEIGHBOR,<MAC>,<ch>,<address>
//   SERVO,<MAC>,<stretch>,<command>   サーボごとの書き込み結果。どちらもサーボ 0..5 の順に 1 文字ずつ
//                                     o = 成功 / x = 失敗 (返事なし) / - = まだ書き込んでいない
//                                     stretch = 起動時のストレッチ, command = 最後の setPos / setFree
//   CUR,<MAC>,<c0>,...,<c5>           サーボ 0..5 の電流 (ICS の値 0..127)。読まなかったサーボは -1
//   IMU,<MAC>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>  加速度 [g] と角速度 [deg/s]。IMU の軸のまま
//   IMUERR,<MAC>,<名前>=<値>,...
//                                     IMU が読めていないときだけ。理由ごとの回数 (ImuSensor::Failures)
//
// PC -> モジュール (ユニキャスト):
//   ID,<id>                    REGISTER への応答
//   ACK,<id>                   HEARTBEAT への応答
//   KRS,setPos,<servo>,<deg>   (ServoController) deg は -135..135、小数可
//   KRS,setPosWd,<servo>,<deg> (ServoController) setPos と同じだが、更新が途絶えたら 0 にする
//   KRS,setFree,<servo>        (ServoController)
//   KRS,setFreeAll             (ServoController)
//   KRS,setCurAll,<limit>      (ServoController) 全サーボの電流制限 1..63 (1 ≒ 0.1 A)。起動時の KRS_CURRENT_LIMIT を上書き
//   IR,send,<raw>              (NeighborDetector)
// ============================================================

namespace protocol {

namespace command {
constexpr const char* REGISTER = "REGISTER";
constexpr const char* HEARTBEAT = "HEARTBEAT";
constexpr const char* NEIGHBOR = "NEIGHBOR";
constexpr const char* SERVO = "SERVO";
constexpr const char* CUR = "CUR";
constexpr const char* IMU = "IMU";
constexpr const char* IMUERR = "IMUERR";
constexpr const char* ID = "ID";
constexpr const char* ACK = "ACK";
constexpr const char* KRS = "KRS";
constexpr const char* IR = "IR";
}  // namespace command

// 受信パケットをカンマで分割したもの
struct Packet {
    static constexpr int MAX_FIELDS = 8;

    String fields[MAX_FIELDS];
    int count = 0;  // 有効なフィールド数 (MAX_FIELDS で頭打ち)

    const String& command() const { return fields[0]; }

    // index 番目のフィールド。存在しなければ空文字列
    const String& at(int index) const;
};

// text を Packet に分割する。MAX_FIELDS を超えるフィールドは捨てる。
void parse(const String& text, Packet& out);

String makeRegister(const String& mac);
String makeHeartbeat(const String& mac);
String makeNeighbor(const String& mac, uint8_t channel, uint8_t address);
// stretch / command はサーボ 0..5 の結果を 1 文字ずつ並べたもの (o / x / -)
String makeServo(const String& mac, const String& stretch, const String& command);
// currents はサーボ 0..5 の電流 (読まなかったサーボは -1)
String makeCurrent(const String& mac, const int* currents, int count);
// accel は加速度 [g]、gyro は角速度 [deg/s] (どちらも 3 軸)
String makeImu(const String& mac, const float* accel, const float* gyro);

}  // namespace protocol

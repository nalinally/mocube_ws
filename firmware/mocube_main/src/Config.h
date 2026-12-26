#pragma once

#include <Arduino.h>

// ============================================================
// ハードウェア構成・タイミング・通信設定をすべてここに集約する。
// 配線やPC側の設定を変えたときはこのファイルだけを見ればよい。
// (Wi-Fi の SSID / パスワードは include/WifiSecrets.h)
// ============================================================

namespace config {

// ------------------------------------------------------------
// Pin configuration
// ------------------------------------------------------------
//
// AtomS3 exposes G5/G6/G7/G8/G38/G39 as bottom GPIOs.
// KRS (atoms3-ics-shield) uses G5/G6/G7, so IR must not use those pins.
//
// IR RX (index = チャンネル番号 = PC側の面 "u" / "r" / "f"):
//   ch0 = G8   -> "u"
//   ch1 = G38  -> "r"
//   ch2 = G39  -> "f"
//
// IR TX:
//   G1 (HY2.0-4P yellow/white-side GPIO)
//
// Indicator LED:
//   G2 (HY2.0-4P)
//
// KRS ICS (TX / RX / EN):
//   G5 / G6 / G7
//
// IMU の I2C (マイコンの中の配線なので変えられない):
//   AtomS3R (BMI270)  SDA = G45, SCL = G0 … ここのピンとは重ならない
//   AtomS3  (MPU6886) SDA = G38, SCL = G39 … IR RX の ch1 / ch2 と共用。Mpu6886Reader が赤外線の合間に読む

constexpr uint8_t IR_RX_PINS[3] = {G8, G38, G39};
constexpr uint8_t IR_TX_PIN = G1;
constexpr uint8_t INDICATOR_PIN = G2;

constexpr uint8_t IMU_SDA_PIN = G38;  // AtomS3 のときだけ使う
constexpr uint8_t IMU_SCL_PIN = G39;

constexpr uint8_t KRS_ICS_TX = G5;
constexpr uint8_t KRS_ICS_RX = G6;
constexpr uint8_t KRS_ICS_EN = G7;


// ------------------------------------------------------------
// KRS servo (ICS)
// ------------------------------------------------------------

constexpr long KRS_BAUDRATE = 115200;
// サーボの返事を待つ時間。サーボは 1 ms 以内に返事をするので十分な余裕がある。
// 長いと、サーボの電源が入っていないときに指令 1 回ごとに loop がこれだけ止まる
// (起動時のストレッチ書き込みは 6 台 x 3 回なので、1000 ms だと約 18 秒止まっていた)
constexpr int KRS_TIMEOUT_MS = 50;
constexpr int KRS_SERVO_COUNT = 6;  // ICS ID 0..5
// setPos で受け付ける角度 [deg]。±135 が ICS のポジション 3500..11500 に当たる
// (回転モードのサーボでは回転の速さと向き。0 で停止)
constexpr float KRS_MAX_DEG = 135.0f;
// setPosWd の指令がこの時間更新されなければ、そのサーボを止める (PC や Wi-Fi が落ちたときの保護)
constexpr unsigned long KRS_WATCHDOG_MS = 1000;
// 起動時に全サーボへ書き込むストレッチ (保持力) 1 (柔らかい) .. 127 (硬い)。
// 書き込みに失敗したサーボは、ICS マネージャーで設定した値のまま動く
constexpr unsigned int KRS_STRETCH = 60;
// 起動時に全サーボへ書き込む電流制限 1 (低い) .. 63 (高い)。ICS の電流値は 1 ≒ 0.1 A なので 6 ≒ 0.6 A。
// 正転・逆転どちらにも同じ制限がかかる。getCur で読む電流 (CUR) と同じ単位。
// サーボの RAM に書くだけなので、サーボの電源を切ると ICS マネージャーで設定した値に戻る。
// PC から KRS,setCurAll,<limit> で変えられる (device_manager の current_limit パラメータ)
constexpr unsigned int KRS_CURRENT_LIMIT = 6;
// ストレッチ・電流制限の書き込みを試す回数 (1 台・1 項目あたり)
constexpr int KRS_STRETCH_TRIES = 3;
// 起動してからストレッチ・電流制限を書き込むまでに、サーボの起動を待つ時間
constexpr unsigned long KRS_BOOT_WAIT_MS = 1000;


// ------------------------------------------------------------
// Indicator LED (ID 表示)
// ------------------------------------------------------------

// ID + 1 回点滅してから ID_BLINK_GAP_MS 消灯、を繰り返す
constexpr unsigned long ID_BLINK_PERIOD_MS = 250;  // 点滅 1 回の周期 (前半 ON / 後半 OFF)
constexpr unsigned long ID_BLINK_GAP_MS = 1000;    // 点滅の区切りの消灯時間


// ------------------------------------------------------------
// IR
// ------------------------------------------------------------

constexpr uint32_t IR_CARRIER_HZ = 38000;

// 隣接モジュール検出用ビーコン: address = 自分のID, command = この値
constexpr uint8_t IR_BEACON_COMMAND = 0x00;
constexpr unsigned long IR_BEACON_INTERVAL_MS = 100;

// この時間内にビーコンを受けた面を「今も隣にいる」として画面で強調する
constexpr unsigned long IR_NEIGHBOR_FRESH_MS = 500;


// ------------------------------------------------------------
// UDP (PC 側 device_manager の port パラメータと合わせる)
// ------------------------------------------------------------

constexpr uint16_t UDP_PORT = 5000;


// ------------------------------------------------------------
// PC link timing
// ------------------------------------------------------------

constexpr unsigned long REGISTER_INTERVAL_MS = 2000;   // ID未取得の間だけ送る
constexpr unsigned long HEARTBEAT_INTERVAL_MS = 1000;
constexpr unsigned long PC_TIMEOUT_MS = 3000;          // ACKがこれだけ来なければPC切断扱い
// サーボの書き込み結果 (SERVO) を送る間隔。結果が変わったときはすぐ送る
constexpr unsigned long SERVO_REPORT_INTERVAL_MS = 1000;
// サーボの電流 (CUR) を読んで送る間隔。読むのは最後の指令に返事があったサーボだけ
// (返事の無いサーボを読むと 1 台ごとに KRS_TIMEOUT_MS 止まるため)
constexpr unsigned long CURRENT_REPORT_INTERVAL_MS = 50;
// IMU を読んで送る間隔 (IMU)。0 なら IMU に一切触らない (赤外線への影響を切り分けるとき用)
constexpr unsigned long IMU_REPORT_INTERVAL_MS = 50;
// IMU がこれだけ読めていなければ、読めない理由 (IMUERR) をこの間隔で送る
constexpr unsigned long IMU_ERROR_INTERVAL_MS = 5000;

}  // namespace config

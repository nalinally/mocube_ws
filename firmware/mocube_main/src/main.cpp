// ============================================================
// mocube モジュール (M5Stack AtomS3) のエントリポイント。
//
// 各機能はクラスに分かれていて、ここでは生成・初期化・loop の呼び出し順と
// PC からのコマンドの振り分けだけを書く。
//
//   PcLink           Wi-Fi / UDP / ID登録 / heartbeat / コマンド振り分け
//   ServoController  KRS サーボ (ICS)
//   NeighborDetector 赤外線ビーコンによる隣接モジュール検出
//   StatusDisplay    LCD 表示
//   IdIndicator      インジケータ LED の点滅で ID を表示
//   ImuSensor        内蔵 IMU の加速度・角速度
//   (reportServoResults はサーボの書き込み結果を、reportServoCurrents は電流を PC に送る)
//
// 新しい機能を足すときの基本形:
//   1. begin() / update(now) / handleCommand(packet) を持つクラスを作る
//   2. 下でグローバルに生成し、setup() で begin()、loop() で update()
//   3. PC から操作するなら pcLink.onCommand("CMD", ...) で登録する
//   4. Protocol.h とワークスペース README のプロトコル表に追記する
// ============================================================

#include <Arduino.h>
#include <M5AtomS3.h>

#include "Config.h"
#include "IdIndicator.h"
#include "ImuSensor.h"
#include "NeighborDetector.h"
#include "PcLink.h"
#include "Protocol.h"
#include "ServoController.h"
#include "StatusDisplay.h"

#if __has_include("WifiSecrets.h")
#include "WifiSecrets.h"
#else
#error "include/WifiSecrets.h がありません。include/WifiSecrets.example.h をコピーして作成してください"
#endif


PcLink pcLink;
ServoController servos;
NeighborDetector neighbors(pcLink);
ImuSensor imu(neighbors);
StatusDisplay display;
IdIndicator indicator;


// サーボの書き込み結果を 1 文字ずつ並べる (サーボ 0..5 の順)
static char resultChar(ServoController::Result result)
{
    switch (result) {
    case ServoController::Result::Ok:
        return 'o';
    case ServoController::Result::Failed:
        return 'x';
    default:
        return '-';
    }
}

// サーボの書き込み結果を PC に送る。結果が変わったときはすぐ、変わらなくても
// SERVO_REPORT_INTERVAL_MS ごとに送る (起動時のストレッチは Wi-Fi に繋がる前に終わるので、
// あとから PC を起動しても見えるように送り続ける)
static void reportServoResults(unsigned long now)
{
    static String lastSent;
    static unsigned long lastSentAt = 0;

    if (!pcLink.isWiFiConnected()) {
        lastSent = "";  // 繋がったらすぐ送る
        return;
    }

    String stretch;
    String command;
    for (int i = 0; i < config::KRS_SERVO_COUNT; ++i) {
        stretch += resultChar(servos.stretchResult(i));
        command += resultChar(servos.commandResult(i));
    }
    const String packet = protocol::makeServo(pcLink.mac(), stretch, command);

    if (packet == lastSent && now - lastSentAt < config::SERVO_REPORT_INTERVAL_MS) {
        return;
    }

    pcLink.broadcast(packet);
    lastSent = packet;
    lastSentAt = now;
}


// CURRENT_REPORT_INTERVAL_MS ごとにサーボの電流を読んで PC に送る。
// 読めたサーボが 1 台も無ければ送らない (Wi-Fi が切れている間は読まない)
static void reportServoCurrents(unsigned long now)
{
    static unsigned long lastReadAt = 0;

    if (!pcLink.isWiFiConnected() || now - lastReadAt < config::CURRENT_REPORT_INTERVAL_MS) {
        return;
    }
    lastReadAt = now;

    if (servos.readCurrents() == 0) {
        return;
    }
    int currents[config::KRS_SERVO_COUNT];
    for (int i = 0; i < config::KRS_SERVO_COUNT; ++i) {
        currents[i] = servos.current(i);
    }
    pcLink.broadcast(protocol::makeCurrent(pcLink.mac(), currents, config::KRS_SERVO_COUNT));
}


// IMU が読めていないときに、理由を PC に送る (IMU_ERROR_INTERVAL_MS ごと)
static void reportImuError(unsigned long now)
{
    static unsigned long lastSentAt = 0;

    if (!pcLink.isWiFiConnected() || now - lastSentAt < config::IMU_ERROR_INTERVAL_MS ||
        !imu.isStalled(now, config::IMU_ERROR_INTERVAL_MS)) {
        return;
    }
    lastSentAt = now;

    pcLink.broadcast(String(protocol::command::IMUERR) + "," + pcLink.mac() + "," +
                     imu.describeFailure());
}


void setup()
{
    delay(5000);
    // サーボは電源が入った瞬間に信号線が High でないと ICS モードで立ち上がらず、
    // 電源を入れなおすまで指令を受け付けない。サーボは回路の電源と同時に起動するので、
    // ほかの初期化より先に EN を Low (受信側) にして送信バッファ U3 を信号線から切り離し、
    // 信号線をプルアップ R3 で High に保つ。
    // ただし AtomS3 が起動するまでの間は EN が浮くので、これだけでは間に合わない。
    // 基板の EN_PIN と GND の間に 10kΩ のプルダウンを後付けして直した (2026-12-06)。ここはその補助
    pinMode(config::KRS_ICS_EN, OUTPUT);
    digitalWrite(config::KRS_ICS_EN, LOW);
    servos.begin();

    auto cfg = M5.config();
    // IMU は M5.Imu では見つからないので、ImuSensor が読む (理由は ImuSensor.h)
    cfg.internal_imu = false;

    M5.begin(cfg);

    Serial.begin(115200);

    delay(500);

    indicator.begin();
    display.begin();

    // Wi-Fi は繋がるのを待たない。Wi-Fi が無くても赤外線やサーボの表示を確認できるようにするため
    pcLink.startWiFi(WIFI_SSID, WIFI_PASSWORD);

    display.update(pcLink, servos, neighbors, imu, millis());

    // 以前は Wi-Fi の接続待ちがサーボの起動待ちを兼ねていたので、そのぶん待ってから書き込む
    delay(config::KRS_BOOT_WAIT_MS);
    servos.applyStretch();
    neighbors.begin();
    imu.begin();

    pcLink.onCommand(protocol::command::KRS, [](const protocol::Packet& packet) {
        servos.handleCommand(packet);
    });
    pcLink.onCommand(protocol::command::IR, [](const protocol::Packet& packet) {
        neighbors.handleCommand(packet);
    });

    pcLink.begin(config::UDP_PORT);
}


void loop()
{
    M5.update();

    // ISR は常時エッジを記録し、ここで NEC をデコードする。
    // Wi-Fi 切断中も止めない (止めるとリングバッファが溢れる)。
    neighbors.updateReceiver();

    // PC とつながらないときこそ必要なので、PC との通信より先に呼ぶ
    servos.update(millis());

    const unsigned long now = millis();

    // Wi-Fi が切れている間は PC 接続状態を落とすだけで、ほかの処理は止めない
    pcLink.update(now);
    display.update(pcLink, servos, neighbors, imu, now);
    indicator.update(pcLink.id(), now);
    reportServoResults(now);
    reportServoCurrents(now);

    if (imu.update(now)) {
        const ImuSensor::Sample& sample = imu.sample();
        pcLink.broadcast(protocol::makeImu(pcLink.mac(), sample.accel, sample.gyro));
    }

    reportImuError(now);

    neighbors.updateBeacon(now);

    // No delay is required for IR reception.
    // The receiver uses a ring buffer, so the loop can perform
    // other work without immediately losing an edge.
}

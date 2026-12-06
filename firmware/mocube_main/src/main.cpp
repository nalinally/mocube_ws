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
StatusDisplay display;
IdIndicator indicator;


void setup()
{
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

    M5.begin(cfg);

    Serial.begin(115200);

    delay(500);

    indicator.begin();
    display.begin();
    display.showConnecting();
    pcLink.connectWiFi(WIFI_SSID, WIFI_PASSWORD, [] {
        display.showConnectingProgress();
    });

    display.update(pcLink, servos, neighbors, millis());

    // サーボの起動を待つため、Wi-Fi の接続のあとで書き込む
    servos.applyStretch();
    neighbors.begin();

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

    // PC とつながらないときこそ必要なので、Wi-Fi の判定より先に呼ぶ
    servos.update(millis());

    if (!pcLink.isWiFiConnected()) {

        pcLink.handleWiFiLost();
        indicator.stop();  // 下の delay で点滅が乱れて回数を数え違えるので消しておく
        display.update(pcLink, servos, neighbors, millis());

        delay(config::WIFI_RETRY_DELAY_MS);
        return;
    }

    const unsigned long now = millis();

    pcLink.update(now);
    display.update(pcLink, servos, neighbors, now);
    indicator.update(pcLink.id(), now);

    neighbors.updateBeacon(now);

    // No delay is required for IR reception.
    // The receiver uses a ring buffer, so the loop can perform
    // other work without immediately losing an edge.
}

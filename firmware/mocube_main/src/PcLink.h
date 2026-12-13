#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <functional>

#include "Protocol.h"

/**
 * Wi-Fi 接続と、PC (device_manager) との UDP リンクを管理する。
 *
 * - ID 未取得の間は REGISTER を定期ブロードキャストし、"ID,<id>" で ID を得る
 * - HEARTBEAT を定期ブロードキャストし、"ACK,<id>" で PC 接続中と判断する
 * - ID / ACK 以外のコマンドは onCommand() で登録したハンドラへ振り分ける
 *
 * 新しい PC -> モジュール コマンドを追加するときは、機能側のクラスに
 * handleCommand(const protocol::Packet&) を作り main.cpp で onCommand() する。
 */
class PcLink {
public:
    using CommandHandler = std::function<void(const protocol::Packet&)>;

    // Wi-Fi への接続を始める。繋がるのを待たずに戻る (Wi-Fi が無くてもセンサを確認できるように)。
    // 切れたら自動で繋ぎなおす
    void startWiFi(const char* ssid, const char* password);

    // ポートを覚える (startWiFi の後に呼ぶ)。UDP は Wi-Fi に繋がったときに開く
    void begin(uint16_t port);

    // 毎 loop 呼ぶ。Wi-Fi に繋がった瞬間に UDP を開いて REGISTER を送り、
    // 繋がっている間は受信1パケットの処理と REGISTER / HEARTBEAT / タイムアウト判定をする。
    // Wi-Fi が切れている間は PC 接続状態を落とすだけ
    void update(unsigned long now);

    void onCommand(const char* command, CommandHandler handler);

    void broadcast(const String& message);

    bool isWiFiConnected() const;
    bool isPcConnected() const { return _pcConnected; }
    int id() const { return _id; }  // 未取得なら -1
    const String& mac() const { return _mac; }

private:
    static constexpr int MAX_HANDLERS = 8;
    static constexpr size_t RX_BUFFER_SIZE = 256;

    struct HandlerEntry {
        const char* command = nullptr;
        CommandHandler handler;
    };

    WiFiUDP _udp;
    uint16_t _port = 0;
    bool _udpStarted = false;
    bool _wifiWasConnected = false;

    String _mac;
    int _id = -1;
    bool _pcConnected = false;

    unsigned long _lastRegister = 0;
    unsigned long _lastHeartbeat = 0;
    unsigned long _lastPcAck = 0;

    HandlerEntry _handlers[MAX_HANDLERS];
    int _handlerCount = 0;

    IPAddress broadcastAddress() const;
    void onWiFiConnected();

    // 1パケット受信して処理。表示更新が必要なら true
    void receive();
    void dispatch(const protocol::Packet& packet);
};

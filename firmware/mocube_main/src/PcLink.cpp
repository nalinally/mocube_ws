#include "PcLink.h"

#include "Config.h"

void PcLink::startWiFi(const char* ssid, const char* password)
{
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid, password);

    Serial.println("WiFi connecting (in background)");
}

void PcLink::begin(uint16_t port)
{
    _port = port;
    _mac = WiFi.macAddress();
}

void PcLink::onWiFiConnected()
{
    Serial.println("WiFi connected!");

    Serial.print("IP: ");
    Serial.println(WiFi.localIP());

    Serial.print("MAC: ");
    Serial.println(WiFi.macAddress());

    // 送信元ポートもこのポートになるので、PC は同じポートに返信してくる
    if (!_udpStarted) {
        _udp.begin(_port);
        _udpStarted = true;
    }

    broadcast(protocol::makeRegister(_mac));
    _lastRegister = millis();
}

bool PcLink::isWiFiConnected() const
{
    return WiFi.status() == WL_CONNECTED;
}

void PcLink::onCommand(const char* command, CommandHandler handler)
{
    if (_handlerCount >= MAX_HANDLERS) {
        Serial.printf("PcLink: too many handlers, ignored %s\n", command);
        return;
    }

    _handlers[_handlerCount].command = command;
    _handlers[_handlerCount].handler = handler;
    ++_handlerCount;
}

void PcLink::update(unsigned long now)
{
    const bool wifi = isWiFiConnected();

    if (wifi && !_wifiWasConnected) {
        onWiFiConnected();
    }
    else if (!wifi && _wifiWasConnected) {
        Serial.println("WiFi lost");
    }
    _wifiWasConnected = wifi;

    if (!wifi) {
        _pcConnected = false;
        return;
    }

    receive();

    if (_id < 0 &&
        now - _lastRegister >= config::REGISTER_INTERVAL_MS) {

        _lastRegister = now;
        broadcast(protocol::makeRegister(_mac));
    }

    if (now - _lastHeartbeat >= config::HEARTBEAT_INTERVAL_MS) {

        _lastHeartbeat = now;
        broadcast(protocol::makeHeartbeat(_mac));
    }

    if (now - _lastPcAck >= config::PC_TIMEOUT_MS && _pcConnected) {

        _pcConnected = false;

        Serial.println("PC connection lost");
    }
}

IPAddress PcLink::broadcastAddress() const
{
    const IPAddress ip = WiFi.localIP();
    const IPAddress mask = WiFi.subnetMask();

    IPAddress broadcast;

    for (int i = 0; i < 4; ++i) {
        broadcast[i] =
            (ip[i] & mask[i]) |
            (~mask[i] & 0xFF);
    }

    return broadcast;
}

void PcLink::broadcast(const String& message)
{
    // Wi-Fi が無くても赤外線などは動かすので、送れないときは黙って捨てる
    if (!_udpStarted || !isWiFiConnected()) {
        return;
    }

    _udp.beginPacket(broadcastAddress(), _port);
    _udp.print(message);
    _udp.endPacket();
}

void PcLink::receive()
{
    const int packetSize = _udp.parsePacket();

    if (packetSize <= 0) {
        return;
    }

    char buffer[RX_BUFFER_SIZE];

    const int length =
        _udp.read(buffer, sizeof(buffer) - 1);

    if (length <= 0) {
        return;
    }

    buffer[length] = '\0';

    protocol::Packet packet;
    protocol::parse(String(buffer), packet);

    dispatch(packet);
}

void PcLink::dispatch(const protocol::Packet& packet)
{
    const String& command = packet.command();

    // ID assignment: "ID,<id>"
    if (command == protocol::command::ID && packet.count >= 2) {

        _id = packet.at(1).toInt();

        _lastPcAck = millis();
        _pcConnected = true;

        Serial.print("Assigned ID: ");
        Serial.println(_id);

        return;
    }

    // Heartbeat ACK: "ACK,<id>"
    // ACK は PC がこのモジュール宛てに返すので、ID が違えば PC の台帳に合わせる
    // (PC の台帳を消した / 別の台帳で起動した場合に食い違う)
    if (command == protocol::command::ACK && packet.count >= 2) {

        const int receivedID = packet.at(1).toInt();

        if (receivedID != _id) {
            Serial.printf("ID changed by ACK: %d -> %d\n", _id, receivedID);
            _id = receivedID;
        }

        _lastPcAck = millis();
        _pcConnected = true;

        Serial.println("PC heartbeat OK");

        return;
    }

    for (int i = 0; i < _handlerCount; ++i) {
        if (command == _handlers[i].command) {
            _handlers[i].handler(packet);
            return;
        }
    }

    // 他モジュールの REGISTER / HEARTBEAT / NEIGHBOR ブロードキャストも
    // 届くので、未知のコマンドは黙って無視する。
}

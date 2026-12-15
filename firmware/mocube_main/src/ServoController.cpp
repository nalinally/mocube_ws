#include "ServoController.h"

ServoController::ServoController()
    : _krs(
          &Serial1,
          config::KRS_ICS_EN,
          config::KRS_BAUDRATE,
          config::KRS_TIMEOUT_MS)
{
    for (int i = 0; i < config::KRS_SERVO_COUNT; ++i) {
        _modes[i] = Mode::Free;
        _positions[i] = 0.0f;
        _watched[i] = false;
        _lastUpdate[i] = 0;
        _stretchResults[i] = Result::NotTried;
        _commandResults[i] = Result::NotTried;
        _currents[i] = -1;
    }
}

ServoController::Result ServoController::toResult(int icsReturn)
{
    return icsReturn == IcsBaseClass::ICS_FALSE ? Result::Failed : Result::Ok;
}

void ServoController::begin()
{
    // 先にピンを指定して Serial1 を開く。krs.begin() の中でも
    // Serial1.begin(baud, SERIAL_8E1) が (ピン指定なしで) 呼ばれる。
    Serial1.begin(
        config::KRS_BAUDRATE,
        SERIAL_8E1,
        config::KRS_ICS_RX,
        config::KRS_ICS_TX
    );

    _krs.begin();
}

void ServoController::update(unsigned long now)
{
    for (int i = 0; i < config::KRS_SERVO_COUNT; ++i) {
        if (_watched[i] && now - _lastUpdate[i] >= config::KRS_WATCHDOG_MS) {
            setPosition(i, 0.0f);
        }
    }
}

int ServoController::applyStretch()
{
    int applied = 0;
    for (int i = 0; i < config::KRS_SERVO_COUNT; ++i) {
        bool stretchOk = false;
        for (int t = 0; t < config::KRS_STRETCH_TRIES && !stretchOk; ++t) {
            stretchOk = _krs.setStrc(i, config::KRS_STRETCH) != IcsBaseClass::ICS_FALSE;
        }
        // 返事の無いサーボに電流制限まで試すと、起動がそのぶん (TRIES x KRS_TIMEOUT_MS) 延びる
        bool currentOk = false;
        for (int t = 0; t < config::KRS_STRETCH_TRIES && stretchOk && !currentOk; ++t) {
            currentOk = _krs.setCur(i, config::KRS_CURRENT_LIMIT) != IcsBaseClass::ICS_FALSE;
        }
        const bool ok = stretchOk && currentOk;
        if (ok) {
            ++applied;
        }
        _stretchResults[i] = ok ? Result::Ok : Result::Failed;
        Serial.printf("KRS stretch %u / current limit %u -> servo %d: %s / %s\n",
                      config::KRS_STRETCH, config::KRS_CURRENT_LIMIT, i,
                      stretchOk ? "ok" : "failed", currentOk ? "ok" : "failed");
    }
    return applied;
}

int ServoController::readCurrents()
{
    int read = 0;
    for (int i = 0; i < config::KRS_SERVO_COUNT; ++i) {
        _currents[i] = -1;
        if (_commandResults[i] != Result::Ok) {
            continue;
        }
        const int value = _krs.getCur(i);
        if (value != IcsBaseClass::ICS_FALSE) {
            _currents[i] = value;
            ++read;
        }
    }
    return read;
}

bool ServoController::isValidId(int servoId)
{
    return servoId >= 0 && servoId < config::KRS_SERVO_COUNT;
}

bool ServoController::setPosition(int servoId, float deg)
{
    // degPos() は ±180 まで変換してしまうので、KRS の範囲に絞る
    if (!isValidId(servoId) || fabsf(deg) > config::KRS_MAX_DEG) {
        return false;
    }

    _watched[servoId] = false;
    _commandResults[servoId] = toResult(_krs.setPos(servoId, IcsBaseClass::degPos(deg)));
    // Serial.printf("[setPosition] id:%d, pos:%d", servoId, IcsBaseClass::degPos(deg));
    _modes[servoId] = Mode::Position;
    _positions[servoId] = deg;
    return true;
}

bool ServoController::setPositionWithWatchdog(int servoId, float deg, unsigned long now)
{
    if (!setPosition(servoId, deg)) {
        return false;
    }
    _watched[servoId] = deg != 0.0f;
    _lastUpdate[servoId] = now;
    return true;
}

bool ServoController::setFree(int servoId)
{
    if (!isValidId(servoId)) {
        return false;
    }

    _watched[servoId] = false;
    _commandResults[servoId] = toResult(_krs.setFree(servoId));
    _modes[servoId] = Mode::Free;
    return true;
}

void ServoController::setFreeAll()
{
    for (int i = 0; i < config::KRS_SERVO_COUNT; ++i) {
        setFree(i);
    }
}

int ServoController::setCurrentLimitAll(int limit)
{
    if (limit < 1 || limit > 63) {
        Serial.printf("KRS current limit %d is out of range (1..63)\n", limit);
        return -1;
    }
    int applied = 0;
    for (int i = 0; i < config::KRS_SERVO_COUNT; ++i) {
        const bool ok = _krs.setCur(i, limit) != IcsBaseClass::ICS_FALSE;
        if (ok) {
            ++applied;
        }
        Serial.printf("KRS current limit %d -> servo %d: %s\n", limit, i, ok ? "ok" : "failed");
    }
    return applied;
}

void ServoController::handleCommand(const protocol::Packet& packet)
{
    const String& cmd = packet.at(1);

    if (cmd == "setPos" && packet.count >= 4) {
        setPosition(packet.at(2).toInt(), packet.at(3).toFloat());
    }
    else if (cmd == "setPosWd" && packet.count >= 4) {
        setPositionWithWatchdog(packet.at(2).toInt(), packet.at(3).toFloat(), millis());
    }
    else if (cmd == "setFree" && packet.count >= 3) {
        setFree(packet.at(2).toInt());
    }
    else if (cmd == "setFreeAll") {
        setFreeAll();
    }
    else if (cmd == "setCurAll" && packet.count >= 3) {
        setCurrentLimitAll(packet.at(2).toInt());
    }
}

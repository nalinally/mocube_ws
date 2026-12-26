#include "Mpu6886Reader.h"

#include <driver/gpio.h>
#include <soc/gpio_struct.h>

#include "Config.h"

namespace {

constexpr gpio_num_t SDA_PIN = static_cast<gpio_num_t>(config::IMU_SDA_PIN);
constexpr gpio_num_t SCL_PIN = static_cast<gpio_num_t>(config::IMU_SCL_PIN);

constexpr uint8_t ADDRESS = 0x68;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_ACCEL = 0x3B;
constexpr uint8_t REG_GYRO = 0x43;
constexpr uint8_t REG_WHO_AM_I = 0x75;
constexpr uint8_t WHO_AM_I_MPU6886 = 0x19;

constexpr float ACCEL_G_PER_LSB = 2.0f / 32768.0f;      // ±2 g
constexpr float GYRO_DPS_PER_LSB = 500.0f / 32768.0f;   // ±500 deg/s

struct RegisterValue {
    uint8_t reg;
    uint8_t value;
};

constexpr RegisterValue SETTINGS[] = {
    {0x6B, 0x01},  // PWR_MGMT_1: スリープ解除
    {0x6C, 0x00},  // PWR_MGMT_2: 全軸オン
    {0x1A, 0x04},  // CONFIG: 角速度のローパス 20 Hz
    {0x1B, 0x08},  // GYRO_CONFIG: ±500 deg/s
    {0x1C, 0x00},  // ACCEL_CONFIG: ±2 g
    {0x1D, 0x04},  // ACCEL_CONFIG2: 加速度のローパス 21 Hz
};
constexpr int SETTING_COUNT = sizeof(SETTINGS) / sizeof(SETTINGS[0]);
// 0x1A..0x1D の設定値 (動作中の確認用)
constexpr uint8_t CONFIG_VALUES[4] = {0x04, 0x08, 0x00, 0x04};

constexpr unsigned long RETRY_MS = 1000;     // IMU が見つからないときにやり直す間隔
constexpr unsigned long STARTUP_MS = 100;    // 設定してから値が安定するまで
constexpr unsigned long CHECK_MS = 1000;     // 設定が残っているかを確かめる間隔
constexpr unsigned long STUCK_MS = 15;       // SDA がこれだけ LOW のままなら IMU が離していない (mark は最長 9 ms)
constexpr uint32_t MAX_TRANSFER_US = 400;    // これより長くかかった通信は捨てる (mark を見逃しうる)
constexpr uint32_t SCL_RISE_TIMEOUT_US = 20;

// delayMicroseconds() / micros() / gpio_set_level() は 1 回に 1 us 前後かかり、1 bit が 5 us を超えて
// MAX_TRANSFER_US に収まらない。レジスタと CPU のサイクル数を直接使い、1 bit を約 2.5 us (400 kHz) にする
static_assert(config::IMU_SDA_PIN >= 32 && config::IMU_SCL_PIN >= 32, "GPIO32 以上のレジスタを使う");
constexpr uint32_t SDA_BIT = 1UL << (config::IMU_SDA_PIN - 32);
constexpr uint32_t SCL_BIT = 1UL << (config::IMU_SCL_PIN - 32);
constexpr uint32_t CYCLES_PER_US = F_CPU / 1000000;

// LOW を 1.3 us 以上、HIGH を 0.6 us 以上にする (I2C の Fast mode)
void halfBit()
{
    const uint32_t start = ESP.getCycleCount();
    while (ESP.getCycleCount() - start < CYCLES_PER_US) {
    }
}

void quarterBit()
{
    const uint32_t start = ESP.getCycleCount();
    while (ESP.getCycleCount() - start < CYCLES_PER_US * 4 / 10) {
    }
}

// オープンドレインで動かすので、HIGH は「離す」だけ (赤外線受信器の出力とぶつからない)
void sda(bool high)
{
    if (high) {
        GPIO.out1_w1ts.val = SDA_BIT;
    } else {
        GPIO.out1_w1tc.val = SDA_BIT;
    }
}
bool readSda() { return (GPIO.in1.val & SDA_BIT) != 0; }
void sclLow() { GPIO.out1_w1tc.val = SCL_BIT; }

// SCL を離し、HIGH になるまで待つ。赤外線に引かれて上がらなければ false
bool sclHigh()
{
    GPIO.out1_w1ts.val = SCL_BIT;
    const uint32_t start = ESP.getCycleCount();
    while (!(GPIO.in1.val & SCL_BIT)) {
        if (ESP.getCycleCount() - start > SCL_RISE_TIMEOUT_US * CYCLES_PER_US) {
            return false;
        }
    }
    return true;
}

void openBus()
{
    gpio_set_level(SDA_PIN, 1);
    gpio_set_level(SCL_PIN, 1);
    gpio_set_direction(SDA_PIN, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction(SCL_PIN, GPIO_MODE_INPUT_OUTPUT_OD);
}

void closeBus()
{
    gpio_set_direction(SDA_PIN, GPIO_MODE_INPUT);
    gpio_set_direction(SCL_PIN, GPIO_MODE_INPUT);
}

bool start()
{
    sda(true);
    halfBit();
    if (!sclHigh()) {
        return false;
    }
    halfBit();
    if (!readSda()) {
        return false;  // 赤外線に引かれていて START にならない
    }
    sda(false);
    halfBit();
    sclLow();
    return true;
}

bool stop()
{
    sda(false);
    halfBit();
    const bool ok = sclHigh();
    halfBit();
    sda(true);
    halfBit();
    return ok;
}

bool transferBit(bool out, bool& in)
{
    sda(out);
    halfBit();
    if (!sclHigh()) {
        return false;
    }
    halfBit();
    in = readSda();
    sclLow();
    quarterBit();  // SCL が下がりきる前に SDA を変えると、START / STOP と取り違えられる
    return true;
}

// 1 バイト送り、ACK が返れば true
bool sendByte(uint8_t value)
{
    bool in;
    for (int bit = 7; bit >= 0; --bit) {
        const bool out = (value >> bit) & 1;
        if (!transferBit(out, in) || in != out) {
            return false;  // 赤外線に引かれて、送ったとおりの値が線に出ていない
        }
    }
    return transferBit(true, in) && !in;
}

bool receiveByte(uint8_t& value, bool last)
{
    bool in;
    value = 0;
    for (int bit = 0; bit < 8; ++bit) {
        if (!transferBit(true, in)) {
            return false;
        }
        value = (value << 1) | in;
    }
    // 最後のバイトは NACK (SDA を離す) を返す
    return transferBit(last, in) && in == last;
}

int16_t toInt16(const uint8_t* data)
{
    return static_cast<int16_t>((data[0] << 8) | data[1]);
}

}  // namespace

bool Mpu6886Reader::readRegisters(uint8_t reg, uint8_t* data, size_t length)
{
    if (!_neighbors.pauseSharedPins()) {
        ++_failures.busy;  // 赤外線を受けている途中
        return false;
    }
    const uint32_t startedAt = micros();
    openBus();
    bool ok = start() && sendByte(ADDRESS << 1) && sendByte(reg) &&
              start() && sendByte((ADDRESS << 1) | 1);
    _slaveSending = ok;
    for (size_t i = 0; ok && i < length; ++i) {
        ok = receiveByte(data[i], i + 1 == length);
    }
    const uint32_t elapsed = micros() - startedAt;
    _failures.lastUs = elapsed;
    if (!finish(ok)) {
        return false;
    }
    if (elapsed > MAX_TRANSFER_US) {
        ++_failures.slow;
        return false;
    }
    return true;
}

bool Mpu6886Reader::writeRegister(uint8_t reg, uint8_t value)
{
    if (!_neighbors.pauseSharedPins()) {
        ++_failures.busy;
        return false;
    }
    openBus();
    bool ok = start() && sendByte(ADDRESS << 1) && sendByte(reg) && sendByte(value);
    return finish(ok);
}

bool Mpu6886Reader::finish(bool ok)
{
    ok = stop() && ok;
    closeBus();
    const bool quiet = _neighbors.resumeSharedPins();
    if (!ok || !quiet) {
        ++(quiet ? _failures.noAck : _failures.interrupted);
        _needsRecovery = true;
        return false;
    }
    _slaveSending = false;
    return true;
}

// 通信を途中でやめたときや、赤外線の信号で IMU が通信の途中だと誤解したときに、IMU を通信の外に戻す。
// 2 本とも HIGH なら START と STOP を続けて送れば戻る。SDA が LOW のときは、IMU がデータを送っている途中なら
// クロックを送って離させる。IMU が受け取る側のときに SDA が赤外線で LOW のままクロックを送ると、0 の書き込みに
// なってしまうので、そのときは送らずに SDA が空くのを次の loop で待つ。
// SCL が HIGH のとき (ch2 に赤外線が来ていないとき) に呼ぶ。受信を止めるのは長くて約 0.03 ms
void Mpu6886Reader::recoverBus()
{
    _neighbors.pauseSharedPins(true);
    openBus();
    for (int i = 0; i <= 9 && sclHigh(); ++i) {
        halfBit();
        if (readSda()) {
            sda(false);  // START
            halfBit();
            sda(true);   // STOP
            halfBit();
            _needsRecovery = false;
            _slaveSending = false;
            break;
        }
        if (!_slaveSending) {
            break;
        }
        sclLow();
        halfBit();
    }
    closeBus();
    _neighbors.resumeSharedPins();
}

void Mpu6886Reader::initialize(unsigned long now)
{
    if (_step == 0) {
        uint8_t id = 0;
        if (!readRegisters(REG_WHO_AM_I, &id, 1)) {
            // 赤外線の合間を逃しただけのことが多いので、すぐやり直す。ずっと駄目なら 1 回だけ知らせる
            if (!_reportedMissing && now > 10000) {
                _reportedMissing = true;
                Serial.println("IMU: no response");
            }
            return;
        }
        _failures.whoAmI = id;
        if (id != WHO_AM_I_MPU6886) {
            Serial.printf("IMU: unexpected WHO_AM_I=0x%02X\n", id);
            _waitUntil = now + RETRY_MS;
            return;
        }
        _step = 1;
        return;
    }

    const RegisterValue& setting = SETTINGS[_step - 1];
    if (!writeRegister(setting.reg, setting.value)) {
        return;
    }
    if (++_step > SETTING_COUNT) {
        Serial.println("IMU: ready");
        _waitUntil = now + STARTUP_MS;
        _lastCheck = now;
        _haveAccel = false;
    }
}

void Mpu6886Reader::begin()
{
    // 線を HIGH に戻す力が要るので内蔵プルアップも使う
    // (受信モジュールの出力は LOW に引くだけなので、受信には影響しない)
    gpio_pullup_en(SDA_PIN);
    gpio_pullup_en(SCL_PIN);
}

String Mpu6886Reader::describeFailure() const
{
    const Failures& f = _failures;
    return String("step=") + _step + ",sdaLow=" + f.sdaLow + ",sclLow=" + f.sclLow +
           ",irBusy=" + f.busy + ",noAck=" + f.noAck + ",interrupted=" + f.interrupted +
           ",slow=" + f.slow + ",lastUs=" + f.lastUs + ",whoAmI=" + f.whoAmI;
}

bool Mpu6886Reader::update(unsigned long now, float* accel, float* gyro)
{
    if (gpio_get_level(SDA_PIN)) {
        _lastIdle = now;
    } else if (now - _lastIdle > STUCK_MS) {
        _needsRecovery = true;
        _slaveSending = true;
        _lastIdle = now;
    }
    if (_needsRecovery) {
        if (gpio_get_level(SCL_PIN)) {
            recoverBus();
            if (_needsRecovery) {
                ++_failures.sdaLow;
            }
        } else {
            ++_failures.sclLow;
        }
        return false;
    }

    if (static_cast<long>(now - _waitUntil) < 0) {
        return false;
    }
    if (_step <= SETTING_COUNT) {
        initialize(now);
        return false;
    }

    // 赤外線の信号がたまたま書き込みに見えて設定が変わったり、IMU の電源が落ちたりしたら設定しなおす
    if (now - _lastCheck >= CHECK_MS) {
        uint8_t values[4];
        if (!readRegisters(REG_CONFIG, values, sizeof(values))) {
            return false;
        }
        _lastCheck = now;
        if (memcmp(values, CONFIG_VALUES, sizeof(values)) != 0) {
            Serial.println("IMU: settings lost, configuring again");
            _step = 0;
        }
        return false;
    }

    if (now - _lastSample < config::IMU_REPORT_INTERVAL_MS) {
        return false;
    }

    // 1 回の通信を短くするため、加速度と角速度を別々に読む
    uint8_t data[6];
    if (!readRegisters(_haveAccel ? REG_GYRO : REG_ACCEL, data, sizeof(data))) {
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        const int16_t raw = toInt16(&data[2 * i]);
        if (_haveAccel) {
            gyro[i] = raw * GYRO_DPS_PER_LSB;
        } else {
            _accel[i] = raw * ACCEL_G_PER_LSB;
        }
    }
    _haveAccel = !_haveAccel;
    if (_haveAccel) {
        return false;
    }
    memcpy(accel, _accel, sizeof(_accel));
    _lastSample = now;
    _failures = Failures();
    return true;
}

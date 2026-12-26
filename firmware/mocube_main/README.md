# mocube_main

mocube の 1 モジュール (M5Stack AtomS3) で動くファームウェアです。
PC の device_manager と UDP でつながり、KRS サーボを動かし、赤外線で隣のモジュールを検出します。
ビルド・書き込みは [../README.md](../README.md)、通信プロトコルの一覧は [WS の README](../../README.md#通信プロトコル-udp-ポート-5000)。

## ファイル構成

```
mocube_main/
├── platformio.ini
├── include/
│   ├── WifiSecrets.example.h   # テンプレート
│   └── WifiSecrets.h           # SSID / パスワード (git 管理外, 自分で作る)
├── src/
│   ├── main.cpp                # 生成・初期化・loop の順番・コマンド登録だけ
│   ├── Config.h                # ピン、周期、ポートなどの定数 (全部ここ)
│   ├── Protocol.h/.cpp         # UDP パケットの分割・組み立て
│   ├── PcLink.h/.cpp           # Wi-Fi, UDP, ID 取得, heartbeat, コマンド振り分け
│   ├── ServoController.h/.cpp  # KRS サーボ (ICS)
│   ├── NeighborDetector.h/.cpp # 赤外線ビーコンによる隣接検出
│   ├── StatusDisplay.h/.cpp    # LCD 表示 (ID / WiFi / PC / IP / 赤外線 / IMU / サーボ)
│   ├── IdIndicator.h/.cpp      # インジケータ LED の点滅で ID を表示
│   ├── ImuSensor.h/.cpp        # 内蔵 IMU を読む (機種を見て BMI270 / MPU6886 を選ぶ)
│   ├── Mpu6886Reader.h/.cpp    # AtomS3 の IMU (MPU6886) を赤外線の合間に読む
│   ├── NecFormat.h             # NEC フレームの定数・エンコード・検証
│   ├── IrNecReceiver.h/.cpp    # 3ch 赤外線受信 (ISR + デコード)
│   └── IrNecTransmitter.h/.cpp # 赤外線送信 (RMT)
├── lib/IcsClass_V300/          # 近藤科学 ICS ライブラリ (KRS サーボ通信, 改変なし)
└── experiments/                # 単体の実験スケッチ (ビルド対象外, 過去の main のバックアップ含む)
```

## ハードウェア

| 用途 | ピン | 備考 |
|---|---|---|
| ICS TX / RX / EN | G5 / G6 / G7 | `Serial1`, 115200 bps, 8E1 (atoms3-ics-shield の配線) |
| IR 受信 ch0 / ch1 / ch2 | G8 / G38 / G39 | PC 側の面 `u` / `r` / `f` に対応 |
| IMU の I2C SDA / SCL | G45 / G0 (AtomS3R)、G38 / G39 (AtomS3) | マイコンの中の配線。AtomS3 では IR 受信 ch1 / ch2 と同じピン |
| IR 送信 | G1 | RMT channel 0, 38 kHz, duty 33% |
| インジケータ LED | G2 | HIGH で点灯。ID + 1 回点滅して ID を知らせる |

変更は `src/Config.h` だけで済むようになっています。

## クラスの関係

```
main.cpp
 ├─ PcLink pcLink              … UDP の受信と ID/ACK 処理。それ以外のコマンドは onCommand で登録されたハンドラへ
 ├─ ServoController servos     … "KRS,..." を処理
 ├─ NeighborDetector neighbors … "IR,..." を処理。pcLink を参照して NEIGHBOR を送る / 自分の ID を読む
 │    ├─ IrNecReceiver   (ISR でエッジ記録 → update() でデコード → コールバック)
 │    └─ IrNecTransmitter (RMT でフレーム送信, ノンブロッキング)
 ├─ StatusDisplay display      … pcLink と servos の状態を読んで描画するだけ
 └─ IdIndicator indicator      … pcLink.id() を受け取って LED を点滅させるだけ
```

## 起動シーケンス (`setup()`)

1. ICS の EN を Low にしてから `servos.begin()` — `Serial1` を RX=G6 / TX=G5 で開いてから ICS ライブラリを初期化
2. `M5.begin()`, `Serial.begin(115200)`, 500 ms 待ち
3. `indicator.begin()` (LED 消灯) → `display.begin()` (画面外バッファの確保) → `pcLink.startWiFi()` — **繋がるのを待たない** (Wi-Fi が無くてもセンサを確認できるように。切れたら自動で繋ぎなおす)
4. `display.update()` (状態画面。WiFi バッジは赤、ID は `--`)
5. サーボの起動を 1000 ms 待ってから `servos.applyStretch()` — 全サーボにストレッチ (`KRS_STRETCH`) と電流制限 (`KRS_CURRENT_LIMIT` = 6 ≒ 0.6 A) を書き込む
6. `neighbors.begin()` — IR 受信の割り込み登録、RMT 初期化
7. `KRS` / `IR` コマンドのハンドラ登録
8. `pcLink.begin(5000)` — ポートを覚えるだけ。UDP は Wi-Fi に繋がったときに開く

## メインループ (`loop()`)

```
M5.update()
neighbors.updateReceiver()        ← 毎回。ビーコンを受けたらここから NEIGHBOR を送る
servos.update(now)                ← setPosWd のウォッチドッグ
pcLink.update(now)                ← Wi-Fi に繋がった瞬間に UDP を開いて REGISTER。繋がっている間は
                                     UDP 1 パケット処理 / REGISTER / HEARTBEAT / ACK タイムアウト。
                                     切断中は PC 接続を false にするだけで、以下の処理は止めない
display.update(pcLink, servos, neighbors, imu, now) ← 表示内容が変わっていたら描き直す (最短 100 ms 間隔)
indicator.update(pcLink.id(), now) ← ID + 1 回点滅 → 消灯、を繰り返す
reportServoResults(now)           ← サーボの書き込み結果 SERVO を、変わったとき + 1 秒ごとに送る
reportServoCurrents(now)          ← 50 ms ごとに、最後の指令に返事があったサーボの電流を getCur で読んで CUR を送る
imu.update(now)                   ← 50 ms ごとに IMU を読んで IMU を送る
neighbors.updateBeacon(now)       ← 100 ms ごとに自分の ID を IR 送信
```

| 周期 | 値 (`Config.h`) | 内容 |
|---|---|---|
| REGISTER | 2000 ms | ID 未取得 (`id() < 0`) の間だけ |
| HEARTBEAT | 1000 ms | 常に |
| PC タイムアウト | 3000 ms | 最後の `ID` / `ACK` からの経過 |
| CUR | 50 ms | Wi-Fi に繋がっていて、読めたサーボがあるときだけ |
| SERVO | 1000 ms | 結果が変わったときはすぐ。起動時のストレッチは Wi-Fi より先に終わるので、送り続けて後から見えるようにする |
| IR ビーコン | 100 ms | address = 自分の ID (未取得なら 0xFF), command = 0x00 |
| ID 点滅 1 回 | 250 ms | 前半 125 ms ON / 後半 125 ms OFF。ID + 1 回 (ID 0 なら 1 回) |
| ID 点滅の区切り | 1000 ms | 点滅のあと消灯して待つ時間 |

## 各クラスの詳細

### PcLink

- `startWiFi()` は `WiFi.begin()` するだけで待たない。自動再接続を有効にしている
- Wi-Fi に初めて繋がったとき `WiFiUDP::begin(5000)` する。送信も同じソケットからなので送信元ポート = 5000、
  PC はそこへ返信してくる
- Wi-Fi が切れている間の `broadcast()` (NEIGHBOR など) は黙って捨てる
- ブロードキャスト先は `IP | ~netmask` (例: 192.168.97.255)
- `update()` は **1 ループで 1 パケットしか読まない**。受信が溜まると処理が遅れる
- 受信バッファは 255 byte。長いパケットは切り捨て
- `ID,<id>`: 無条件にその ID を採用 (既に ID があっても上書き)
- `ACK,<id>`: PC 接続中に更新。自分の ID と違えば (未取得でも) その ID に切り替える。
  PC の台帳が正で、台帳を消した / 別の台帳で起動したときの食い違いをここで直す
- それ以外のコマンドは `onCommand()` の登録順に文字列比較して最初に一致したハンドラへ (最大 8 個)。
  どれにも一致しなければ無視 (他モジュールのブロードキャストもここに来る)

### Protocol

- `parse()` はカンマで分割して `Packet::fields[0..7]` に入れる。9 個目以降は捨てる
- `Packet::at(i)` は範囲外なら空文字列。`String::toInt()` は空文字列や数字でない文字列を 0 にするので、
  引数の欠け・typo は「0 番を指定した」ように見える点に注意

### ServoController

- `IcsHardSerialClass` を `Serial1` / EN=G7 / 115200 / timeout 50 ms で持つ (サーボが返事をしないとき、指令 1 回ごとにこれだけ止まる)
- `setPos` / `setFree` / `setStrc` / `setCur` の戻り値が `ICS_FALSE` (返事なし) かどうかをサーボごとに覚える
  (`stretchResult()` はストレッチと電流制限の両方に返事があったか / `commandResult()`)。`main.cpp` の `reportServoResults()` がこれを `SERVO` で PC に送る。
  応答が無いとライブラリ内で timeout (50 ms) ブロックし、その間 IR デコードも UDP も止まる
- `setFreeAll` は ICS ID 0..`KRS_SERVO_COUNT`-1 (0..5) に順に `setFree` を送る。
  応答の無い ID があるとそれぞれ timeout まで待つので、最悪 300 ms 止まる
- `setPos` は角度 [deg] を受け、`IcsBaseClass::degPos()` で ICS のポジション (7500 + deg × 29.633) に変換する。
  `degPos()` は ±180 まで変換してしまうので、`Config.h` の `KRS_MAX_DEG` (±135 = 3500..11500) を超える指令は捨てる
- 回転モードのサーボ (EEPROM で設定) には同じ `setPos` で速さと向きを送る (0 で停止)。ファームはモードを区別しない
- 画面のサーボ欄 (角度 / `FREE`) は「最後に送った指令」。サーボから読み返した値ではない
- ICS ライブラリの `begin()` は内部で `Serial1.begin(baud, SERIAL_8E1)` をピン指定なしで呼ぶ。
  現在の arduino-esp32 では既に設定したピンが保持されるが、コアのバージョンを古くすると
  デフォルトピンに戻ってサーボが無反応になる可能性がある

### NeighborDetector

- ビーコン: `nec::encode(自分のID, 0x00)` を 100 ms ごとに送信
- 受信: どの ch でも command が 0x00 なら `NEIGHBOR,<MAC>,<ch>,<address>` をブロードキャスト。
  受信のたびに送るので、見えている相手 1 台・1 面あたり最大約 10 パケット/秒になる
- ビーコンを受けた ch ごとに、送信元の address と受信時刻 (`millis()`) を `channel(ch)` に残す (画面の赤外線欄用)。
  PC 側と同じく、古い値も消さない
- 受信したフレームはすべてシリアルに `IR RX<ch+1>: ADDR=.. CMD=.. DATA=..` と出る (ch は 1 始まり表示)
- `IR,send,<raw>` で任意の 32bit を送れる (`strtoul(..., 0)` なので `0x..` も 10 進も可)

### ImuSensor

- 起動時に機種を見て読み方を選ぶので、AtomS3R と AtomS3 に同じファームを書き込める
- **AtomS3R** の IMU は BMI270 で、内部 I2C (G45 / G0) のアドレス 0x68 にある。赤外線受信のピンとは別
- **AtomS3** (R の付かないほう。ID1) の IMU は MPU6886 で、I2C が赤外線受信 ch1 / ch2 (G38 / G39) と同じピン。
  `Mpu6886Reader` が、NEC の間隔から次の mark まで余裕があると分かる瞬間だけ ch1 / ch2 の受信を止め、自前の I2C (約 0.2 ms) で読む。
  範囲は ±2 g、±500 deg/s。以下は AtomS3R の話
- `M5.Imu` は使わない (入れている版は BMI270 を 0x69 で探すので見つからない)。M5Unified の `BMI270_Class` を 0x68 で直接使う
- 範囲は ±8 g、±2000 deg/s。初期化で BMI270 に設定ファイル (8 KB) を送るので、起動が 0.2 秒ほど延びる
- 5 秒以上読めていなければ、`IMUERR` で状態を PC に送る (device_manager が warning に出す)。`board` は 18 が AtomS3R、
  `chipId` は 0x24 が BMI270、`status` は下位 4 bit が 1 なら初期化成功。10 秒読めなければ初期化しなおす。
  AtomS3 (`board=11`) では読めない理由ごとの回数になる (`Mpu6886Reader::Failures`)。`sdaLow` / `sclLow` は線が LOW のまま、
  `irBusy` は赤外線の合間が無い、`noAck` は応答が無い、`whoAmI` は 25 が MPU6886
- `Config.h` の `IMU_REPORT_INTERVAL_MS` を 0 にすると IMU に一切触らない

### IdIndicator

- ID + 1 回 (1 回 250 ms, 前半 ON / 後半 OFF) 点滅したあと 1000 ms 消灯、を繰り返す。例: ID 2 なら 3 回点滅
- ID 未取得 (-1) の間は消灯のまま。ID が変わったら (ID 取得・ACK での付け替え) その時点から数え直す
- 時刻だけで ON/OFF を決めるので、loop が止まるとその間 LED も止まる。
  サーボの応答待ち (最大 1 秒、`setFreeAll` は最悪 6 秒) の間は点滅が乱れる
- Wi-Fi 切断中は loop が 1 秒 delay して点滅が数えられなくなるので消灯する

### IrNecReceiver (受信)

- 3 本のピンそれぞれに CHANGE 割り込み。ISR は「前のエッジからの時間」と「エッジ後のレベル」を
  ch ごとのリングバッファ (256 エントリ, 実質 255 = 約 3.7 フレーム) に積むだけ
- `update()` でバッファを取り出してステートマシンでデコード:

  | 状態 | 待っているもの | 許容範囲 |
  |---|---|---|
  | Idle | LOW になるエッジ (mark 開始) | |
  | LeaderMark | HIGH になるエッジ = 9 ms mark の終わり | 6.7 〜 11.2 ms |
  | LeaderSpace | LOW になるエッジ = 4.5 ms space の終わり | 3.4 〜 5.6 ms |
  | BitMark | HIGH になるエッジ = 562 us mark の終わり | 0 〜 1.12 ms |
  | BitSpace | LOW になるエッジ = space の終わり | 0 〜 1.12 ms → `0`, 1.12 〜 2.25 ms → `1` |

  範囲外ならその場で Idle に戻る。15 ms 以上エッジ間隔が空いたらリセット。
  32 bit 揃ったら address/command の反転チェック (`nec::isValid`) をして、NG なら
  `IR RX<n>: INVALID DATA=...` をシリアルに出して捨てる
- 1 フレーム = 68 エッジ。バッファは 3 フレーム分以上あるので、`update()` が約 200 ms 止まっても
  取りこぼさない。それ以上 loop を止める処理 (サーボの応答待ち、全画面描画の多発、`delay`) を足すと
  溢れたエッジが捨てられ、そのフレームはデコード失敗になる
- ISR から呼ぶために static なインスタンスポインタを使っているので、`IrNecReceiver` は 1 個しか作れない

### IrNecTransmitter (送信)

- ESP32 の RMT (channel 0, 1 tick = 1 us) で搬送波 38 kHz をハードウェア生成
- `send()` は `rmt_write_items(..., wait_tx_done=false)` で即座に戻る。ただし前のフレームの送信中に呼ぶと
  その完了を待つ
- ビット順は一般的な NEC と同じ **LSB first** (`NecFormat.h` のコメント参照)。受信側も LSB first で詰める。
  旧ファーム (MSB first) とは通信できないので、全モジュールを書き換えること

### NecFormat

32bit フレーム = `[~command][command][~address][address]` (上位から)。bit0 から順に送るので、
空中では address → ~address → command → ~command の順になる (一般的な NEC と同じ)。
`encode()` / `isValid()` / `addressOf()` / `commandOf()` を送受信で共有しています。

### StatusDisplay (画面)

```
┌────────────────────────┐
│            [  WiFi  ]  │  ID: 7 セグ風の大きな数字 (未取得なら --)
│ 03                     │  WiFi / PC: 緑 = OK / 赤 = NG のバッジ
│            [   PC   ]  │
│     192.168.97.12      │  IP (小さめ。Wi-Fi 切断中は赤で "No WiFi")
│ [u:05] [r:--] [f:??]   │  赤外線受信 ch0..2 (面 u/r/f) で最後に受けたビーコンの送信元 ID
│────────────────────────│
│a  +0.01  -0.02  +1.00  │  IMU の加速度 x y z [g] (IMU の軸のまま。1 秒以上読めていなければ赤い --)
│g     +0     -1     +0  │  角速度 x y z [deg/s]
│0 FREE  1  +45  2 FREE  │  サーボ 0..5 に最後に送った指令 (小さい字)。FREE = 脱力 / 数字 = 角度 [deg]
│3 -135  4 FREE  5    0  │  (整数に丸める)。回転モードのサーボでは速さと向き (0 = 停止)
└────────────────────────┘
```

- 赤外線欄の見方
  | 表示 | 意味 |
  |---|---|
  | 緑地 `u:05` | `IR_NEIGHBOR_FRESH_MS` (500 ms) 以内にビーコンを受けている = 今その面の隣に ID 5 がいる |
  | 灰地 `u:05` | 以前は受けていたが途切れた (最後に受けた ID を残す) |
  | 枠だけ `u:--` | 起動してから一度も受けていない |
  | `??` | 送信元がまだ ID を取得していない (address 255) |

  値は `NeighborDetector::channel(ch)` (ビーコンを受けるたびに address と受信時刻を記録) から読む。
  PC の `/modules` の `receivers` と同じ情報を、モジュール単体で確認できる
- `update()` を毎ループ呼び、表示に使う値 (`Snapshot`: ID, Wi-Fi, PC, IP, 赤外線, 各サーボの状態) が前回と違うときだけ
  描き直す。サーボ指令を受けると次のループで (最短 100 ms 間隔で) 反映される。赤外線が途切れて緑から灰に変わるのも同じ。
  IMU の値だけが変わったときは 300 ms 間隔にして、描画で loop を止める時間を減らす
- 128x128 の画面外バッファ (`M5Canvas`, 内部 RAM 32 KB) に描いてから一度に転送するのでちらつかない。
  1 回の描画は数 ms。確保に失敗したら LCD に直接描く (シリアルに `createSprite failed`)
- `PcLink::update()` は表示のことを知らない (以前は「表示が変わったか」を返していた)

## デバッグ

シリアルモニタ (`pio device monitor`, 115200 bps) に出るもの:

| 出力 | 意味 |
|---|---|
| `.....` → `WiFi connected!` `IP:` `MAC:` | Wi-Fi 接続 |
| `IR TX ready: GPIO=1, carrier=38000 Hz` | RMT 初期化成功。`rmt_config failed` / `rmt_driver_install failed` ならビーコンは出ていない |
| `IR receiver/transmitter ready` | IR 初期化完了 |
| `Assigned ID: N` | PC から ID を受け取った |
| `PC heartbeat OK` | ACK 受信 (約 1 秒ごと) |
| `ID changed by ACK: A -> B` | PC の台帳上の ID が違ったので B に切り替えた |
| `PC connection lost` | 3 秒 ACK が来ない |
| `IR RXn: ADDR=0x.. CMD=0x.. DATA=0x........` | 受信器 n (1 始まり) でフレームを受信 |
| `IR RXn: INVALID DATA=0x........` | 32bit 読めたが反転チェック NG (ノイズ、別の送信機、ビット化け) |
| `IR TX: 0x........` / `IR TX: failed` | `IR,send` コマンドの結果 |
| `IMU: ready` | IMU の設定が終わった |
| `IMU: no response` / `IMU: unexpected WHO_AM_I=..` | AtomS3 の IMU が応答しない / 別の部品 |
| `IMU: settings lost, configuring again` | AtomS3 の IMU の設定が消えていたので、設定しなおす |
| `IMU: ready=0,board=..,chipId=..,status=..` | IMU を初期化できなかった (見方は ImuSensor の節) |
| `PcLink: too many handlers` | `onCommand` の登録数オーバー (`PcLink::MAX_HANDLERS`) |

切り分けのヒント:

- **ID が取れない**: シリアルに `Assigned ID` が出ないなら PC から `ID` が届いていない。PC 側で
  `sudo tcpdump -i any -n udp port 5000` を見て REGISTER が届いているか確認
- **IR が全く受からない**: `IR RX` も `INVALID` も出ないならエッジ自体が来ていない (配線・受信器の電源・向き)。
  `INVALID` ばかりならタイミングずれ (loop が止まっている、別機器のノイズ)
- **IR を受けても PC に NEIGHBOR が出ない**: command が 0x00 以外 (ビーコン以外) か、Wi-Fi 切断中
- **ループが遅くなった気がする**: 何かがブロックしている。サーボの無応答 (最大 1 秒)、Wi-Fi 切断中の `delay(1000)`、
  `rmt_write_items` の送信完了待ち (送信周期を 100 ms より短くした場合)

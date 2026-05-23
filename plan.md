# RobStride EduLite 05 ESP32 試運転 — 実装計画

## 1. 確定事項

| 項目 | 値 |
|---|---|
| MCU | ESP32-DevKitC (PlatformIO board: `esp32dev`) |
| フレームワーク | Arduino |
| CAN ドライバ | ESP-IDF 内蔵 `driver/twai.h` を直接使用 (外部ライブラリ依存なし) |
| TWAI ピン | TX = GPIO16, RX = GPIO4 |
| CAN ボーレート | 1 Mbps |
| 電源 | 24V DC |
| 最終ゴール | Position モード (run_mode=1) での位置制御 |
| micro-ROS | 使わない |

## 2. ゴール条件

- ESP32 から CAN 経由で EL05 に Position モードを設定し、
- 目標位置を変えるとモーターが指定角度に滑らかに移動して停止する
- フィードバックで実位置・速度・温度がシリアル出力される
- 異常時にトリガを引いて Disable できる

## 3. EL05 物理仕様 (調査確定値)

| 項目 | 値 |
|---|---|
| 通信 | CAN 2.0B 拡張ID (29bit), 1 Mbps, 8 byte 固定 |
| デフォルト Motor CAN ID | 0x7F (127) |
| 推奨 Host CAN ID | 0xFD (253) |
| 電源電圧 | 15〜60 V (定格 48V、24V 動作可) |
| ピークトルク | ±6 N·m |
| 速度範囲 (MIT) | ±50 rad/s 固定マッピング |
| 位置範囲 | ±4π ≈ ±12.566 rad |
| 減速比 | 9:1 (遊星) |
| エンコーダ | デュアル磁気エンコーダ + ホール |

## 4. 配線図

```
[ESP32-DevKitC]              [SN65HVD230]                [EL05]
 GPIO16 (TX)   ─────────→    TXD
 GPIO4  (RX)   ←─────────    RXD
 3V3           ─────────→    VCC
 GND           ───────────   GND
                             RS ── GND (高速モード)
                             CANH  ────────────────→    CAN_H
                             CANL  ────────────────→    CAN_L
                             [120Ω 終端ジャンパ ON]

[DC 24V 電源] ─ V+ ──────────────────────────────────→  V+
              ─ V- ──────────────────────────────────→  V-
```

GND 接続方針:
- CAN トランシーバの GND は ESP32 の GND と接続 (信号基準合わせ)
- モーター電源の V- は基本独立、CAN 線のシールド片側接地のみ (ループ防止)

## 5. CAN プロトコル要点

### 5.1 CAN ID 構造 (29-bit 拡張ID)

```
 Bit:  28          24 23                      8 7              0
      ┌──────────────┬──────────────────────────┬────────────────┐
      │ comm_type    │     data_area_2          │   target_id    │
      │  5 bits      │       16 bits            │     8 bits     │
      └──────────────┴──────────────────────────┴────────────────┘
```

- 送信時 `target_id` = Motor CAN ID
- 通常コマンドの `data_area_2` 下位8bit = Host CAN ID
- Type 1 (MotionControl) のみ `data_area_2` = τ_ff の uint16 raw

### 5.2 主要 comm_type

| comm_type | 名称 | 方向 | 用途 |
|---|---|---|---|
| 1 | MotionControl | Host→Motor | MIT モード: pos/vel/Kp/Kd/τ_ff 同時送信 |
| 2 | Feedback | Motor→Host | 位置/速度/トルク/温度/モード/エラー |
| 3 | Enable | Host→Motor | モーター有効化 |
| 4 | Disable | Host→Motor | 停止 (Byte0=1 で fault clear) |
| 6 | SetZero | Host→Motor | 現在位置を機械零位に設定 (Byte0=1) |
| 7 | SetID | Host→Motor | モーター CAN ID 変更 |
| 17 | ReadParam | Host→Motor | 単一パラメータ読み出し |
| 18 | WriteParam | Host→Motor | 単一パラメータ書き込み (揮発) |

### 5.3 主要パラメータレジスタ

| アドレス | 名称 | 型 | 説明 |
|---|---|---|---|
| 0x7005 | run_mode | uint8 | 0=MIT, 1=Position, 2=Velocity, 3=Current |
| 0x7016 | loc_ref | float | Position モード目標位置 (rad) |
| 0x7017 | limit_spd | float | Position モード速度上限 (rad/s) |
| 0x7018 | limit_cur | float | 電流リミット (A) |
| 0x7019 | mechpos | float | 機械位置 読み出し (rad) |
| 0x701B | mechvel | float | 機械速度 読み出し (rad/s) |
| 0x701C | vbus | float | バス電圧 読み出し (V) |
| 0x701E | loc_kp | float | 位置ループ Kp |
| 0x701F | spd_kp | float | 速度ループ Kp |
| 0x7020 | spd_ki | float | 速度ループ Ki |

### 5.4 EL05 範囲定数 (MIT エンコード用)

| パラメータ | MIN | MAX |
|---|---|---|
| P_MIN / P_MAX | -12.57 rad | +12.57 rad |
| V_MIN / V_MAX | -50.0 rad/s | +50.0 rad/s |
| T_MIN / T_MAX | -6.0 N·m | +6.0 N·m |
| Kp_MIN / Kp_MAX | 0.0 | 500.0 |
| Kd_MIN / Kd_MAX | 0.0 | 5.0 |

### 5.5 エンコード方向

- Type 1 (MotionControl) ペイロード = ビッグエンディアン (MSB first)
- Type 17/18 (Read/WriteParam) パラメータID / float 値 = リトルエンディアン

### 5.6 Type 2 フィードバック デコード

- CAN ID から `motor_id`, `mode_state`, `fault_bits` を抽出
- 8 バイトペイロード (ビッグエンディアン):
  - Byte 0-1: 位置 uint16 → ±4π
  - Byte 2-3: 速度 uint16 → ±50 rad/s
  - Byte 4-5: トルク uint16 → ±6 N·m (EL05)
  - Byte 6-7: 温度 raw / 10.0 [°C]

故障ビット: 1=低電圧 / 2=過電流 / 4=過熱 / 8=磁気エンコーダ異常 / 16=ホール異常 / 32=未キャリブレーション

## 6. プロジェクトファイル構成

```
/home/taiga/DRC/el05-test/
├── platformio.ini
├── .gitignore
├── README.md
├── plan.md                      ← 本ファイル
└── src/
    ├── main.cpp                 ← 試運転ロジック (フェーズ毎に進化)
    └── robstride/
        ├── el05_protocol.hpp    ← comm_type, パラメータID, EL05 範囲定数
        ├── el05_driver.hpp      ← Driver クラス宣言
        └── el05_driver.cpp      ← Driver 実装 (TWAI 送受信)
```

## 7. 実装ステップ (PDCA)

### Phase 0 — プロジェクト雛形作成 (5分)

- Do:
  - `platformio.ini` (esp32dev / arduino / monitor_speed=115200)
  - `src/main.cpp` (空のスケルトン)
  - `.gitignore`
- Check: `pio run` がエラーなく通る
- Act: 配線完了の宣言を受けてから Phase 1 へ

### Phase 1 — シリアル疎通 (5分)

- Do: 起動時に "EL05 test boot" 出力 + 1Hz でハートビート
- Check: シリアルモニタで確認

### Phase 2 — TWAI 初期化と状態モニタリング (15分)

- Do:
  - `driver/twai.h` を直接 include
  - TWAI を 1Mbps + 拡張ID 受信許可で起動 (TX=GPIO16, RX=GPIO4)
  - 2 秒ごとに `twai_get_status_info()` の state / TEC / REC を出力
- Check: `state == TWAI_STATE_RUNNING` で安定、TEC/REC が増えない

### Phase 3 — プロトコル基盤の実装 (60分)

`src/robstride/el05_protocol.hpp`:
- comm_type 定数 (1, 2, 3, 4, 6, 17, 18)
- パラメータID定数
- RunMode 定数 (MIT=0, POSITION=1, VELOCITY=2, CURRENT=3)
- EL05 範囲定数
- Feedback 構造体 (pos, vel, torque, temp, mode_state, fault_bits)

`src/robstride/el05_driver.hpp` / `.cpp`:

```cpp
class El05Driver {
  bool begin(gpio_num_t tx, gpio_num_t rx);
  bool disable(uint8_t motor_id, bool clear_fault = true);
  bool enable(uint8_t motor_id);
  bool setZero(uint8_t motor_id);
  bool setRunMode(uint8_t motor_id, uint8_t mode);
  bool writeParamFloat(uint8_t motor_id, uint16_t param, float value);
  bool writeParamU8(uint8_t motor_id, uint16_t param, uint8_t value);
  bool sendMotionControl(uint8_t motor_id, float pos, float vel,
                         float kp, float kd, float tau_ff);
  bool readFeedback(Feedback& out, uint32_t timeout_ms = 10);
  void setHostId(uint8_t id) { host_id_ = id; }   // 既定 0xFD
private:
  uint8_t host_id_ = 0xFD;
};
```

- Check: 単体で `enable()` を呼んでフレームを生成し、16進ダンプで仕様通り確認 (実バスへは送らず)

### Phase 4 — モーターの存在確認 (受信のみ) (20分)

- Do:
  - 送信せず、TWAI 受信のみ実行
  - EL05 電源 ON 直後にフィードバックフレームが流れることを期待
  - 受信したら CAN ID と 8 バイトを 16 進ダンプ + パース結果を表示
- Check:
  - Motor CAN ID (出荷時 0x7F) を確認
  - 温度が室温 (20〜30℃) 前後
  - fault_bits = 0
- 重要: ここで配線・終端抵抗・ボーレート・電源すべての健全性が判明
- トラブルシュート:
  - 受信ゼロ → CANH/CANL 入れ替え疑い・終端抵抗・電源・ボーレート確認
  - パースおかしい → bit 配置 (bit22 vs bit22-21) を実値で確定

### Phase 5 — 安全なロック確認 (MIT モード経由) (20分)

> Position モード直行ではなく、まず MIT モードで Kp=0, Kd=低 の「軽くロック」状態で電気的有効化を確認する。これが最も安全。

- Do:
  1. `disable(0x7F, clear_fault=true)`
  2. `setRunMode(0x7F, MIT=0)`
  3. `enable(0x7F)`
  4. 100Hz で `sendMotionControl(0x7F, pos=現在位置, vel=0, kp=0, kd=0.5, tau_ff=0)`
     → Kp=0 で位置追従なし、Kd だけで軽い粘性ロック
  5. 5 秒後 `disable()`
- Check:
  - 有効化中はシャフトを手で回すと軽い抵抗
  - 振動・発振なし
  - 過熱なし (60℃ 超で自動 Disable する保護を入れる)
- 安全策: シャフトに何も取り付けない / 緊急電源遮断スイッチに手を掛ける

### Phase 6 — Position モードで動かす (本命) (30分)

- Do (推奨初期化シーケンス):
  1. `disable(0x7F, clear_fault=true)`
  2. `setRunMode(0x7F, POSITION=1)`
  3. `writeParamFloat(0x7F, 0x7017, 2.0)`  // limit_spd = 2 rad/s (≈19rpm)
  4. `writeParamFloat(0x7F, 0x7018, 5.0)`  // limit_cur = 5A
  5. `writeParamFloat(0x7F, 0x701E, 30.0)` // loc_kp = 30 (控えめ)
  6. `setZero(0x7F)`                       // 現在位置を 0 rad に
  7. `enable(0x7F)`
  8. 制御ループ (20Hz):
     - `writeParamFloat(0x7F, 0x7016, 目標値)` で目標位置を更新
     - `readFeedback()` で現在位置・速度・温度を取得しシリアル出力
  9. 終了時 `disable()`

- 動作シナリオ:
  - 5 秒後 → +1.0 rad (約 57°) へ移動
  - 10 秒後 → -1.0 rad へ移動
  - 15 秒後 → 0 rad へ復帰
  - 20 秒後 → disable

- Check:
  - 目標位置に滑らかに到達して停止 (誤差 0.05 rad 以内)
  - オーバーシュート・振動が許容範囲

- チューニング指針:
  - 振動する → loc_kp を下げる
  - 追従が遅い → loc_kp を上げる / limit_spd を上げる
  - 両立しない → MIT モードでの Kd 併用に切り替え検討

## 8. 安全に関する明示的な合意事項

1. 最初の通電前にユーザー確認: 「配線完了したので進めて」の宣言を求める
2. Phase 5, 6 はそれぞれ承認制: 各 Phase 完走後に「次へ進めて良いか」確認
3. 緊急停止手段: 物理電源スイッチに手が届く状態を維持
4. シャフトに何も付けない状態で全 Phase 通過: 負荷物の追加はユーザー判断
5. 過熱保護: フィードバック温度 60℃ 超で自動 Disable

## 9. リスクと対策

| リスク | 対策 |
|---|---|
| Type 2 フィードバック bit 配置の仕様不一致 (bit22 vs bit22-21) | Phase 4 で実応答により確定 |
| モーター ID が 0x7F でない | Phase 4 を全 ID broadcast 受信モードで実施 |
| Position モード内部 PID で発振 | Phase 6 開始時の loc_kp=30 は控えめ値。様子を見て段階的に上げる |
| 24V で起動電流不足 | フィードバックの vbus (0x701C) を Phase 2 で監視 |
| GPIO4 のブート時状態 | TWAI 初期化までフロート扱い、配線上問題なし |

## 10. 進行スタイル

各 Phase 完走後に動作確認 → 承認 → 次 Phase へ の段階承認制。  
Phase 0〜3 (実機なしで完結) まで一気に着手し、Phase 4 以降は配線完了の宣言を受けてから進める。

## 11. 参考リソース

- [RobStride/Product_Information](https://github.com/RobStride/Product_Information) — EL05 公式マニュアル PDF
- [RobStride/EDULITE_A3](https://github.com/RobStride/EDULITE_A3) — EL05 使用の公式 6-DOF アーム C++/Python 実装
- [sirwart/robstride](https://github.com/sirwart/robstride) — Python SDK (パラメータレジスタ全定義)
- [ESP-IDF TWAI 公式ドキュメント](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html)

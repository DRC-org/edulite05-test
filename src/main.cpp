#include <Arduino.h>
#include "driver/twai.h"
#include "robstride/el05_protocol.hpp"
#include "robstride/el05_driver.hpp"

// Phase 3 自己診断は Phase 4 以降の実機検証時に 0 へ落とせるよう切替フラグ化
#define EL05_SELF_DIAG 0

namespace {
constexpr gpio_num_t TWAI_TX_PIN = GPIO_NUM_16;
constexpr gpio_num_t TWAI_RX_PIN = GPIO_NUM_4;
constexpr uint8_t MOTOR_ID = 0x7F;

// Phase 5 MIT 軽ロック: Kp=0 で位置追従させず Kd だけで粘性ダンピング
constexpr float PHASE5_KP = 0.0f;
constexpr float PHASE5_KD = 0.5f;

// Phase 6 Position モード: 控えめパラメータで発振回避
constexpr float PHASE6_LIMIT_SPD = 2.0f;
constexpr float PHASE6_LIMIT_CUR = 5.0f;
constexpr float PHASE6_LOC_KP    = 30.0f;

// 過熱保護しきい値: モータ仕様の安全マージン (公式 80℃ 制限に対する 20℃ マージン)
constexpr float OVERTEMP_THRESHOLD_C = 60.0f;

// 100Hz / 20Hz 制御周期 (millis ベース)
constexpr uint32_t PHASE5_TX_INTERVAL_MS = 10;
constexpr uint32_t PHASE6_TX_INTERVAL_MS = 50;

// フィードバック表示間引き: シリアル 115200bps では 1 行 ~70 byte → ~6ms/line。
// Phase 5 100Hz 送信中は ~10Hz (100ms) で出さないとバッファが詰まる。
// Phase 6 20Hz 送信中は ~5Hz (200ms) でログ視認性を優先。
constexpr uint32_t PHASE5_PRINT_INTERVAL_MS = 100;
constexpr uint32_t PHASE6_PRINT_INTERVAL_MS = 200;

enum class Phase : uint8_t {
  INIT,
  P5_DISABLE,
  P5_READ_POS,
  P5_SET_MODE,
  P5_ENABLE,
  P5_RUN,
  P5_DISABLE_END,
  P6_DISABLE,
  P6_SET_MODE,
  P6_LIMIT_SPD,
  P6_LIMIT_CUR,
  P6_LOC_KP,
  P6_SET_ZERO,
  P6_ENABLE,
  P6_RUN,
  P6_DISABLE_END,
  IDLE,
  EMERGENCY,
};

const char* phaseName(Phase p) {
  switch (p) {
    case Phase::INIT:           return "INIT";
    case Phase::P5_DISABLE:     return "P5_DISABLE";
    case Phase::P5_READ_POS:    return "P5_READ_POS";
    case Phase::P5_SET_MODE:    return "P5_SET_MODE";
    case Phase::P5_ENABLE:      return "P5_ENABLE";
    case Phase::P5_RUN:         return "P5_RUN";
    case Phase::P5_DISABLE_END: return "P5_DISABLE_END";
    case Phase::P6_DISABLE:     return "P6_DISABLE";
    case Phase::P6_SET_MODE:    return "P6_SET_MODE";
    case Phase::P6_LIMIT_SPD:   return "P6_LIMIT_SPD";
    case Phase::P6_LIMIT_CUR:   return "P6_LIMIT_CUR";
    case Phase::P6_LOC_KP:      return "P6_LOC_KP";
    case Phase::P6_SET_ZERO:    return "P6_SET_ZERO";
    case Phase::P6_ENABLE:      return "P6_ENABLE";
    case Phase::P6_RUN:         return "P6_RUN";
    case Phase::P6_DISABLE_END: return "P6_DISABLE_END";
    case Phase::IDLE:           return "IDLE";
    case Phase::EMERGENCY:      return "EMERGENCY";
  }
  return "?";
}

robstride::El05Driver g_motor;

bool g_twai_ready = false;
uint32_t g_last_init_retry_ms = 0;
uint32_t g_last_status_ms = 0;

Phase g_phase = Phase::INIT;
uint32_t g_state_start_ms = 0;
uint32_t g_last_tx_ms = 0;
uint32_t g_last_print_ms = 0;

// Phase 5 でロックする位置 (フィードバックで取得)
float g_lock_pos = 0.0f;
bool  g_lock_pos_valid = false;

// 最新フィードバック (過熱保護判定に使用)
bool  g_have_feedback = false;
robstride::Feedback g_last_feedback{};

const char* twaiStateName(twai_state_t s) {
  switch (s) {
    case TWAI_STATE_STOPPED:    return "STOPPED";
    case TWAI_STATE_RUNNING:    return "RUNNING";
    case TWAI_STATE_BUS_OFF:    return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default:                    return "UNKNOWN";
  }
}

void printStatus() {
  twai_status_info_t info;
  esp_err_t err = twai_get_status_info(&info);
  if (err != ESP_OK) {
    Serial.printf("[TWAI] get_status_info failed: %d\n", static_cast<int>(err));
    return;
  }
  Serial.printf("[TWAI] state=%s TEC=%u REC=%u tx_q=%u rx_q=%u\n",
                twaiStateName(info.state),
                static_cast<unsigned>(info.tx_error_counter),
                static_cast<unsigned>(info.rx_error_counter),
                static_cast<unsigned>(info.msgs_to_tx),
                static_cast<unsigned>(info.msgs_to_rx));
}

void transitionTo(Phase next) {
  g_phase = next;
  g_state_start_ms = millis();
  g_last_tx_ms = 0;
  g_last_print_ms = 0;
  Serial.printf("[PHASE] -> %s\n", phaseName(next));
}

// P5_RUN 以降で有効化される非常停止経路。
// 起動直後の Phase 5 セットアップ中は fault_bits の transient が出る可能性があるため、
// 実トルク発生フェーズ (RUN 状態) 以降に限定。
bool isProtectedPhase(Phase p) {
  switch (p) {
    case Phase::P5_RUN:
    case Phase::P5_DISABLE_END:
    case Phase::P6_DISABLE:
    case Phase::P6_SET_MODE:
    case Phase::P6_LIMIT_SPD:
    case Phase::P6_LIMIT_CUR:
    case Phase::P6_LOC_KP:
    case Phase::P6_SET_ZERO:
    case Phase::P6_ENABLE:
    case Phase::P6_RUN:
    case Phase::P6_DISABLE_END:
      return true;
    default:
      return false;
  }
}

void enterEmergency(const char* reason, float temp_c, uint8_t fault_bits) {
  Serial.printf("[FATAL] %s T=%.1fC flt=0x%02X -> emergency disable\n",
                reason, temp_c, fault_bits);
  // 3 回連投: ドライバ TX キュー / バス衝突で取りこぼしても確実に届かせる
  for (int i = 0; i < 3; ++i) {
    g_motor.disable(MOTOR_ID, false);
  }
  transitionTo(Phase::EMERGENCY);
}

void pumpFeedback(uint32_t now, uint32_t print_interval_ms) {
  robstride::Feedback fb;
  while (g_motor.readFeedback(fb, 0)) {
    g_have_feedback = true;
    g_last_feedback = fb;

    if (isProtectedPhase(g_phase)) {
      if (fb.temperature > OVERTEMP_THRESHOLD_C) {
        enterEmergency("OVERTEMP", fb.temperature, fb.fault_bits);
        return;
      }
      if (fb.fault_bits != 0) {
        enterEmergency("FAULT", fb.temperature, fb.fault_bits);
        return;
      }
    }

    if (print_interval_ms == 0 || now - g_last_print_ms >= print_interval_ms) {
      g_last_print_ms = now;
      Serial.printf("[FB] id=0x%02X mode=%u flt=0x%02X pos=%.3f vel=%.3f tau=%.3f T=%.1fC\n",
                    fb.motor_id, fb.mode_state, fb.fault_bits,
                    fb.position, fb.velocity, fb.torque, fb.temperature);
    }
  }
}

float phase6Target(uint32_t elapsed_ms) {
  if (elapsed_ms < 5000)  return 0.0f;
  if (elapsed_ms < 10000) return 1.0f;
  if (elapsed_ms < 15000) return -1.0f;
  return 0.0f;
}

#if EL05_SELF_DIAG
void dumpFrame(const char* label, uint32_t id, const uint8_t* d) {
  Serial.printf("[DIAG] %-22s ID=0x%08X DATA=%02X %02X %02X %02X %02X %02X %02X %02X\n",
                label, static_cast<unsigned>(id),
                d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
}

void runSelfDiag() {
  using namespace robstride;
  const uint8_t host = g_motor.hostId();

  Serial.println("[DIAG] === EL05 frame self-diagnostic (no bus TX) ===");

  {
    uint32_t id = buildCanId(comm_type::ENABLE, host, MOTOR_ID);
    uint8_t d[8] = {0};
    dumpFrame("enable(0x7F)", id, d);
  }
  {
    uint32_t id = buildCanId(comm_type::DISABLE, host, MOTOR_ID);
    uint8_t d[8] = {0};
    d[0] = 1;
    dumpFrame("disable(0x7F,clrflt)", id, d);
  }
  {
    uint32_t id = buildCanId(comm_type::SET_ZERO, host, MOTOR_ID);
    uint8_t d[8] = {0};
    d[0] = 1;
    dumpFrame("setZero(0x7F)", id, d);
  }
  {
    uint32_t id = buildCanId(comm_type::WRITE_PARAM, host, MOTOR_ID);
    uint8_t d[8] = {0};
    d[0] = param_id::RUN_MODE & 0xFF;
    d[1] = (param_id::RUN_MODE >> 8) & 0xFF;
    d[4] = RunMode::POSITION;
    dumpFrame("setRunMode(POSITION)", id, d);
  }
  {
    uint32_t id = buildCanId(comm_type::WRITE_PARAM, host, MOTOR_ID);
    uint8_t d[8] = {0};
    d[0] = param_id::LOC_REF & 0xFF;
    d[1] = (param_id::LOC_REF >> 8) & 0xFF;
    float v = 1.0f;
    memcpy(&d[4], &v, 4);
    dumpFrame("writeParamFloat LOC_REF=1.0", id, d);
  }
  {
    float pos = 1.0f, vel = 0.0f, kp = 30.0f, kd = 1.0f, tau = 0.0f;
    uint16_t tau_raw = floatToUint16(tau, T_MIN, T_MAX);
    uint16_t pos_raw = floatToUint16(pos, P_MIN, P_MAX);
    uint16_t vel_raw = floatToUint16(vel, V_MIN, V_MAX);
    uint16_t kp_raw  = floatToUint16(kp,  KP_MIN, KP_MAX);
    uint16_t kd_raw  = floatToUint16(kd,  KD_MIN, KD_MAX);
    uint32_t id = buildCanId(comm_type::MOTION_CONTROL, tau_raw, MOTOR_ID);
    uint8_t d[8] = {
      static_cast<uint8_t>((pos_raw >> 8) & 0xFF),
      static_cast<uint8_t>(pos_raw & 0xFF),
      static_cast<uint8_t>((vel_raw >> 8) & 0xFF),
      static_cast<uint8_t>(vel_raw & 0xFF),
      static_cast<uint8_t>((kp_raw  >> 8) & 0xFF),
      static_cast<uint8_t>(kp_raw  & 0xFF),
      static_cast<uint8_t>((kd_raw  >> 8) & 0xFF),
      static_cast<uint8_t>(kd_raw  & 0xFF),
    };
    dumpFrame("motionCtrl(p=1,kp=30,kd=1)", id, d);
  }

  Serial.println("[DIAG] === self-diagnostic done ===");
}
#endif

}

void setup() {
  Serial.begin(115200);
  // 起動直後に Serial が安定するまでの遅延は millis ベース統一方針のため
  // setup の最序盤のみ短時間ブロックを許容しない: そのまま進める
  Serial.println();
  Serial.println("EL05 test boot");

  g_twai_ready = g_motor.begin(TWAI_TX_PIN, TWAI_RX_PIN);
  if (g_twai_ready) {
    Serial.println("[TWAI] driver started @1Mbps TX=GPIO16 RX=GPIO4");
  } else {
    Serial.println("[TWAI] init failed; will retry every 1s");
    g_last_init_retry_ms = millis();
  }

  g_state_start_ms = millis();

#if EL05_SELF_DIAG
  runSelfDiag();
#endif
}

void loop() {
  const uint32_t now = millis();

  if (!g_twai_ready) {
    if (now - g_last_init_retry_ms >= 1000) {
      g_last_init_retry_ms = now;
      Serial.println("[TWAI] retrying init...");
      g_twai_ready = g_motor.begin(TWAI_TX_PIN, TWAI_RX_PIN);
      if (g_twai_ready) {
        Serial.println("[TWAI] driver started @1Mbps TX=GPIO16 RX=GPIO4");
        g_state_start_ms = now;
      }
    }
    return;
  }

  uint32_t print_interval_ms;
  switch (g_phase) {
    case Phase::P5_RUN:
      print_interval_ms = PHASE5_PRINT_INTERVAL_MS;
      break;
    case Phase::P6_RUN:
      print_interval_ms = PHASE6_PRINT_INTERVAL_MS;
      break;
    case Phase::EMERGENCY:
      // 緊急停止後はバス受信を止めずに観測のみ継続。表示は通常頻度。
      print_interval_ms = 500;
      break;
    default:
      print_interval_ms = 0;
      break;
  }
  pumpFeedback(now, print_interval_ms);

  if (g_phase == Phase::EMERGENCY) {
    if (now - g_last_status_ms >= 2000) {
      g_last_status_ms = now;
      printStatus();
    }
    return;
  }

  const uint32_t elapsed = now - g_state_start_ms;

  switch (g_phase) {
    case Phase::INIT: {
      if (elapsed >= 500) {
        transitionTo(Phase::P5_DISABLE);
      }
      break;
    }

    case Phase::P5_DISABLE: {
      if (elapsed == 0 || g_last_tx_ms == 0) {
        bool ok = g_motor.disable(MOTOR_ID, true);
        Serial.printf("[TX] disable(0x%02X,clrflt) %s\n", MOTOR_ID, ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 100) {
        g_have_feedback = false;
        transitionTo(Phase::P5_READ_POS);
      }
      break;
    }

    case Phase::P5_READ_POS: {
      // ロック位置は disable 直後に届く最新フィードバックを採用。
      // 200ms 待っても受信ゼロなら 0 にフォールバックして進行を止めない。
      if (elapsed >= 200) {
        if (g_have_feedback) {
          g_lock_pos = g_last_feedback.position;
          g_lock_pos_valid = true;
          Serial.printf("[PHASE] lock_pos=%.3f\n", g_lock_pos);
        } else {
          g_lock_pos = 0.0f;
          g_lock_pos_valid = false;
          Serial.println("[WARN] no feedback before lock; lock_pos=0.0 fallback");
        }
        transitionTo(Phase::P5_SET_MODE);
      }
      break;
    }

    case Phase::P5_SET_MODE: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.setRunMode(MOTOR_ID, robstride::RunMode::MIT);
        Serial.printf("[TX] setRunMode(MIT) %s\n", ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 100) {
        transitionTo(Phase::P5_ENABLE);
      }
      break;
    }

    case Phase::P5_ENABLE: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.enable(MOTOR_ID);
        Serial.printf("[TX] enable %s\n", ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 100) {
        Serial.printf("[PHASE] entering P5_RUN (5s, kp=%.1f kd=%.1f)\n", PHASE5_KP, PHASE5_KD);
        transitionTo(Phase::P5_RUN);
      }
      break;
    }

    case Phase::P5_RUN: {
      if (g_last_tx_ms == 0 || now - g_last_tx_ms >= PHASE5_TX_INTERVAL_MS) {
        g_last_tx_ms = now;
        g_motor.sendMotionControl(MOTOR_ID, g_lock_pos, 0.0f, PHASE5_KP, PHASE5_KD, 0.0f);
      }
      if (elapsed >= 5000) {
        transitionTo(Phase::P5_DISABLE_END);
      }
      break;
    }

    case Phase::P5_DISABLE_END: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.disable(MOTOR_ID, false);
        Serial.printf("[TX] disable %s\n", ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 500) {
        transitionTo(Phase::P6_DISABLE);
      }
      break;
    }

    case Phase::P6_DISABLE: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.disable(MOTOR_ID, true);
        Serial.printf("[TX] disable(0x%02X,clrflt) %s\n", MOTOR_ID, ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 50) {
        transitionTo(Phase::P6_SET_MODE);
      }
      break;
    }

    case Phase::P6_SET_MODE: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.setRunMode(MOTOR_ID, robstride::RunMode::POSITION);
        Serial.printf("[TX] setRunMode(POSITION) %s\n", ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 50) {
        transitionTo(Phase::P6_LIMIT_SPD);
      }
      break;
    }

    case Phase::P6_LIMIT_SPD: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.writeParamFloat(MOTOR_ID, robstride::param_id::LIMIT_SPD, PHASE6_LIMIT_SPD);
        Serial.printf("[TX] limit_spd=%.1f %s\n", PHASE6_LIMIT_SPD, ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 50) {
        transitionTo(Phase::P6_LIMIT_CUR);
      }
      break;
    }

    case Phase::P6_LIMIT_CUR: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.writeParamFloat(MOTOR_ID, robstride::param_id::LIMIT_CUR, PHASE6_LIMIT_CUR);
        Serial.printf("[TX] limit_cur=%.1f %s\n", PHASE6_LIMIT_CUR, ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 50) {
        transitionTo(Phase::P6_LOC_KP);
      }
      break;
    }

    case Phase::P6_LOC_KP: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.writeParamFloat(MOTOR_ID, robstride::param_id::LOC_KP, PHASE6_LOC_KP);
        Serial.printf("[TX] loc_kp=%.1f %s\n", PHASE6_LOC_KP, ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 50) {
        transitionTo(Phase::P6_SET_ZERO);
      }
      break;
    }

    case Phase::P6_SET_ZERO: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.setZero(MOTOR_ID);
        Serial.printf("[TX] setZero %s\n", ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      // 機械零位の内部反映に余裕を持たせる (公式 SDK 例に倣い 200ms)
      if (elapsed >= 200) {
        transitionTo(Phase::P6_ENABLE);
      }
      break;
    }

    case Phase::P6_ENABLE: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.enable(MOTOR_ID);
        Serial.printf("[TX] enable %s\n", ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 100) {
        Serial.println("[PHASE] entering P6_RUN (20s, position control)");
        transitionTo(Phase::P6_RUN);
      }
      break;
    }

    case Phase::P6_RUN: {
      if (g_last_tx_ms == 0 || now - g_last_tx_ms >= PHASE6_TX_INTERVAL_MS) {
        const float target = phase6Target(elapsed);
        static float s_prev_target = NAN;
        if (target != s_prev_target) {
          s_prev_target = target;
          Serial.printf("[CMD] target=%.3f\n", target);
        }
        g_motor.writeParamFloat(MOTOR_ID, robstride::param_id::LOC_REF, target);
        g_last_tx_ms = now;
      }
      if (elapsed >= 20000) {
        transitionTo(Phase::P6_DISABLE_END);
      }
      break;
    }

    case Phase::P6_DISABLE_END: {
      if (g_last_tx_ms == 0) {
        bool ok = g_motor.disable(MOTOR_ID, false);
        Serial.printf("[TX] disable %s\n", ok ? "OK" : "FAIL");
        g_last_tx_ms = now;
      }
      if (elapsed >= 200) {
        Serial.println("[PHASE] -> IDLE (sequence done)");
        transitionTo(Phase::IDLE);
      }
      break;
    }

    case Phase::IDLE: {
      if (now - g_last_status_ms >= 1000) {
        g_last_status_ms = now;
        printStatus();
      }
      break;
    }

    case Phase::EMERGENCY:
      break;
  }
}

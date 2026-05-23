#include "el05_driver.hpp"
#include <Arduino.h>
#include <string.h>

namespace robstride {

bool El05Driver::begin(gpio_num_t tx, gpio_num_t rx) {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, TWAI_MODE_NORMAL);
  g_config.tx_queue_len = 16;
  g_config.rx_queue_len = 64;
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
  if (err != ESP_OK) {
    Serial.printf("[EL05] twai_driver_install failed: %d\n", static_cast<int>(err));
    return false;
  }
  err = twai_start();
  if (err != ESP_OK) {
    Serial.printf("[EL05] twai_start failed: %d\n", static_cast<int>(err));
    return false;
  }
  return true;
}

bool El05Driver::sendFrame(uint32_t can_id, const uint8_t* data, uint8_t len) {
  twai_message_t msg = {};
  msg.extd = 1;
  msg.identifier = can_id;
  msg.data_length_code = len;
  memcpy(msg.data, data, len);
  esp_err_t err = twai_transmit(&msg, pdMS_TO_TICKS(10));
  if (err != ESP_OK) {
    Serial.printf("[EL05] twai_transmit failed: id=0x%08X err=%d\n",
                  static_cast<unsigned>(can_id), static_cast<int>(err));
    return false;
  }
  return true;
}

bool El05Driver::enable(uint8_t motor_id) {
  const uint32_t can_id = buildCanId(comm_type::ENABLE, host_id_, motor_id);
  uint8_t data[8] = {0};
  return sendFrame(can_id, data, 8);
}

bool El05Driver::disable(uint8_t motor_id, bool clear_fault) {
  const uint32_t can_id = buildCanId(comm_type::DISABLE, host_id_, motor_id);
  uint8_t data[8] = {0};
  data[0] = clear_fault ? 1 : 0;
  return sendFrame(can_id, data, 8);
}

bool El05Driver::setZero(uint8_t motor_id) {
  const uint32_t can_id = buildCanId(comm_type::SET_ZERO, host_id_, motor_id);
  uint8_t data[8] = {0};
  data[0] = 1;
  return sendFrame(can_id, data, 8);
}

bool El05Driver::writeParamFloat(uint8_t motor_id, uint16_t param, float value) {
  const uint32_t can_id = buildCanId(comm_type::WRITE_PARAM, host_id_, motor_id);
  uint8_t data[8] = {0};
  data[0] = static_cast<uint8_t>(param & 0xFF);
  data[1] = static_cast<uint8_t>((param >> 8) & 0xFF);
  memcpy(&data[4], &value, 4);
  return sendFrame(can_id, data, 8);
}

bool El05Driver::writeParamU8(uint8_t motor_id, uint16_t param, uint8_t value) {
  const uint32_t can_id = buildCanId(comm_type::WRITE_PARAM, host_id_, motor_id);
  uint8_t data[8] = {0};
  data[0] = static_cast<uint8_t>(param & 0xFF);
  data[1] = static_cast<uint8_t>((param >> 8) & 0xFF);
  data[4] = value;
  return sendFrame(can_id, data, 8);
}

bool El05Driver::setRunMode(uint8_t motor_id, uint8_t mode) {
  return writeParamU8(motor_id, param_id::RUN_MODE, mode);
}

bool El05Driver::sendMotionControl(uint8_t motor_id, float pos, float vel,
                                   float kp, float kd, float tau_ff) {
  const uint16_t tau_raw = floatToUint16(tau_ff, T_MIN, T_MAX);
  const uint32_t can_id  = buildCanId(comm_type::MOTION_CONTROL, tau_raw, motor_id);

  const uint16_t pos_raw = floatToUint16(pos, P_MIN, P_MAX);
  const uint16_t vel_raw = floatToUint16(vel, V_MIN, V_MAX);
  const uint16_t kp_raw  = floatToUint16(kp,  KP_MIN, KP_MAX);
  const uint16_t kd_raw  = floatToUint16(kd,  KD_MIN, KD_MAX);

  uint8_t data[8];
  data[0] = static_cast<uint8_t>((pos_raw >> 8) & 0xFF);
  data[1] = static_cast<uint8_t>(pos_raw & 0xFF);
  data[2] = static_cast<uint8_t>((vel_raw >> 8) & 0xFF);
  data[3] = static_cast<uint8_t>(vel_raw & 0xFF);
  data[4] = static_cast<uint8_t>((kp_raw >> 8) & 0xFF);
  data[5] = static_cast<uint8_t>(kp_raw & 0xFF);
  data[6] = static_cast<uint8_t>((kd_raw >> 8) & 0xFF);
  data[7] = static_cast<uint8_t>(kd_raw & 0xFF);
  return sendFrame(can_id, data, 8);
}

bool El05Driver::readFeedback(Feedback& out, uint32_t timeout_ms) {
  twai_message_t msg;
  esp_err_t err = twai_receive(&msg, pdMS_TO_TICKS(timeout_ms));
  if (err != ESP_OK) return false;
  if (!msg.extd) return false;

  const uint32_t id = msg.identifier;
  const uint8_t ct = (id >> 24) & 0x1F;
  if (ct != comm_type::FEEDBACK) return false;

  out.motor_id   = (id >> 8) & 0xFF;
  // mode_state: 仕様bit範囲は実機で要確定 (bit22 単独 vs bit22-21 の2bit)。
  // 現状は bit22-21 の2bit解釈で実装 (Phase 4 で実応答により確定する)
  out.mode_state = (id >> 22) & 0x03;
  out.fault_bits = (id >> 16) & 0x3F;

  const uint16_t pos_raw = (static_cast<uint16_t>(msg.data[0]) << 8) | msg.data[1];
  const uint16_t vel_raw = (static_cast<uint16_t>(msg.data[2]) << 8) | msg.data[3];
  const uint16_t tau_raw = (static_cast<uint16_t>(msg.data[4]) << 8) | msg.data[5];
  const uint16_t tmp_raw = (static_cast<uint16_t>(msg.data[6]) << 8) | msg.data[7];

  out.position    = uint16ToFloat(pos_raw, P_MIN, P_MAX);
  out.velocity    = uint16ToFloat(vel_raw, V_MIN, V_MAX);
  out.torque      = uint16ToFloat(tau_raw, T_MIN, T_MAX);
  out.temperature = static_cast<float>(tmp_raw) / 10.0f;
  return true;
}

}

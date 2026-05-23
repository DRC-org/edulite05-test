#pragma once

#include <stdint.h>
#include <string.h>
#include <math.h>

namespace robstride {

namespace comm_type {
constexpr uint8_t MOTION_CONTROL = 1;
constexpr uint8_t FEEDBACK       = 2;
constexpr uint8_t ENABLE         = 3;
constexpr uint8_t DISABLE        = 4;
constexpr uint8_t SET_ZERO       = 6;
constexpr uint8_t SET_ID         = 7;
constexpr uint8_t READ_PARAM     = 17;
constexpr uint8_t WRITE_PARAM    = 18;
}

namespace RunMode {
constexpr uint8_t MIT      = 0;
constexpr uint8_t POSITION = 1;
constexpr uint8_t VELOCITY = 2;
constexpr uint8_t CURRENT  = 3;
}

namespace param_id {
constexpr uint16_t RUN_MODE     = 0x7005;
constexpr uint16_t IQ_REF       = 0x7006;
constexpr uint16_t SPD_REF      = 0x700A;
constexpr uint16_t LIMIT_TORQUE = 0x700B;
constexpr uint16_t LOC_REF      = 0x7016;
constexpr uint16_t LIMIT_SPD    = 0x7017;
constexpr uint16_t LIMIT_CUR    = 0x7018;
constexpr uint16_t MECHPOS      = 0x7019;
constexpr uint16_t IQF          = 0x701A;
constexpr uint16_t MECHVEL      = 0x701B;
constexpr uint16_t VBUS         = 0x701C;
constexpr uint16_t LOC_KP       = 0x701E;
constexpr uint16_t SPD_KP       = 0x701F;
constexpr uint16_t SPD_KI       = 0x7020;
}

constexpr float P_MIN  = -12.57f;
constexpr float P_MAX  =  12.57f;
constexpr float V_MIN  = -50.0f;
constexpr float V_MAX  =  50.0f;
constexpr float T_MIN  = -6.0f;
constexpr float T_MAX  =  6.0f;
constexpr float KP_MIN = 0.0f;
constexpr float KP_MAX = 500.0f;
constexpr float KD_MIN = 0.0f;
constexpr float KD_MAX = 5.0f;

namespace fault_bit {
constexpr uint8_t UNDERVOLTAGE  = 1;
constexpr uint8_t OVERCURRENT   = 2;
constexpr uint8_t OVERTEMP      = 4;
constexpr uint8_t MAG_ENC_FAULT = 8;
constexpr uint8_t HALL_FAULT    = 16;
constexpr uint8_t UNCALIBRATED  = 32;
}

struct Feedback {
  uint8_t motor_id;
  uint8_t mode_state;
  uint8_t fault_bits;
  float   position;
  float   velocity;
  float   torque;
  float   temperature;
};

inline uint16_t floatToUint16(float v, float min, float max) {
  if (v < min) v = min;
  if (v > max) v = max;
  const float span = max - min;
  return static_cast<uint16_t>((v - min) * 65535.0f / span);
}

inline float uint16ToFloat(uint16_t raw, float min, float max) {
  const float span = max - min;
  return static_cast<float>(raw) * span / 65535.0f + min;
}

inline uint32_t buildCanId(uint8_t comm_type_v, uint16_t data_area_2, uint8_t target_id) {
  return ((static_cast<uint32_t>(comm_type_v) & 0x1F) << 24) |
         ((static_cast<uint32_t>(data_area_2) & 0xFFFF) << 8) |
         static_cast<uint32_t>(target_id);
}

}

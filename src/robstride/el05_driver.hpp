#pragma once

#include <stdint.h>
#include "driver/twai.h"
#include "driver/gpio.h"
#include "el05_protocol.hpp"

namespace robstride {

class El05Driver {
public:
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

  void setHostId(uint8_t id) { host_id_ = id; }
  uint8_t hostId() const { return host_id_; }

private:
  bool sendFrame(uint32_t can_id, const uint8_t* data, uint8_t len);
  uint8_t host_id_ = 0xFD;
};

}

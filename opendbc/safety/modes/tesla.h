#pragma once

#include "opendbc/safety/declarations.h"

#define TESLA_COMMON_RX_CHECKS \
  {.msg = {{0x2b9, 2, 8, 25U, .max_counter = 7U, .ignore_quality_flag = true}, { 0 }, { 0 }}},    /* DAS_control */                                  \
  {.msg = {{0x488, 2, 4, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* DAS_steeringControl */                          \
  {.msg = {{0x257, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* DI_speed (speed in kph, gas pressed) */         \
  {.msg = {{0x155, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                /* ESP_B (2nd speed in kph) */                     \
  {.msg = {{0x370, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* EPAS3S_sysStatus (steering angle) */            \
  {.msg = {{0x145, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                /* ESP_status (brakes) */                          \
  {.msg = {{0x286, 0, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* DI_state (acc state) */                         \
  {.msg = {{0x311, 0, 7, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* UI_warning (blinkers, buckle switch & doors) */ \

#define TESLA_VEHICLE_BUS_ADDR_CHECK \
  {.msg = {{0x3DF, 1, 8, 2U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},    /* UI_status2 */ \

#define TESLA_SPEED_BUTTON_RX_CHECK \
  {.msg = {{0x3C2, 1, 8, 2U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},   /* VCLEFT_switchStatus */ \

#define TESLA_STEERING_DISENGAGE_TORQUE 500 // cNm

static bool tesla_longitudinal = false;
static bool tesla_fsd_14 = false;
static bool tesla_steering_3_bit = false;
static bool tesla_stock_aeb = false;

// Only rising edges while controls are not allowed are considered for these systems:

// Car-initiated steering outside of autopilot:
// Lane Departure Avoidance, Emergency Lane Departure Avoidance, Autopark
static bool tesla_stock_steering_control = false;
static bool tesla_stock_steering_control_prev = false;

// Summon (includes Smart Summon)
// Only works while car is "off" when activated
// TODO: Fix when car is "on"
static bool tesla_summon = false;
static bool tesla_summon_prev = false;

// Autopark: the AP ECU drives DAS_control with APC_* states. DI_autoparkState is
// Summon-only, and MADS keeps controls_allowed_lateral at standstill, so neither
// the Summon nor the stock steering rising-edge path catches it.
static bool tesla_autopark = false;

// Scheme A OP/EAP coexistence (active only when TESLA_PARAM_SP_EAP_COEXIST is set)
static const uint32_t TESLA_OP_OWN_TIMEOUT_US = 60000U;
static const uint32_t TESLA_OP_LONG_STANDBY_TIMEOUT_US = 100000U;
static const int TESLA_MAX_STEER_ANGLE = 3600;
static bool tesla_eap_coexist = false;
static bool tesla_stock_ap_active = false;
static bool tesla_op_owned = false;
static uint32_t tesla_last_op_tx_ts = 0U;
static bool tesla_stock_acc_off = false;
static bool tesla_op_long_standby = false;
static uint32_t tesla_last_op_long_standby_ts = 0U;

static bool tesla_stock_parking(void) {
  return tesla_summon || tesla_autopark;
}

static bool tesla_coexist_stock_in_control(void) {
  return tesla_stock_parking() || tesla_stock_steering_control || tesla_stock_ap_active;
}

static bool tesla_is_op_owned(void) {
  if (tesla_coexist_stock_in_control() || !tesla_op_owned) {
    return false;
  }
  return safety_get_ts_elapsed(microsecond_timer_get(), tesla_last_op_tx_ts) <= TESLA_OP_OWN_TIMEOUT_US;
}

static bool tesla_is_op_long_standby(void) {
  if (tesla_coexist_stock_in_control() || tesla_stock_aeb || !tesla_stock_acc_off || !tesla_op_long_standby) {
    return false;
  }
  return safety_get_ts_elapsed(microsecond_timer_get(), tesla_last_op_long_standby_ts) <= TESLA_OP_LONG_STANDBY_TIMEOUT_US;
}

static void tesla_release_to_stock(void) {
  tesla_op_owned = false;
  tesla_op_long_standby = false;
  controls_allowed = false;
  m_mads_state.controls_requested_lateral = false;
  mads_exit_controls(MADS_DISENGAGE_REASON_STEERING_DISENGAGE);
}

// Detected VEHICLE bus
extern bool tesla_has_vehicle_bus;
bool tesla_has_vehicle_bus = false;

// Explicit opt-in: a CAN gateway forwards stock Chassis CAN to bus 1 and its 0x24A intent may clone the 0x249 stalk
static bool tesla_ch_turn_signal = false;

// Configured MADS screen button finger count (0 = disabled, 3-5 = expected touch-point count)
extern uint8_t tesla_mads_screen_button_fingers;
uint8_t tesla_mads_screen_button_fingers = 0U;

// Runtime stock longitudinal state. Python validates real 4-finger and dynamic
// requests, then changes this state through a safety-consumed handoff marker.
static bool tesla_stock_longitudinal_active = false;
static bool tesla_dynamic_auto_stock = false;
static bool tesla_ap_hybrid_handoff = false;
static bool tesla_ap_hybrid_lateral_handoff = false;
static bool tesla_ap_stock_lateral_active = false;
static bool tesla_auto_speed_limit = false;
static bool tesla_speed_button_rx_template_valid = false;
static uint8_t tesla_speed_button_rx_template[8] = {0U};
static uint32_t tesla_speed_button_rx_timestamp = 0U;
static bool tesla_speed_button_last_tx_valid = false;
static uint32_t tesla_speed_button_last_tx_timestamp = 0U;

// Blindspot ambient lighting: fresh template, fixed red palette, bounded session.
static uint8_t tesla_ambient_template[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
static bool tesla_ambient_template_valid = false;
static bool tesla_ambient_tx_valid = false;
static uint32_t tesla_ambient_template_ts = 0U;
static uint32_t tesla_ambient_tx_ts = 0U;
static uint32_t tesla_ambient_session_ts = 0U;
static uint8_t tesla_ambient_session_count = 0U;

static uint8_t tesla_stalk_template[4];
static bool tesla_stalk_valid = false;
static uint32_t tesla_stalk_rx_ts = 0U;
static uint32_t tesla_stalk_tx_ts = 0U;
static uint32_t tesla_stalk_window_ts = 0U;
static uint8_t tesla_stalk_count = 0U;

static uint8_t tesla_stalk_checksum(const CANPacket_t *msg) {
  static const uint8_t magic[16] = {0x9B, 0xE8, 0x2A, 0xD3, 0xD3, 0x83, 0x4C, 0x5E, 0x3F, 0x5E, 0xE2, 0x28, 0x3A, 0x13, 0xAF, 0xCE};
  const uint8_t data[4] = {msg->data[1] & 0xF0U, msg->data[2], msg->data[3], 0U};
  uint8_t crc = 0U;
  for (uint8_t i = 0U; i < 4U; i++) {
    crc ^= data[i];
    for (uint8_t j = 0U; j < 8U; j++) {
      crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x2FU) : (uint8_t)(crc << 1);
    }
  }
  return crc ^ magic[msg->data[1] & 0xFU];
}

static uint8_t tesla_get_counter(const CANPacket_t *msg) {

  uint8_t cnt = 0;
  if (msg->addr == 0x2b9U) {
    // Signal: DAS_controlCounter
    cnt = msg->data[6] >> 5;
  } else if (msg->addr == 0x488U) {
    // Signal: DAS_steeringControlCounter
    cnt = msg->data[2] & 0x0FU;
  } else if ((msg->addr == 0x257U) || (msg->addr == 0x145U) || (msg->addr == 0x286U) || (msg->addr == 0x311U)) {
    // Signal: DI_speedCounter, ESP_statusCounter, DI_locStatusCounter, UI_warningCounter
    cnt = msg->data[1] & 0x0FU;
  } else if (msg->addr == 0x155U) {
    // Signal: ESP_wheelRotationCounter
    cnt = msg->data[6] >> 4;
  } else if (msg->addr == 0x370U) {
    // Signal: EPAS3S_sysStatusCounter
    cnt = msg->data[6] & 0x0FU;
  } else {
  }
  return cnt;
}

static int _tesla_get_checksum_byte(const int addr) {
  int checksum_byte = -1;
  if ((addr == 0x370) || (addr == 0x2b9) || (addr == 0x155)) {
    // Signal: EPAS3S_sysStatusChecksum, DAS_controlChecksum, ESP_wheelRotationChecksum
    checksum_byte = 7;
  } else if (addr == 0x488) {
    // Signal: DAS_steeringControlChecksum
    checksum_byte = 3;
  } else if ((addr == 0x257) || (addr == 0x145) || (addr == 0x286) || (addr == 0x311)) {
    // Signal: DI_speedChecksum, ESP_statusChecksum, DI_locStatusChecksum, UI_warningChecksum
    checksum_byte = 0;
  } else {
  }
  return checksum_byte;
}

static uint32_t tesla_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  int checksum_byte = _tesla_get_checksum_byte(msg->addr);
  if (checksum_byte != -1) {
    chksum = msg->data[checksum_byte];
  }
  return chksum;
}

static uint32_t tesla_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  int checksum_byte = _tesla_get_checksum_byte(msg->addr);

  if (checksum_byte != -1) {
    chksum = (uint8_t)((msg->addr & 0xFFU) + ((msg->addr >> 8) & 0xFFU));
    int len = GET_LEN(msg);
    for (int i = 0; i < len; i++) {
      if (i != checksum_byte) {
        chksum += msg->data[i];
      }
    }
  }
  return chksum;
}

static bool tesla_get_quality_flag_valid(const CANPacket_t *msg) {

  bool valid = false;
  if (msg->addr == 0x155U) {
    valid = (msg->data[5] & 0x1U) == 0x1U;  // ESP_wheelSpeedsQF
  } else if (msg->addr == 0x145U) {
    int user_brake_status = (msg->data[3] >> 5) & 0x03U;
    valid = (user_brake_status != 0) && (user_brake_status != 3);  // ESP_driverBrakeApply=NotInit_orOff, Faulty_SNA
  } else {
  }
  return valid;
}

static int tesla_get_steer_ctrl_type(const int ctrl_type) {
  // Returns ANGLE_CONTROL-equivalent control type for FSD 14
  int steer_ctrl_type = ctrl_type;
  if (tesla_fsd_14) {
    if (ctrl_type == 1) {
      steer_ctrl_type = 2;
    } else if (ctrl_type == 2) {
      steer_ctrl_type = 1;
    } else {
    }
  }
  return steer_ctrl_type;
}

static void tesla_ambient_rx_observer(const CANPacket_t *msg) {
  if (!msg->extended && !msg->returned && !msg->rejected) {
    if (tesla_eap_coexist && (msg->bus == 2U) && (msg->addr == 0x39bU)) {
      const uint8_t ap_state = msg->data[0] & 0x0FU;  // DAS_autopilotState
      tesla_stock_ap_active = (ap_state == 3U) || (ap_state == 4U) || (ap_state == 5U) ||
                              (ap_state == 6U) || (ap_state == 8U);
      if (tesla_stock_ap_active) {
        tesla_release_to_stock();
      }
    }
    if ((msg->bus == 1U) && (msg->addr == 0x249U)) {
      tesla_stalk_valid = (GET_LEN(msg) == 4U) && ((msg->data[2] & 0xFU) == 0U) &&
                          (msg->data[0] == tesla_stalk_checksum(msg));
      if (tesla_stalk_valid) {
        for (uint8_t i = 0U; i < 4U; i++) {
          tesla_stalk_template[i] = msg->data[i];
        }
        tesla_stalk_rx_ts = microsecond_timer_get();
      }
    }

    if ((GET_LEN(msg) == 7U) && (msg->bus == 1U) && (msg->addr == 0x679U)) {
      for (uint8_t i = 0U; i < 7U; i++) {
        tesla_ambient_template[i] = msg->data[i];
      }
      tesla_ambient_template_ts = microsecond_timer_get();
      tesla_ambient_template_valid = true;
    }
  }
}

static void tesla_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == 0U) {
    // Steering angle: (0.1 * val) - 819.2 in deg.
    if (msg->addr == 0x370U) {
      // Store it 1/10 deg to match steering request
      const int angle_meas_new = (((msg->data[4] & 0x3FU) << 8) | msg->data[5]) - 8192U;
      update_sample(&angle_meas, angle_meas_new);
      if (tesla_eap_coexist && !tesla_is_op_owned()) {
        int clamped = angle_meas_new;
        if (clamped > TESLA_MAX_STEER_ANGLE) { clamped = TESLA_MAX_STEER_ANGLE; }
        if (clamped < -TESLA_MAX_STEER_ANGLE) { clamped = -TESLA_MAX_STEER_ANGLE; }
        desired_angle_last = clamped;
      }

      const int hands_on_level = msg->data[4] >> 6;  // EPAS3S_handsOnLevel
      const int torsion_bar_torque = (((msg->data[2] & 0x0FU) << 8) | msg->data[3]) - 2050;  // EPAS3S_torsionBarTorque in 0.01 Nm
      const int eac_status = msg->data[6] >> 5;  // EPAS3S_eacStatus
      const int eac_error_code = msg->data[2] >> 4;  // EPAS3S_eacErrorCode

      // Disengage on user override, or if high angle rate fault from user overriding extremely quickly
      steering_disengage = (hands_on_level >= 3) ||
                           (SAFETY_ABS(torsion_bar_torque) > TESLA_STEERING_DISENGAGE_TORQUE) ||
                           ((eac_status == 0) && (eac_error_code == 9));
    }

    // Vehicle speed (DI_speed)
    if (msg->addr == 0x257U) {
      // Vehicle speed: ((val * 0.08) - 40) / MS_TO_KPH
      float speed = ((((msg->data[2] << 4) | (msg->data[1] >> 4)) * 0.08) - 40.) * KPH_TO_MS;
      UPDATE_VEHICLE_SPEED(speed);

      // Signal: DI_accelPedalPressed
      gas_pressed = GET_BIT(msg, 34U);
    }

    // 2nd vehicle speed (ESP_B)
    if (msg->addr == 0x155U) {
      // Disable controls if speeds from DI (Drive Inverter) and ESP ECUs are too far apart.
      float esp_speed = (((msg->data[6] & 0x0FU) << 6) | (msg->data[5] >> 2)) * 0.5 * KPH_TO_MS;
      speed_mismatch_check(esp_speed);
    }

    // Brake pressed
    if (msg->addr == 0x145U) {
      brake_pressed = ((msg->data[3] >> 5) & 0x03U) == 2U;
    }

    // Cruise and Summon state
    if (msg->addr == 0x286U) {
      // Summon state
      int autopark_state = (msg->data[3] >> 1) & 0x0FU;  // DI_autoparkState (used by Summon, not actually used by autopark)
      bool tesla_summon_now = (autopark_state == 3) ||  // ACTIVE
                                (autopark_state == 4) ||  // COMPLETE
                                (autopark_state == 9) ||  // SELFPARK_STARTED
                                (tesla_eap_coexist && ((autopark_state == 2) || (autopark_state == 5) || (autopark_state == 7)));

      // Only consider rising edges while controls are not allowed
      if (tesla_summon_now && !tesla_summon_prev && !cruise_engaged_prev) {
        tesla_summon = true;
      }
      if (!tesla_summon_now) {
        tesla_summon = false;
      }
      tesla_summon_prev = tesla_summon_now;
      if (tesla_eap_coexist && tesla_summon) {
        tesla_release_to_stock();
      }

      // Cruise state
      int cruise_state = (msg->data[1] >> 4) & 0x07U;
      bool cruise_engaged = (cruise_state == 2) ||  // ENABLED
                            (cruise_state == 3) ||  // STANDSTILL
                            (cruise_state == 4) ||  // OVERRIDE
                            (cruise_state == 6) ||  // PRE_FAULT
                            (cruise_state == 7);    // PRE_CANCEL
      cruise_engaged = cruise_engaged && (tesla_eap_coexist ? !tesla_coexist_stock_in_control() : !tesla_stock_parking());

      pcm_cruise_check(cruise_engaged);
    }

    if (msg->addr == 0x155U) {
      vehicle_moving = !GET_BIT(msg, 41U);  // ESP_vehicleStandstillSts
    }
  }

  if (msg->bus == 1U) {
    // Preserve fresh, idle frames received from the vehicle. Validation TX is
    // only allowed to clone these frames and alter the documented request bits.
    if ((msg->addr == 0x3C2U) && (GET_LEN(msg) == 8U) &&
        ((msg->data[0] & 0x03U) == 1U) && ((msg->data[3] & 0x3FU) == 0U)) {
      for (uint8_t i = 0U; i < 8U; i++) {
        tesla_speed_button_rx_template[i] = msg->data[i];
      }
      tesla_speed_button_rx_timestamp = microsecond_timer_get();
      tesla_speed_button_rx_template_valid = true;
    }

    if (msg->addr == 0x3DFU) {
      if (tesla_mads_screen_button_fingers != 0U) {
        mads_button_press = (msg->data[3] == tesla_mads_screen_button_fingers) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
      }

    }
  }

  if (msg->bus == 2U) {
    // DAS_control
    if (msg->addr == 0x2b9U) {
      // "AEB_ACTIVE"
      tesla_stock_aeb = (msg->data[2] & 0x03U) == 1U;

      // Active maneuver only: APC_BACKWARD, APC_FORWARD, APC_PAUSE, APC_SELFPARK_START.
      // No engagement gate: DI_state may report cruise before the first APC frame, and
      // yielding to the OEM parking maneuver only removes sunnypilot actuation.
      int acc_state = msg->data[1] >> 4;
      tesla_autopark = (acc_state == 5) || (acc_state == 6) || (acc_state == 9) || (acc_state == 11);
      if (tesla_eap_coexist) {
        if (tesla_autopark) {
          tesla_release_to_stock();
        }
        tesla_stock_acc_off = (acc_state == 0);
        if (!tesla_stock_acc_off || tesla_stock_aeb) {
          tesla_op_long_standby = false;
        }
      }
    }

    // DAS_steeringControl
    if (msg->addr == 0x488U) {
      int steering_control_type = msg->data[2] >> (tesla_steering_3_bit ? 5U : 6U);
      bool tesla_stock_steering_control_now = steering_control_type != 0;  // "NONE"

      if (tesla_eap_coexist) {
        tesla_stock_steering_control = tesla_stock_steering_control_now;
        if (tesla_stock_steering_control) {
          tesla_release_to_stock();
        }
      } else {
        // Only consider rising edges while controls are not allowed
        if (tesla_stock_steering_control_now && !tesla_stock_steering_control_prev && !(controls_allowed || controls_allowed_lateral)) {
          tesla_stock_steering_control = true;
        }
        if (!tesla_stock_steering_control_now) {
          tesla_stock_steering_control = false;
        }
        tesla_stock_steering_control_prev = tesla_stock_steering_control_now;
      }
    }
  }
}


static bool tesla_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits TESLA_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10,
    .frequency = 50U,
  };

  // NOTE: based off TESLA_MODEL_Y to match openpilot
  const AngleSteeringParams TESLA_STEERING_PARAMS = {
    .slip_factor = -0.000580374383851451,  // calc_slip_factor(VM)
    .steer_ratio = 12.,
    .wheelbase = 2.89,
  };

  const LongitudinalLimits TESLA_LONG_LIMITS = {
    .max_accel = 425,       // 2 m/s^2
    .min_accel = 288,       // -3.48 m/s^2
    .inactive_accel = 375,  // 0. m/s^2
  };

  bool tx = true;
  bool violation = false;
  bool longitudinal_takeover = false;
  bool lateral_takeover = false;

  // Don't send any messages when Autopark/Summon (or EAP/LKAS in coexist mode) is active
  if (tesla_eap_coexist ? tesla_coexist_stock_in_control() : tesla_stock_parking()) {
    violation = true;
  }

  // Steering control: (0.1 * val) - 1638.35 in deg.
  if (msg->addr == 0x488U) {
    // We use 1/10 deg as a unit here
    int raw_angle_can = ((msg->data[0] & 0x7FU) << 8) | msg->data[1];
    int desired_angle = raw_angle_can - 16384;
    int steer_control_type = msg->data[2] >> (tesla_steering_3_bit ? 5U : 6U);
    const int angle_ctrl_type = tesla_get_steer_ctrl_type(1);
    const int lkas_ctrl_type = tesla_get_steer_ctrl_type(2);
    bool steer_control_enabled = (steer_control_type == angle_ctrl_type) ||  // ANGLE_CONTROL
                                 (steer_control_type == lkas_ctrl_type);     // LANE_KEEP_ASSIST

    // Control type 3 is reserved as an internal AP lateral handoff marker.
    // It opens OEM steering forwarding and is never transmitted to the vehicle.
    if (tesla_ap_hybrid_lateral_handoff && (steer_control_type == 3)) {
      tesla_ap_stock_lateral_active = true;
      return false;
    }
    lateral_takeover = tesla_ap_stock_lateral_active;

    if (steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, TESLA_STEERING_LIMITS, TESLA_STEERING_PARAMS)) {
      violation = true;
    }

    bool valid_steer_control_type = (steer_control_type == 0) ||  // NONE
                                    (steer_control_type == angle_ctrl_type) ||  // ANGLE_CONTROL
                                    (steer_control_type == lkas_ctrl_type);     // LANE_KEEP_ASSIST
    if (!valid_steer_control_type) {
      violation = true;
    }

    if (tesla_stock_steering_control) {
      // Don't allow any steering commands when stock LKAS is active
      violation = true;
    }

    if (tesla_eap_coexist && !violation) {
      if (steer_control_enabled || (tesla_is_op_owned() && controls_allowed)) {
        tesla_op_owned = true;
        tesla_last_op_tx_ts = microsecond_timer_get();
      } else {
        tesla_op_owned = false;
      }
    }
  }

  // APS_eacMonitor: in coexist mode, only transmit while OP owns the bus
  if (tesla_eap_coexist && (msg->addr == 0x27dU)) {
    if (!tesla_is_op_owned()) {
      violation = true;
    }
  }

  // DAS_control: longitudinal control message
  if (msg->addr == 0x2b9U) {
    int aeb_event = msg->data[2] & 0x03U;

    // AEB event 3 is reserved as an internal handoff marker. It is always
    // consumed here and never reaches the vehicle. The first normal OP frame
    // atomically closes OEM forwarding before it is transmitted.
    if ((tesla_has_vehicle_bus || tesla_dynamic_auto_stock || tesla_ap_hybrid_handoff) && (aeb_event == 3)) {
      tesla_stock_longitudinal_active = true;
      return false;
    }
    longitudinal_takeover = tesla_stock_longitudinal_active && (aeb_event == 0);

    // No AEB events may be sent by openpilot
    if (aeb_event != 0) {
      violation = true;
    }

    // Don't send long/cancel messages when the stock AEB system is active
    if (tesla_stock_aeb) {
      violation = true;
    }

    int raw_accel_max = ((msg->data[6] & 0x1FU) << 4) | (msg->data[5] >> 4);
    int raw_accel_min = ((msg->data[5] & 0x0FU) << 5) | (msg->data[4] >> 3);
    int acc_state = msg->data[1] >> 4;

    if (tesla_longitudinal) {
      // Stock mode echoes Tesla's own DAS_control values via TX channel.
      // These are inherently safe — skip accel checks so hard braking etc. passes.
      if (!tesla_stock_longitudinal_active || longitudinal_takeover) {
        // SP mode: OP's own DAS_control — enforce safety limits.
        if ((raw_accel_max < TESLA_LONG_LIMITS.inactive_accel) && (raw_accel_min < TESLA_LONG_LIMITS.inactive_accel)) {
          violation = true;
        }
        violation |= longitudinal_accel_checks(raw_accel_max, TESLA_LONG_LIMITS);
        violation |= longitudinal_accel_checks(raw_accel_min, TESLA_LONG_LIMITS);
      }
      if (tesla_eap_coexist) {
        const bool zero_actuation = (raw_accel_min == TESLA_LONG_LIMITS.inactive_accel) &&
                                    (raw_accel_max == TESLA_LONG_LIMITS.inactive_accel);
        const bool low_speed_standby_ok = (acc_state == 4) && zero_actuation && tesla_stock_acc_off && !controls_allowed;
        if ((acc_state != 13) && !tesla_is_op_owned() && !controls_allowed && !low_speed_standby_ok) {
          violation = true;
        }
        if (!violation && low_speed_standby_ok) {
          tesla_op_long_standby = true;
          tesla_last_op_long_standby_ts = microsecond_timer_get();
        } else if (!violation && (acc_state != 13) && controls_allowed) {
          tesla_op_owned = true;
          tesla_op_long_standby = false;
          tesla_last_op_tx_ts = microsecond_timer_get();
        }
      }
    } else {
      // Can only send cancel longitudinal messages when not controlling longitudinal
      if (acc_state != 13) {  // ACC_CANCEL_GENERIC_SILENT
        violation = true;
      }

      // No actuation is allowed when not controlling longitudinal
      if ((raw_accel_max != TESLA_LONG_LIMITS.inactive_accel) || (raw_accel_min != TESLA_LONG_LIMITS.inactive_accel)) {
        violation = true;
      }
    }
  }

  if (msg->addr == 0x679U) {
    const uint32_t now = microsecond_timer_get();
    const bool fresh = tesla_ambient_template_valid &&
      (safety_get_ts_elapsed(now, tesla_ambient_template_ts) <= 1000000U);
    const bool target = (((msg->data[5] & 0xF8U) == 0xA8U) && ((msg->data[6] & 1U) == 0U)) ||
                        (((msg->data[5] & 0xF8U) == 0x50U) && ((msg->data[6] & 1U) == 1U)) ||
                        (((msg->data[5] & 0xF8U) == 0xF8U) && ((msg->data[6] & 1U) == 1U));
    const uint8_t brightness = msg->data[4] & 0x7FU;
    // Only the requested blindspot palette/brightness, plus the existing red test.
    const bool alert_color = (msg->data[1] == 255U) && (msg->data[2] == 0U) &&
      (msg->data[3] == 0U) && (brightness <= 100U);
    const bool fixed_alert = (msg->data[0] == ((tesla_ambient_template[0] & 1U) | 2U)) && alert_color &&
      ((msg->data[4] & 0x80U) == (tesla_ambient_template[4] & 0x80U)) &&
      ((msg->data[5] & 7U) == (tesla_ambient_template[5] & 6U)) &&
      ((msg->data[6] & 0xFEU) == (tesla_ambient_template[6] & 0xFEU));
    const bool new_session = !tesla_ambient_tx_valid || (safety_get_ts_elapsed(now, tesla_ambient_tx_ts) >= 1000000U);
    // Host sends at 10 Hz; retain the 150-frame / 15-second accessory session cap.
    const bool rate = !tesla_ambient_tx_valid || (safety_get_ts_elapsed(now, tesla_ambient_tx_ts) >= 80000U);
    const bool session = new_session || ((safety_get_ts_elapsed(now, tesla_ambient_session_ts) < 15000000U) &&
                                        (tesla_ambient_session_count < 150U));
    if (!tesla_has_vehicle_bus || !fresh || !target || !fixed_alert || !rate || !session) {
      violation = true;
    }
    if (!violation) {
      if (new_session) {
        tesla_ambient_session_ts = now;
        tesla_ambient_session_count = 0U;
      }
      tesla_ambient_session_count++;
      tesla_ambient_tx_valid = true;
      tesla_ambient_tx_ts = now;
    }
  }

  if (msg->addr == 0x249U) {
    const uint32_t now = microsecond_timer_get();
    const uint8_t turn = msg->data[2] & 0xFU;
    const bool fresh = tesla_stalk_valid && (safety_get_ts_elapsed(now, tesla_stalk_rx_ts) <= 300000U);
    const bool clone = ((msg->data[1] & 0xF0U) == (tesla_stalk_template[1] & 0xF0U)) &&
                       ((msg->data[2] & 0xF0U) == (tesla_stalk_template[2] & 0xF0U)) &&
                       (msg->data[3] == tesla_stalk_template[3]);
    const bool counter = (msg->data[1] & 0xFU) == ((tesla_stalk_template[1] + 1U) & 0xFU);
    const bool new_window = (tesla_stalk_count == 0U) || (safety_get_ts_elapsed(now, tesla_stalk_window_ts) >= 10000000U);
    const bool rate = (tesla_stalk_count == 0U) || (safety_get_ts_elapsed(now, tesla_stalk_tx_ts) >= 40000U);
    if ((!tesla_has_vehicle_bus && !tesla_ch_turn_signal) || !controls_allowed || !fresh || !clone || !counter ||
        ((turn != 2U) && (turn != 6U)) || (msg->data[0] != tesla_stalk_checksum(msg)) ||
        !rate || (!new_window && (tesla_stalk_count >= 30U))) {
      violation = true;
    }
    if (!violation) {
      if (new_window) {
        tesla_stalk_window_ts = now;
        tesla_stalk_count = 0U;
      }
      tesla_stalk_count++;
      tesla_stalk_tx_ts = now;
      tesla_stalk_valid = false;
    }
  }

  // Right scroll wheel: a signed one- or five-tick movement cloned from a fresh vehicle RX frame.
  if (msg->addr == 0x3C2U) {
    const uint8_t right_scroll_ticks = msg->data[3] & 0x3FU;
    const bool tick_allowed = (right_scroll_ticks == 1U) || (right_scroll_ticks == 0x3FU) ||
                              (right_scroll_ticks == 5U) || (right_scroll_ticks == 0x3BU);
    bool template_matches = (msg->data[3] & 0xC0U) == (tesla_speed_button_rx_template[3] & 0xC0U);
    for (uint8_t i = 0U; i < 8U; i++) {
      if (i != 3U) {
        template_matches &= msg->data[i] == tesla_speed_button_rx_template[i];
      }
    }
    const bool template_fresh = tesla_speed_button_rx_template_valid &&
      (safety_get_ts_elapsed(microsecond_timer_get(), tesla_speed_button_rx_timestamp) <= 1500000U);
    const bool rate_allowed = !tesla_speed_button_last_tx_valid ||
      (safety_get_ts_elapsed(microsecond_timer_get(), tesla_speed_button_last_tx_timestamp) >= 250000U);
    const bool automatic_mode_allowed = tesla_auto_speed_limit && controls_allowed;
    const bool button_valid = tesla_has_vehicle_bus && automatic_mode_allowed &&
      tick_allowed && template_matches && template_fresh && rate_allowed;
    if (!button_valid) {
      violation = true;
    } else {
      tesla_speed_button_last_tx_valid = true;
      tesla_speed_button_last_tx_timestamp = microsecond_timer_get();
    }
  }

  if (violation) {
    tx = false;
  }

  if (longitudinal_takeover && tx) {
    tesla_stock_longitudinal_active = false;
  }
  if (lateral_takeover && tx) {
    tesla_ap_stock_lateral_active = false;
  }

  return tx;
}

static bool tesla_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == 2) {
    if (tesla_eap_coexist) {
      if (tesla_is_op_owned()) {
        if ((addr == 0x27d) || (addr == 0x488)) {
          block_msg = true;
        }
        if (tesla_longitudinal && (addr == 0x2b9) && !tesla_stock_aeb) {
          block_msg = true;
        }
      } else if (tesla_longitudinal && (addr == 0x2b9) && tesla_is_op_long_standby()) {
        block_msg = true;
      }
    } else if (!tesla_stock_parking()) {
      // APS_eacMonitor
      if (addr == 0x27d) {
        block_msg = true;
      }

      // DAS_steeringControl
      if ((addr == 0x488) && !tesla_stock_steering_control && !tesla_ap_stock_lateral_active) {
        block_msg = true;
      }

      // DAS_control - block OEM longitudinal only while SP/openpilot longitudinal is active.
      // In stock longitudinal mode, forward the OEM DAS_control instead of reconstructing it in Python.
      if (tesla_longitudinal && (addr == 0x2b9) && !tesla_stock_aeb && !tesla_stock_longitudinal_active) {
        block_msg = true;
      }
    }
  }

  return block_msg;
}

typedef struct {
  uint16_t addr;
  uint8_t bus;
  uint8_t len;
  bool require_engaged;
  uint32_t min_interval_us;
  bool has_tx;
  uint32_t last_tx_ts;
} TeslaDynamicTxMsg;

static TeslaDynamicTxMsg tesla_dynamic_tx_msgs[DYNAMIC_TX_MAX_MSGS];
static uint8_t tesla_dynamic_tx_msgs_len = 0U;

// Mirrors panda's is_car_safety_mode(): the table is frozen in every car safety mode.
static bool dynamic_tx_locked(void) {
  return (current_safety_mode != SAFETY_SILENT) && (current_safety_mode != SAFETY_NOOUTPUT) &&
         (current_safety_mode != SAFETY_ALLOUTPUT) && (current_safety_mode != SAFETY_ELM327);
}

uint8_t safety_clear_dynamic_tx_whitelist(void) {
  uint8_t ret = DYNAMIC_TX_ERR_LOCKED;
  if (!dynamic_tx_locked()) {
    tesla_dynamic_tx_msgs_len = 0U;
    ret = DYNAMIC_TX_OK;
  }
  return ret;
}

uint8_t safety_add_dynamic_tx_whitelist(uint16_t param1, uint16_t param2) {
  // Every static Tesla Bus-1 TX/RX-check ID; dynamic rules may never clone or shadow them.
  static const uint16_t protected_addrs[] = {0x3C2U, 0x249U, 0x679U, 0x300U, 0x301U, 0x3DFU};
  const uint16_t addr = (uint16_t)(param1 & 0x07FFU);
  const uint8_t bus = (uint8_t)((param1 >> 11U) & 0x03U);
  const bool require_engaged = ((param1 >> 13U) & 0x01U) != 0U;
  const uint8_t len = (uint8_t)(param2 & 0x0FU);
  const uint16_t raw_interval_ms = (uint16_t)((param2 >> 4U) & 0x0FFFU);

  uint8_t ret = DYNAMIC_TX_OK;
  if (dynamic_tx_locked()) {
    ret = DYNAMIC_TX_ERR_LOCKED;
  } else if (((param1 & 0xC000U) != 0U) || (bus != 1U) || (addr == 0U) || (len == 0U) || (len > 8U)) {
    ret = DYNAMIC_TX_ERR_INVALID;
  } else {
    for (uint8_t i = 0U; i < (uint8_t)(sizeof(protected_addrs) / sizeof(protected_addrs[0])); i++) {
      if (protected_addrs[i] == addr) {
        ret = DYNAMIC_TX_ERR_PROTECTED;
      }
    }
    for (uint8_t i = 0U; (ret == DYNAMIC_TX_OK) && (i < tesla_dynamic_tx_msgs_len); i++) {
      if ((tesla_dynamic_tx_msgs[i].addr == addr) && (tesla_dynamic_tx_msgs[i].bus == bus)) {
        ret = DYNAMIC_TX_ERR_INVALID;
      }
    }
    if ((ret == DYNAMIC_TX_OK) && (tesla_dynamic_tx_msgs_len >= DYNAMIC_TX_MAX_MSGS)) {
      ret = DYNAMIC_TX_ERR_FULL;
    }
  }

  if (ret == DYNAMIC_TX_OK) {
    tesla_dynamic_tx_msgs[tesla_dynamic_tx_msgs_len] = (TeslaDynamicTxMsg){
      .addr = addr,
      .bus = bus,
      .len = len,
      .require_engaged = require_engaged,
      .min_interval_us = (raw_interval_ms < 10U) ? DYNAMIC_TX_MIN_INTERVAL_US : ((uint32_t)raw_interval_ms * 1000U),
      .has_tx = false,
      .last_tx_ts = 0U,
    };
    tesla_dynamic_tx_msgs_len++;
  }
  return ret;
}

// Only reached for frames outside the static TX list, in SAFETY_TESLA, without relay malfunction.
// require_engaged uses controls_allowed (not controls_allowed_lateral), matching the engaged-only 0x249 clone.
static bool tesla_dynamic_tx_hook(const CANPacket_t *msg) {
  bool tx = false;
  if (!tesla_stock_parking() && tesla_has_vehicle_bus && !msg->extended && (msg->bus == 1U)) {
    for (uint8_t i = 0U; i < tesla_dynamic_tx_msgs_len; i++) {
      TeslaDynamicTxMsg *entry = &tesla_dynamic_tx_msgs[i];
      if (msg_matches(msg, entry->addr, entry->bus, entry->len)) {
        const uint32_t ts = microsecond_timer_get();
        const bool engaged_ok = !entry->require_engaged || controls_allowed;
        const bool rate_ok = !entry->has_tx || ((uint32_t)(ts - entry->last_tx_ts) >= entry->min_interval_us);
        if (engaged_ok && rate_ok) {
          entry->last_tx_ts = ts;
          entry->has_tx = true;
          tx = true;
        }
        break;
      }
    }
  }
  return tx;
}

static safety_config tesla_init(uint16_t param) {

  static const CanMsg TESLA_M3_Y_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},   // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = false},                                   // DAS_control (for cancel)
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},   // APS_eacMonitor
    {0x3C2, 1, 8, .check_relay = false, .disable_static_blocking = true},  // VCLEFT_switchStatus (automatic speed limit)
    {0x249, 1, 4, .check_relay = false, .disable_static_blocking = true}, // Bounded turn-stalk clone
    {0x679, 1, 7, .check_relay = false, .disable_static_blocking = true}, // Bounded blindspot ambient lighting
  };

  static const CanMsg TESLA_M3_Y_LONG_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_control
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},  // APS_eacMonitor
    {0x3C2, 1, 8, .check_relay = false, .disable_static_blocking = true}, // VCLEFT_switchStatus (automatic speed limit)
    {0x249, 1, 4, .check_relay = false, .disable_static_blocking = true}, // Bounded turn-stalk clone
    {0x679, 1, 7, .check_relay = false, .disable_static_blocking = true}, // Bounded blindspot ambient lighting
  };

  const uint16_t TESLA_FLAG_FSD_14 = 2;
  const uint16_t TESLA_FLAG_STEERING_3_BIT = 4;
  tesla_steering_3_bit = GET_FLAG(param, TESLA_FLAG_STEERING_3_BIT);
  tesla_fsd_14 = GET_FLAG(param, TESLA_FLAG_FSD_14) && !tesla_steering_3_bit;

#ifdef ALLOW_DEBUG
  const uint16_t TESLA_FLAG_LONGITUDINAL_CONTROL = 1;
  tesla_longitudinal = GET_FLAG(param, TESLA_FLAG_LONGITUDINAL_CONTROL);
#endif

  const uint16_t TESLA_PARAM_SP_VEHICLE_BUS = 1;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_3_FINGER = 2;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_5_FINGER = 8;
  const uint16_t TESLA_PARAM_SP_DYNAMIC_AUTO_STOCK = 16;
  const uint16_t TESLA_PARAM_SP_AP_HYBRID_HANDOFF = 64;
  const uint16_t TESLA_PARAM_SP_AP_HYBRID_LATERAL_HANDOFF = 128;
  const uint16_t TESLA_PARAM_SP_AUTO_SPEED_LIMIT = 1024;
  const uint16_t TESLA_PARAM_SP_CH_TURN_SIGNAL = 4096;
  const uint16_t TESLA_PARAM_SP_EAP_COEXIST = 8192;

  tesla_has_vehicle_bus = GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_VEHICLE_BUS);

  if (GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_3_FINGER)) {
    tesla_mads_screen_button_fingers = 3U;
  } else if (GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_5_FINGER)) {
    tesla_mads_screen_button_fingers = 5U;
  } else {
    tesla_mads_screen_button_fingers = 0U;
  }

  tesla_dynamic_auto_stock = GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_DYNAMIC_AUTO_STOCK);
  tesla_ap_hybrid_handoff = GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_AP_HYBRID_HANDOFF);
  tesla_ap_hybrid_lateral_handoff = GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_AP_HYBRID_LATERAL_HANDOFF);
  tesla_auto_speed_limit = GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_AUTO_SPEED_LIMIT);
  tesla_ch_turn_signal = GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_CH_TURN_SIGNAL);
  tesla_eap_coexist = GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_EAP_COEXIST);
  tesla_stock_ap_active = false;
  tesla_op_owned = false;
  tesla_last_op_tx_ts = 0U;
  tesla_stock_acc_off = false;
  tesla_op_long_standby = false;
  tesla_last_op_long_standby_ts = 0U;

  tesla_stalk_valid = false;
  tesla_stalk_count = 0U;
  tesla_ambient_template_valid = false;
  tesla_ambient_tx_valid = false;
  tesla_ambient_template_ts = 0U;
  tesla_ambient_tx_ts = 0U;
  tesla_ambient_session_ts = 0U;
  tesla_ambient_session_count = 0U;
  tesla_stock_aeb = false;
  tesla_stock_steering_control = false;
  tesla_stock_steering_control_prev = false;
  tesla_stock_longitudinal_active = false;
  tesla_ap_stock_lateral_active = false;
  tesla_speed_button_rx_template_valid = false;
  tesla_speed_button_rx_timestamp = 0U;
  tesla_speed_button_last_tx_valid = false;
  tesla_speed_button_last_tx_timestamp = 0U;
  for (uint8_t i = 0U; i < 8U; i++) {
    tesla_speed_button_rx_template[i] = 0U;
  }
  // we need to assume Autopark/Summon on startup since DI_state is a low freq msg.
  // this is so that we don't fault if starting while these systems are active
  tesla_summon = true;
  tesla_summon_prev = false;
  tesla_autopark = false;

  // keep the registered dynamic rules (uploaded before entering SAFETY_TESLA), reset only their rate limits
  for (uint8_t i = 0U; i < tesla_dynamic_tx_msgs_len; i++) {
    tesla_dynamic_tx_msgs[i].has_tx = false;
    tesla_dynamic_tx_msgs[i].last_tx_ts = 0U;
  }

  static RxCheck tesla_model3_y_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
  };

  static RxCheck tesla_model3_y_vehicle_bus_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
    TESLA_VEHICLE_BUS_ADDR_CHECK
  };

  static RxCheck tesla_model3_y_speed_button_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
    TESLA_SPEED_BUTTON_RX_CHECK
  };

  static RxCheck tesla_model3_y_vehicle_bus_speed_button_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
    TESLA_VEHICLE_BUS_ADDR_CHECK
    TESLA_SPEED_BUTTON_RX_CHECK
  };

  safety_config ret;
  if (tesla_longitudinal) {
    SET_TX_MSGS(TESLA_M3_Y_LONG_TX_MSGS, ret);
  } else {
    SET_TX_MSGS(TESLA_M3_Y_TX_MSGS, ret);
  }

  if (tesla_has_vehicle_bus && tesla_auto_speed_limit) {
    SET_RX_CHECKS(tesla_model3_y_vehicle_bus_speed_button_rx_checks, ret);
  } else if (tesla_auto_speed_limit) {
    SET_RX_CHECKS(tesla_model3_y_speed_button_rx_checks, ret);
  } else if (tesla_has_vehicle_bus) {
    SET_RX_CHECKS(tesla_model3_y_vehicle_bus_rx_checks, ret);
  } else {
    SET_RX_CHECKS(tesla_model3_y_rx_checks, ret);
  }
  return ret;
}

const safety_hooks tesla_hooks = {
  .init = tesla_init,
  .rx = tesla_rx_hook,
  .rx_observer = tesla_ambient_rx_observer,
  .tx = tesla_tx_hook,
  .fwd = tesla_fwd_hook,
  .get_counter = tesla_get_counter,
  .get_checksum = tesla_get_checksum,
  .compute_checksum = tesla_compute_checksum,
  .get_quality_flag_valid = tesla_get_quality_flag_valid,
};

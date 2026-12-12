#ifndef SAFETY_MODES_TESLA_H
#define SAFETY_MODES_TESLA_H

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

#define TESLA_STEERING_DISENGAGE_TORQUE 500 // cNm

#define TESLA_SPEED_BUTTON_TEMPLATE_TIMEOUT_US 1500000U  // max age of the idle frame an injected tick is built from
#define TESLA_SPEED_BUTTON_TX_INTERVAL_US 250000U        // min interval between injected ticks

// Scheme A atomic bus ownership (active only when safety_setup.tesla_eap_coexist is enabled).
// Default is STOCK_OWNED (passthrough). If OP stops transmitting 0x488/0x2b9 for > 60ms,
// panda automatically returns to stock passthrough.
static const uint32_t TESLA_OP_OWN_TIMEOUT_US = 60000U;
static const uint32_t TESLA_OP_LONG_STANDBY_TIMEOUT_US = 100000U;
static const int TESLA_MAX_STEER_ANGLE = 3600;  // 360 deg (1/10 deg units), EPAS faults above this

static bool tesla_stock_in_control(void) {
  return safety.tesla_summon || safety.tesla_stock_steering_control || safety.tesla_stock_ap_active;
}

static bool tesla_is_op_owned(void) {
  if (tesla_stock_in_control() || !safety.tesla_op_owned) {
    return false;
  }
  return safety_get_ts_elapsed(safety_ts, safety.tesla_last_op_tx_ts) <= TESLA_OP_OWN_TIMEOUT_US;
}

static bool tesla_is_op_long_standby(void) {
  if (tesla_stock_in_control() || safety.tesla_stock_aeb || !safety.tesla_stock_acc_off || !safety.tesla_op_long_standby) {
    return false;
  }
  return safety_get_ts_elapsed(safety_ts, safety.tesla_last_op_long_standby_ts) <= TESLA_OP_LONG_STANDBY_TIMEOUT_US;
}

static void tesla_release_to_stock(void) {
  safety.tesla_op_owned = false;
  safety.tesla_op_long_standby = false;
  safety.controls_allowed = false;
  safety.m_mads_state.controls_requested_lateral = false;
  mads_exit_controls(MADS_DISENGAGE_REASON_STEERING_DISENGAGE);
}

static uint8_t tesla_get_counter(const CANPacket_t *msg) {
  // default: 0x257, 0x145, 0x286, 0x311
  // Signal: DI_speedCounter, ESP_statusCounter, DI_locStatusCounter, UI_warningCounter
  uint8_t cnt = msg->data[1] & 0x0FU;
  if (msg->addr == 0x2b9U) {
    // Signal: DAS_controlCounter
    cnt = msg->data[6] >> 5;
  }
  if (msg->addr == 0x488U) {
    // Signal: DAS_steeringControlCounter
    cnt = msg->data[2] & 0x0FU;
  }
  if (msg->addr == 0x155U) {
    // Signal: ESP_wheelRotationCounter
    cnt = msg->data[6] >> 4;
  }
  if (msg->addr == 0x370U) {
    // Signal: EPAS3S_sysStatusCounter
    cnt = msg->data[6] & 0x0FU;
  }
  return cnt;
}

static uint32_t tesla_get_checksum_byte(const uint32_t addr) {
  // default: 0x257, 0x145, 0x286, 0x311
  // Signal: DI_speedChecksum, ESP_statusChecksum, DI_locStatusChecksum, UI_warningChecksum
  uint32_t checksum_byte = 0U;
  if ((addr == 0x370U) || (addr == 0x2b9U) || (addr == 0x155U)) {
    // Signal: EPAS3S_sysStatusChecksum, DAS_controlChecksum, ESP_wheelRotationChecksum
    checksum_byte = 7U;
  }
  if (addr == 0x488U) {
    // Signal: DAS_steeringControlChecksum
    checksum_byte = 3U;
  }
  return checksum_byte;
}

static uint32_t tesla_get_checksum(const CANPacket_t *msg) {
  return msg->data[tesla_get_checksum_byte(msg->addr)];
}

static uint32_t tesla_compute_checksum(const CANPacket_t *msg) {
  uint32_t checksum_byte = tesla_get_checksum_byte(msg->addr);
  uint8_t chksum = (uint8_t)((msg->addr & 0xFFU) + ((msg->addr >> 8) & 0xFFU));
  uint32_t len = GET_LEN(msg);
  for (uint32_t i = 0U; i < len; i++) {
    if (i != checksum_byte) {
      chksum += msg->data[i];
    }
  }
  return chksum;
}

static bool tesla_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == 0x155U) {
    valid = GET_BIT(msg, 40U);  // ESP_wheelSpeedsQF
  }
  if (msg->addr == 0x145U) {
    uint8_t user_brake_status = (msg->data[3] >> 5) & 0x03U;
    valid = (user_brake_status != 0U) && (user_brake_status != 3U);  // ESP_driverBrakeApply=NotInit_orOff, Faulty_SNA
  }
  return valid;
}

static int tesla_get_steer_ctrl_type(const int ctrl_type) {
  int steer_ctrl_type = ctrl_type;
  if (safety_setup.tesla_fsd_14) {
    if (ctrl_type == 1) {
      steer_ctrl_type = 2;
    } else {
      steer_ctrl_type = 1;
    }
  }
  return steer_ctrl_type;
}

static void tesla_latch_rising_edge(bool now, bool *prev, bool *latched, bool engaged) {
  if (now && !*prev && !engaged) {
    *latched = true;
  }
  if (!now) {
    *latched = false;
  }
  *prev = now;
}

static void tesla_rx_hook(const CANPacket_t *msg) {
  // Steering angle: (0.1 * val) - 819.2 in deg.
  if (msg_matches(msg, 0x370U, 0U)) {
    // Store it 1/10 deg to match steering request
    const int angle_meas_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x3FFFU, 8192);
    update_sample(&safety.angle_meas, angle_meas_new);
    if (safety_setup.tesla_eap_coexist && !tesla_is_op_owned()) {
      // Scheme A: OP stops sending idle 0x488 while STOCK_OWNED; keep desired_angle_last synced
      // to live measured angle so re-engaging OP after turning the wheel never rate-faults.
      safety.desired_angle_last = safety_clamp_int(angle_meas_new, -TESLA_MAX_STEER_ANGLE, TESLA_MAX_STEER_ANGLE);
    }

    const uint8_t hands_on_level = msg->data[4] >> 6;  // EPAS3S_handsOnLevel
    const int torsion_bar_torque = from_offset(GET_BYTES_BE(msg, 2, 2) & 0x0FFFU, 2050);  // EPAS3S_torsionBarTorque in 0.01 Nm
    const uint8_t eac_status = msg->data[6] >> 5;  // EPAS3S_eacStatus
    const uint8_t eac_error_code = msg->data[2] >> 4;  // EPAS3S_eacErrorCode

    // Disengage on user override, or if high angle rate fault from user overriding extremely quickly
    safety.steering_disengage = (hands_on_level >= 3U) ||
                                safety_max_limit_check(torsion_bar_torque, TESLA_STEERING_DISENGAGE_TORQUE, -TESLA_STEERING_DISENGAGE_TORQUE) ||
                                ((eac_status == 0U) && (eac_error_code == 9U));
  }

  if (msg_matches(msg, 0x3DFU, 1U)) {
    if (safety_setup.tesla_mads_screen_button_fingers != 0U) {
      safety.mads_button_press = (msg->data[3] == safety_setup.tesla_mads_screen_button_fingers) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    }
  }

  // Vehicle speed (DI_speed)
  if (msg_matches(msg, 0x257U, 0U)) {
    // Vehicle speed: ((val * 0.08) - 40) / MS_TO_KPH
    uint32_t raw_speed = GET_BYTES_LE(msg, 1, 2) >> 4;
    float speed = (((float)raw_speed * 0.08f) - 40.f) * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);

    // Signal: DI_accelPedalPressed
    safety.gas_pressed = GET_BIT(msg, 34U);
  }

  // 2nd vehicle speed (ESP_B)
  if (msg_matches(msg, 0x155U, 0U)) {
    // Disable controls if speeds from DI (Drive Inverter) and ESP ECUs are too far apart.
    uint32_t raw_esp_speed = (GET_BYTES_LE(msg, 5, 2) >> 2) & 0x3FFU;
    float esp_speed = (float)raw_esp_speed * 0.5f * KPH_TO_MS;
    speed_mismatch_check(esp_speed);
  }

  // Brake pressed
  if (msg_matches(msg, 0x145U, 0U)) {
    safety.brake_pressed = ((msg->data[3] >> 5) & 0x03U) == 2U;
  }

  // Cruise and Summon state
  if (msg_matches(msg, 0x286U, 0U)) {
    // Summon state
    uint8_t autopark_state = (msg->data[3] >> 1) & 0x0FU;  // DI_autoparkState (used by Summon, not actually used by autopark)
    bool tesla_summon_now = (autopark_state == 3U) ||  // ACTIVE
                            (autopark_state == 4U) ||  // COMPLETE
                            (autopark_state == 9U);    // SELFPARK_STARTED

    tesla_latch_rising_edge(tesla_summon_now, &safety.tesla_summon_prev, &safety.tesla_summon, safety.cruise_engaged_prev);
    if (safety_setup.tesla_eap_coexist && safety.tesla_summon) {
      tesla_release_to_stock();
    }

    // Cruise state
    uint8_t cruise_state = (msg->data[1] >> 4) & 0x07U;
    bool cruise_engaged = (cruise_state == 2U) ||  // ENABLED
                          (cruise_state == 3U) ||  // STANDSTILL
                          (cruise_state == 4U) ||  // OVERRIDE
                          (cruise_state == 6U) ||  // PRE_FAULT
                          (cruise_state == 7U);    // PRE_CANCEL
    cruise_engaged = cruise_engaged && (safety_setup.tesla_eap_coexist ? !tesla_stock_in_control() : !safety.tesla_summon);

    pcm_cruise_check(cruise_engaged);
  }

  if (msg_matches(msg, 0x155U, 0U)) {
    safety.vehicle_moving = !GET_BIT(msg, 41U);  // ESP_vehicleStandstillSts
  }

  // DAS_control
  if (msg_matches(msg, 0x2b9U, 2U)) {
    // "AEB_ACTIVE"
    safety.tesla_stock_aeb = (msg->data[2] & 0x03U) == 1U;
    if (safety_setup.tesla_eap_coexist) {
      safety.tesla_stock_acc_off = ((msg->data[1] >> 4) & 0x0FU) == 0U;
      if (!safety.tesla_stock_acc_off || safety.tesla_stock_aeb) {
        safety.tesla_op_long_standby = false;
      }
    }
  }

  // DAS_steeringControl
  if (msg_matches(msg, 0x488U, 2U)) {
    uint8_t steering_control_type = msg->data[2] >> 5;  // DAS_steeringControlType
    bool tesla_stock_steering_control_now = steering_control_type != 0U;  // not "NONE"

    if (safety_setup.tesla_eap_coexist) {
      // Scheme A: any non-NONE stock steering request (Autopark / Summon / EAP / FSD) immediately yields bus to stock.
      safety.tesla_stock_steering_control = tesla_stock_steering_control_now;
      if (safety.tesla_stock_steering_control) {
        tesla_release_to_stock();
      }
    } else {
      tesla_latch_rising_edge(tesla_stock_steering_control_now, &safety.tesla_stock_steering_control_prev, &safety.tesla_stock_steering_control, safety.controls_allowed || safety.controls_allowed_lateral);
    }
  }
}

// sunnypilot: optional RX observer outside rx_checks so missing or sparse traffic never disengages controls
static void tesla_rx_observer(const CANPacket_t *msg) {
  if (safety_setup.tesla_eap_coexist && msg_matches(msg, 0x39bU, 2U)) {
    uint8_t ap_state = msg->data[0] & 0x0FU;  // DAS_autopilotState
    safety.tesla_stock_ap_active = (ap_state == 3U) ||  // ACTIVE_NOMINAL
                                   (ap_state == 4U) ||  // ACTIVE_RESTRICTED
                                   (ap_state == 5U) ||  // ACTIVE_NAV (EAP NOA)
                                   (ap_state == 6U) ||  // ACTIVE_FSD
                                   (ap_state == 8U);    // ABORTING
    if (safety.tesla_stock_ap_active) {
      tesla_release_to_stock();
    }
  }
  if (safety_setup.tesla_auto_speed_limit && msg_matches(msg, 0x3C2U, 1U, 8U)) {
    if (((msg->data[0] & 0x03U) == 1U) && ((msg->data[3] & 0x3FU) == 0U)) {
      for (int i = 0; i < 8; i++) {
        safety.tesla_speed_button_rx_template[i] = msg->data[i];
      }
      // safety_ts, not the timer: both safety copies must store the same timestamp
      safety.tesla_speed_button_rx_timestamp = safety_ts;
      safety.tesla_speed_button_rx_template_valid = true;
    }
  }
}

static bool tesla_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits TESLA_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10.f,
    .frequency = 50U,
  };

  // NOTE: based off TESLA_MODEL_Y to match openpilot
  const AngleSteeringParams TESLA_STEERING_PARAMS = {
    .slip_factor = -0.000580374383851451f,  // calc_slip_factor(VM)
    .steer_ratio = 12.f,
    .wheelbase = 2.89f,
  };

  const LongitudinalLimits TESLA_LONG_LIMITS = {
    .max_accel = 425,       // 2 m/s^2
    .min_accel = 288,       // -3.48 m/s^2
    .inactive_accel = 375,  // 0. m/s^2
  };

  bool tx = true;
  bool violation = false;

  // Don't send any messages when stock Autopark / Summon (or EAP/LKAS in coexist mode) is active
  if (safety_setup.tesla_eap_coexist ? tesla_stock_in_control() : safety.tesla_summon) {
    violation = true;
  }

  // Steering control: (0.1 * val) - 1638.35 in deg.
  if (msg->addr == 0x488U) {
    // We use 1/10 deg as a unit here
    int desired_angle = from_offset(GET_BYTES_BE(msg, 0, 2) & 0x7FFFU, 16384);
    uint8_t steer_control_type = msg->data[2] >> 5;  // DAS_steeringControlType
    const int angle_ctrl_type = tesla_get_steer_ctrl_type(1);
    bool steer_control_enabled = steer_control_type == (uint8_t)angle_ctrl_type;  // ANGLE_CONTROL

    if (steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, TESLA_STEERING_LIMITS, TESLA_STEERING_PARAMS)) {
      violation = true;
    }

    bool valid_steer_control_type = steer_control_type == 0U ||  // NONE
                                    steer_control_type == (uint8_t)angle_ctrl_type;    // ANGLE_CONTROL
    if (!valid_steer_control_type) {
      violation = true;
    }

    if (safety.tesla_stock_steering_control) {
      // Don't allow any steering commands when stock LKAS is active
      violation = true;
    }

    if (safety_setup.tesla_eap_coexist && !violation) {
      if (steer_control_enabled || (tesla_is_op_owned() && safety.controls_allowed)) {
        safety.tesla_op_owned = true;
        safety.tesla_last_op_tx_ts = safety_ts;
      } else {
        safety.tesla_op_owned = false;
      }
    }
  }

  // APS_eacMonitor: in coexist mode, only transmit while OP owns the bus (prevents dual-source collision)
  if (safety_setup.tesla_eap_coexist && (msg->addr == 0x27dU)) {
    if (!tesla_is_op_owned()) {
      violation = true;
    }
  }

  // DAS_control: longitudinal control message
  if (msg->addr == 0x2b9U) {
    // No AEB events may be sent by openpilot
    uint8_t aeb_event = msg->data[2] & 0x03U;
    if (aeb_event != 0U) {
      violation = true;
    }

    // Don't send long/cancel messages when the stock AEB system is active
    if (safety.tesla_stock_aeb) {
      violation = true;
    }

    uint32_t raw_accel_max = (GET_BYTES_LE(msg, 5, 2) >> 4) & 0x1FFU;
    uint32_t raw_accel_min = (GET_BYTES_LE(msg, 4, 2) >> 3) & 0x1FFU;
    uint8_t acc_state = msg->data[1] >> 4;
    const uint32_t inactive_accel = (uint32_t)TESLA_LONG_LIMITS.inactive_accel;

    if (safety_setup.tesla_longitudinal) {
      // Prevent both acceleration from being negative, as this could cause the car to reverse after coming to standstill
      if ((raw_accel_max < inactive_accel) && (raw_accel_min < inactive_accel)) {
        violation = true;
      }

      // Don't allow any acceleration limits above the safety limits
      const bool max_accel_violation = longitudinal_accel_checks((int)raw_accel_max, TESLA_LONG_LIMITS);
      const bool min_accel_violation = longitudinal_accel_checks((int)raw_accel_min, TESLA_LONG_LIMITS);
      violation = violation || max_accel_violation || min_accel_violation;

      if (safety_setup.tesla_eap_coexist) {
        const bool zero_actuation = (raw_accel_min == inactive_accel) && (raw_accel_max == inactive_accel);
        const bool low_speed_standby_ok = (acc_state == 4U) && zero_actuation && safety.tesla_stock_acc_off && !safety.controls_allowed;

        if ((acc_state != 13U) && !tesla_is_op_owned() && !safety.controls_allowed && !low_speed_standby_ok) {
          violation = true;
        }

        if (!violation && low_speed_standby_ok) {
          safety.tesla_op_long_standby = true;
          safety.tesla_last_op_long_standby_ts = safety_ts;
        } else if (!violation && (acc_state != 13U) && safety.controls_allowed) {
          safety.tesla_op_owned = true;
          safety.tesla_op_long_standby = false;
          safety.tesla_last_op_tx_ts = safety_ts;
        }
      }
    } else {
      // Can only send cancel longitudinal messages when not controlling longitudinal
      if (acc_state != 13U) {  // ACC_CANCEL_GENERIC_SILENT
        violation = true;
      }

      // No actuation is allowed when not controlling longitudinal
      if ((raw_accel_max != inactive_accel) || (raw_accel_min != inactive_accel)) {
        violation = true;
      }
    }
  }

  // sunnypilot: VCLEFT_switchStatus, one right scroll wheel tick for the auto speed limit
  if (msg->addr == 0x3C2U) {
    const uint8_t right_scroll_ticks = msg->data[3] & 0x3FU;  // VCLEFT_swcRightScrollTicks
    const bool valid_tick = (right_scroll_ticks == 1U) || (right_scroll_ticks == 0x3FU);  // +1 or -1

    // everything but the tick matches the latest idle frame from the car
    bool matches_template = (msg->data[3] & 0xC0U) == (safety.tesla_speed_button_rx_template[3] & 0xC0U);
    for (int i = 0; i < 8; i++) {
      if ((i != 3) && (msg->data[i] != safety.tesla_speed_button_rx_template[i])) {
        matches_template = false;
      }
    }

    const bool template_fresh = safety.tesla_speed_button_rx_template_valid &&
                                (safety_get_ts_elapsed(safety_ts, safety.tesla_speed_button_rx_timestamp) <= TESLA_SPEED_BUTTON_TEMPLATE_TIMEOUT_US);
    const bool rate_allowed = !safety.tesla_speed_button_last_tx_valid ||
                              (safety_get_ts_elapsed(safety_ts, safety.tesla_speed_button_last_tx_timestamp) >= TESLA_SPEED_BUTTON_TX_INTERVAL_US);
    const bool enabled = safety_setup.tesla_has_vehicle_bus && safety_setup.tesla_auto_speed_limit &&
                         safety_setup.tesla_longitudinal && safety.controls_allowed;

    if ((msg->bus != 1U) || (GET_LEN(msg) != 8U) || !valid_tick || !matches_template || !template_fresh || !rate_allowed || !enabled) {
      violation = true;
    } else if (!violation) {
      safety.tesla_speed_button_last_tx_valid = true;
      safety.tesla_speed_button_last_tx_timestamp = safety_ts;
    } else {
    }
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static bool tesla_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == 2) {
    if (safety_setup.tesla_eap_coexist) {
      if (tesla_is_op_owned()) {
        if ((addr == 0x27d) || (addr == 0x488)) {
          block_msg = true;
        }
        if (safety_setup.tesla_longitudinal && (addr == 0x2b9) && !safety.tesla_stock_aeb) {
          block_msg = true;
        }
      } else if (safety_setup.tesla_longitudinal && (addr == 0x2b9) && tesla_is_op_long_standby()) {
        block_msg = true;
      }
    } else if (!safety.tesla_summon) {
      // APS_eacMonitor
      if (addr == 0x27d) {
        block_msg = true;
      }

      // DAS_steeringControl
      if ((addr == 0x488) && !safety.tesla_stock_steering_control) {
        block_msg = true;
      }

      // DAS_control
      if (safety_setup.tesla_longitudinal && (addr == 0x2b9) && !safety.tesla_stock_aeb) {
        block_msg = true;
      }
    }
  }

  return block_msg;
}

static safety_config tesla_init(uint16_t param) {
  static const CanMsg TESLA_M3_Y_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},   // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = false},                                   // DAS_control (for cancel)
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},   // APS_eacMonitor
  };

  static const CanMsg TESLA_M3_Y_LONG_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_control
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},  // APS_eacMonitor
  };

  // sunnypilot: TESLA_M3_Y_LONG_TX_MSGS plus the right scroll wheel ticks of the auto speed limit
  static const CanMsg TESLA_M3_Y_LONG_AUTO_SPEED_LIMIT_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},   // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = true, .disable_static_blocking = true},   // DAS_control
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},   // APS_eacMonitor
    {0x3C2, 1, 8, .check_relay = false, .disable_static_blocking = true},  // VCLEFT_switchStatus
  };

  const uint16_t TESLA_FLAG_FSD_14 = 2;
  safety_setup.tesla_fsd_14 = GET_FLAG(param, TESLA_FLAG_FSD_14);

  SAFETY_UNUSED(param);
#ifdef ALLOW_DEBUG
  const uint16_t TESLA_FLAG_LONGITUDINAL_CONTROL = 1;
  safety_setup.tesla_longitudinal = GET_FLAG(param, TESLA_FLAG_LONGITUDINAL_CONTROL);
#endif

  const uint16_t TESLA_PARAM_SP_VEHICLE_BUS = 1;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_3_FINGER = 2;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_4_FINGER = 4;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_5_FINGER = 8;
  const uint16_t TESLA_PARAM_SP_AUTO_SPEED_LIMIT = 16;
  const uint16_t TESLA_PARAM_SP_EAP_COEXIST = 32;

  safety_setup.tesla_has_vehicle_bus = GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_VEHICLE_BUS);
  safety_setup.tesla_auto_speed_limit = safety_setup.tesla_longitudinal && safety_setup.tesla_has_vehicle_bus &&
                                        GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_AUTO_SPEED_LIMIT);
  safety_setup.tesla_eap_coexist = GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_EAP_COEXIST);
  safety.tesla_stock_ap_active = false;
  safety.tesla_op_owned = false;
  safety.tesla_last_op_tx_ts = 0U;
  safety.tesla_stock_acc_off = false;
  safety.tesla_op_long_standby = false;
  safety.tesla_last_op_long_standby_ts = 0U;
  safety.tesla_speed_button_rx_template_valid = false;
  safety.tesla_speed_button_rx_timestamp = 0U;
  safety.tesla_speed_button_last_tx_valid = false;
  safety.tesla_speed_button_last_tx_timestamp = 0U;
  for (int i = 0; i < 8; i++) {
    safety.tesla_speed_button_rx_template[i] = 0U;
  }

  if (GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_3_FINGER)) {
    safety_setup.tesla_mads_screen_button_fingers = 3U;
  } else if (GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_4_FINGER)) {
    safety_setup.tesla_mads_screen_button_fingers = 4U;
  } else if (GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_5_FINGER)) {
    safety_setup.tesla_mads_screen_button_fingers = 5U;
  } else {
    safety_setup.tesla_mads_screen_button_fingers = 0U;
  }
  // we need to assume Autopark/Summon on startup since DI_state is a low freq msg.
  // this is so that we don't fault if starting while these systems are active
  safety.tesla_summon = true;

  static const RxCheck tesla_model3_y_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
  };

  static const RxCheck tesla_model3_y_vehicle_bus_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
    TESLA_VEHICLE_BUS_ADDR_CHECK
  };

  safety_config ret;
  if (safety_setup.tesla_longitudinal && safety_setup.tesla_auto_speed_limit) {
    SET_TX_MSGS(TESLA_M3_Y_LONG_AUTO_SPEED_LIMIT_TX_MSGS, ret);
  } else if (safety_setup.tesla_longitudinal) {
    SET_TX_MSGS(TESLA_M3_Y_LONG_TX_MSGS, ret);
  } else {
    SET_TX_MSGS(TESLA_M3_Y_TX_MSGS, ret);
  }

  if (safety_setup.tesla_has_vehicle_bus) {
    SET_RX_CHECKS(tesla_model3_y_vehicle_bus_rx_checks, ret);
  } else {
    SET_RX_CHECKS(tesla_model3_y_rx_checks, ret);
  }
  return ret;
}

static const safety_hooks tesla_hooks = {
  .init = tesla_init,
  .rx = tesla_rx_hook,
  .rx_observer = tesla_rx_observer,
  .tx = tesla_tx_hook,
  .fwd = tesla_fwd_hook,
  .get_counter = tesla_get_counter,
  .get_checksum = tesla_get_checksum,
  .compute_checksum = tesla_compute_checksum,
  .get_quality_flag_valid = tesla_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_TESLA_H

import json
import os
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CarControllerParams, get_party_dbc
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController
from opendbc.sunnypilot.car.tesla.dynamic_acc_debug import log_dynamic_acc
from opendbc.sunnypilot.car.tesla.speed_limit_controller import TeslaSpeedLimitController
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

GearShifter = structs.CarState.GearShifter
TESLA_CONTROL_CONFIG = "/data/tesla_custom_config.json"

SP_TAKEOVER_RAMP_FRAMES = 100
SP_TAKEOVER_ACCEL_RATE_UP = 0.6
SP_TAKEOVER_ACCEL_RATE_DOWN = 1.5


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% difference in max angle (from curvature factor)
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    self.coop_steer = CoopSteeringCarController()
    self.speed_limit_controller = TeslaSpeedLimitController(CP_SP)
    self.apply_angle_last = 0
    self.lat_active = False
    self.steering_angle_sent = 0.0
    self.accel_sent = 0.0
    self.packer = CANPacker(get_party_dbc(CP))
    self.tesla_can = TeslaCAN(CP, self.packer)

    # Track longitudinal source transitions independently of the 25 Hz TX phase.
    self.prev_stock_longitudinal = False
    self.prev_stock_lateral = False
    self.leaving_stock_pending = False
    self.long_control_counter = None
    self.last_long_control_frame = -4
    self.dynamic_acc_debug_followup_frames = 0
    self.sp_takeover_accel = 0.0
    self.sp_takeover_ramp_frames = 0
    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

    # Scheme A atomic bus ownership tracking (gated behind TeslaFlagsSP.EAP_COEXIST)
    self.coexist = bool(CP_SP.flags & TeslaFlagsSP.EAP_COEXIST.value)
    self.op_owned_prev = False
    self.long_standby_prev = False
    self.steer_cntr = 0
    self.eac_cntr = 0
    self.long_cntr = 0
    self.last_steer_frame = -2
    self.last_eac_frame = -10
    self.last_long_frame = -4
    self._control_config_revision = None
    self._control_config_seen = False
    self._lat_only_mode = False
    self._blinker_pause_enabled = True
    self._blinker_lat_paused = False

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    if getattr(CS, "stock_parking", False):
      self.op_owned_prev = False
      self.long_standby_prev = False
      return self._yield_to_stock_parking(actuators, CS)
    if self.coexist:
      return self._update_coexist(CC, CC_SP, CS, now_nanos)
    can_sends = []
    speed_limit_sends = self.speed_limit_controller.update(CC, CS, now_nanos)
    can_sends.extend(speed_limit_sends)
    if speed_limit_sends:
      log_dynamic_acc(
        "carcontroller", "auto_speed_limit_tick", frame=self.frame,
        target_speed=float(CS.tesla_speed_limit_target),
        current_set_speed=float(CS.out.cruiseState.speedCluster),
        target_display_speed=self.speed_limit_controller.target_display,
        current_display_speed=self.speed_limit_controller.current_display,
        remaining_steps=self.speed_limit_controller.remaining_steps,
        data=speed_limit_sends[0].dat.hex(),
      )

    # Wait until the override condition clears before steering
    # Canceling is done on rising edge of CS.out.steeringDisengage and is handled generically with CC.cruiseControl.cancel
    lat_requested = CC.latActive and not CS.out.steeringDisengage and not CS.out.accFaulted
    if not lat_requested:
      self.lat_active = False
    stock_lateral = bool(getattr(CS, "tesla_stock_lateral_active", False))
    entering_stock_lateral = stock_lateral and not self.prev_stock_lateral
    leaving_stock_lateral = not stock_lateral and self.prev_stock_lateral

    if entering_stock_lateral:
      self.steering_angle_sent = CS.out.steeringAngleDeg
      lateral_handoff_msg = self.tesla_can.create_stock_lateral_handoff(CS.out.steeringAngleDeg)
      can_sends.append(lateral_handoff_msg)
      self._log_lateral_transition("entering_stock_lateral", CC, CS, handoff_msg=lateral_handoff_msg)
    elif leaving_stock_lateral:
      self.apply_angle_last = CS.out.steeringAngleDeg
      self.coop_steer.reset_override_state(self.apply_angle_last)
      self._log_lateral_transition("leaving_stock_lateral", CC, CS)

    if self.frame % 2 == 0 and not stock_lateral:
      # Tesla angle signals are filtered - block engagement on high rate to avoid commanding a lagging value on entry.
      self.lat_active = lat_requested and (self.lat_active or abs(CS.out.steeringRateDeg) < 40.0)
      lat_active = self.lat_active
      # Angular rate limit based on speed
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                          lat_active, CarControllerParams, self.VM)

      steering_command = self.coop_steer.update(self.apply_angle_last, lat_active, self.CP_SP, CS, self.VM)
      self.steering_angle_sent = steering_command.steeringAngleDeg
      can_sends.append(self.tesla_can.create_steering_control(*steering_command))

    if stock_lateral:
      self.steering_angle_sent = CS.out.steeringAngleDeg

    if self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      entering_stock = CS.tesla_stock_longitudinal_active and not self.prev_stock_longitudinal
      leaving_stock = not CS.tesla_stock_longitudinal_active and self.prev_stock_longitudinal
      if entering_stock:
        self.accel_sent = 0.0  # No SP acceleration is transmitted while OEM owns longitudinal.
        # Safety consumes the marker as an internal handoff request; it is never
        # transmitted onto the vehicle bus.
        handoff_msg = self.tesla_can.create_stock_longitudinal_handoff(CS.das_control)
        can_sends.append(handoff_msg)
        self.dynamic_acc_debug_followup_frames = 100
        self._log_longitudinal_transition("entering_stock", CC, CS, handoff_msg=handoff_msg)
        self.leaving_stock_pending = False
        self.sp_takeover_ramp_frames = 0
      elif leaving_stock:
        self.leaving_stock_pending = True
        self.sp_takeover_accel = self._stock_takeover_accel(CS)
        self.sp_takeover_ramp_frames = SP_TAKEOVER_RAMP_FRAMES
        self.dynamic_acc_debug_followup_frames = 100
        self._log_longitudinal_transition("leaving_stock", CC, CS)

      long_control_due = (self.frame - self.last_long_control_frame) >= 4
      if long_control_due or self.leaving_stock_pending:
        # SP mode sends OP's own DAS_control. Stock mode lets panda forward the OEM DAS_control.
        if not CS.tesla_stock_longitudinal_active:
          long_active = CC.longActive and not CS.out.accFaulted
          cancel = CC.cruiseControl.cancel or CS.out.accFaulted
          state, accel = self._longitudinal_state_accel(
            self.leaving_stock_pending, self._cruise_enabled(CS), long_active,
            cancel, self._limited_sp_takeover_accel(long_active, actuators.accel),
          )
          cntr = self._next_long_control_counter(CS.das_control["DAS_controlCounter"], self.leaving_stock_pending)
          long_msg = self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, long_active, CS.cruise_override)
          can_sends.append(long_msg)
          self.accel_sent = accel
          if self.leaving_stock_pending or self.dynamic_acc_debug_followup_frames > 0:
            self._log_longitudinal_transition("sp_command", CC, CS, state=state, accel=accel, counter=cntr, long_msg=long_msg)
          self.last_long_control_frame = self.frame
          self.leaving_stock_pending = False

      if self.dynamic_acc_debug_followup_frames > 0:
        self.dynamic_acc_debug_followup_frames -= 1

    else:
      # Increment counter so cancel is prioritized even without openpilot longitudinal
      if CC.cruiseControl.cancel:
        cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False, True))
        self.accel_sent = 0.0

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.steering_angle_sent
    new_actuators.accel = self.accel_sent

    self.prev_stock_longitudinal = CS.tesla_stock_longitudinal_active
    self.prev_stock_lateral = stock_lateral
    self.frame += 1
    return new_actuators, can_sends

  def _yield_to_stock_parking(self, actuators, CS):
    # Autopark/Summon: panda forwards the OEM 0x488/0x27D/0x2B9 and blocks ours, so send nothing.
    # Track the wheel and OEM counter so control resumes without an angle jump or counter clash.
    self.lat_active = False
    self.apply_angle_last = CS.out.steeringAngleDeg
    self.coop_steer.reset_override_state(self.apply_angle_last)
    self.steering_angle_sent = CS.out.steeringAngleDeg
    self.accel_sent = 0.0
    self.long_control_counter = None
    self.frame += 1
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.steering_angle_sent
    new_actuators.accel = self.accel_sent
    return new_actuators, []

  def _next_long_control_counter(self, stock_counter, resync=False):
    if self.long_control_counter is None or resync:
      self.long_control_counter = int(stock_counter)
    self.long_control_counter = (self.long_control_counter + 1) % 8
    return self.long_control_counter

  @staticmethod
  def _longitudinal_state_accel(leaving_stock, cruise_enabled, long_active, cancel, requested_accel):
    if cancel:
      state = 13
    elif leaving_stock:
      state = 4 if cruise_enabled else 13
    else:
      state = 4
    accel = float(np.clip(requested_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX)) if long_active and state != 13 else 0.0
    return state, accel

  @staticmethod
  def _cruise_enabled(CS):
    return CS.out.cruiseState.enabled

  @staticmethod
  def _stock_accel_midpoint(CS):
    das = CS.das_control
    return float(np.clip((float(das["DAS_accelMin"]) + float(das["DAS_accelMax"])) / 2.0,
                         CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

  @staticmethod
  def _stock_takeover_accel(CS):
    # The OEM min/max values are an allowed envelope, not the acceleration
    # currently applied to the vehicle. Start at measured acceleration so the
    # source edge does not briefly release or add braking.
    measured_accel = float(CS.out.aEgo)
    if not np.isfinite(measured_accel):
      return CarController._stock_accel_midpoint(CS)
    return float(np.clip(measured_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

  def _limited_sp_takeover_accel(self, long_active, requested_accel):
    requested_accel = float(np.clip(requested_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    if not long_active or self.sp_takeover_ramp_frames <= 0:
      self.sp_takeover_accel = requested_accel
      return requested_accel

    elapsed_frames = min(4, max(1, self.frame - self.last_long_control_frame))
    dt = elapsed_frames * DT_CTRL
    rate = SP_TAKEOVER_ACCEL_RATE_UP if requested_accel > self.sp_takeover_accel else SP_TAKEOVER_ACCEL_RATE_DOWN
    max_delta = rate * dt
    self.sp_takeover_accel = float(np.clip(requested_accel,
                                           self.sp_takeover_accel - max_delta,
                                           self.sp_takeover_accel + max_delta))
    self.sp_takeover_ramp_frames = max(0, self.sp_takeover_ramp_frames - elapsed_frames)
    if abs(self.sp_takeover_accel - requested_accel) < 1e-3:
      self.sp_takeover_ramp_frames = 0
    return self.sp_takeover_accel

  def _log_lateral_transition(self, event, CC, CS, **extra):
    can_payloads = {
      key: value[1].hex() if value is not None else None
      for key, value in extra.items() if key.endswith("_msg")
    }
    log_dynamic_acc(
      "carcontroller", event,
      frame=self.frame,
      stock_lateral_active=bool(getattr(CS, "tesla_stock_lateral_active", False)),
      previous_stock_lateral_active=self.prev_stock_lateral,
      cc_lat_active=CC.latActive,
      sp_steering_angle_request=CC.actuators.steeringAngleDeg,
      steering_angle=CS.out.steeringAngleDeg,
      steering_torque=CS.out.steeringTorque,
      oem_steering_angle_request=(getattr(CS, "das_steering_control", {}) or {}).get("DAS_steeringAngleRequest"),
      oem_steering_control_type=(getattr(CS, "das_steering_control", {}) or {}).get("DAS_steeringControlType"),
      **can_payloads,
    )

  def _log_longitudinal_transition(self, event, CC, CS, **extra):
    das = CS.das_control
    can_payloads = {
      key: value[1].hex() if value is not None else None
      for key, value in extra.items() if key.endswith("_msg")
    }
    values = {key: value for key, value in extra.items() if not key.endswith("_msg")}
    log_dynamic_acc(
      "carcontroller", event,
      frame=self.frame,
      python_stock_active=CS.tesla_stock_longitudinal_active,
      previous_stock_active=self.prev_stock_longitudinal,
      leaving_stock_pending=self.leaving_stock_pending,
      cc_enabled=CC.enabled,
      cc_long_active=CC.longActive,
      cc_cancel=CC.cruiseControl.cancel,
      cruise_enabled=self._cruise_enabled(CS),
      cruise_override=CS.cruise_override,
      ego_speed=CS.out.vEgo,
      requested_accel=CC.actuators.accel,
      sp_takeover_accel=self.sp_takeover_accel,
      sp_takeover_ramp_frames=self.sp_takeover_ramp_frames,
      das_acc_state=das.get("DAS_accState"),
      das_set_speed=das.get("DAS_setSpeed"),
      das_accel_min=das.get("DAS_accelMin"),
      das_accel_max=das.get("DAS_accelMax"),
      das_aeb_event=das.get("DAS_aebEvent"),
      das_counter=das.get("DAS_controlCounter"),
      **values,
      **can_payloads,
    )

  def _read_lat_only_mode(self) -> bool:
    try:
      stat = os.stat(TESLA_CONTROL_CONFIG)
    except FileNotFoundError:
      self._control_config_revision = None
      self._lat_only_mode = self._control_config_seen
      return self._lat_only_mode
    except OSError:
      self._control_config_seen = True
      self._control_config_revision = None
      self._lat_only_mode = True
      return self._lat_only_mode

    self._control_config_seen = True
    revision = (stat.st_ino, stat.st_mtime_ns, stat.st_ctime_ns, stat.st_size)
    if revision != self._control_config_revision:
      try:
        with open(TESLA_CONTROL_CONFIG, "r", encoding="utf-8") as config:
          values = json.load(config)
        mode = values.get("control_mode", 0) if isinstance(values, dict) else None
        self._lat_only_mode = mode not in (0, "0")
        self._control_config_revision = revision
      except (OSError, ValueError):
        self._control_config_revision = None
        self._lat_only_mode = True
    return self._lat_only_mode

  def _update_coexist(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []
    lat_only_mode = self._read_lat_only_mode()
    op_longitudinal = self.CP.openpilotLongitudinalControl and not lat_only_mode

    if self.frame % 100 == 0:
      try:
        with open("/data/tesla_blinker_pause_lat", "r", encoding="utf-8") as _f:
          self._blinker_pause_enabled = _f.read().strip().lower() in ("1", "true", "on", "yes")
      except OSError:
        self._blinker_pause_enabled = True

    _one_blinker = CS.out.leftBlinker != CS.out.rightBlinker
    _v_kph = CS.out.vEgo * 3.6
    if not self._blinker_pause_enabled or not _one_blinker or (not self.op_owned_prev and not self._blinker_lat_paused):
      self._blinker_lat_paused = False
    elif not self._blinker_lat_paused and _v_kph < 15.0:
      self._blinker_lat_paused = True
    elif self._blinker_lat_paused and _v_kph >= 17.0:
      self._blinker_lat_paused = False

    lat_requested = CC.latActive and not CS.out.steeringDisengage and not CS.out.accFaulted and not self._blinker_lat_paused
    if not lat_requested:
      self.lat_active = False
    self.lat_active = lat_requested and (self.lat_active or abs(CS.out.steeringRateDeg) < 40.0)
    lat_active = self.lat_active

    stock_in_control = CS.autopark or CS.out.stockLkas
    if not stock_in_control:
      can_sends.extend(self.speed_limit_controller.update(CC, CS, now_nanos))
    op_want_control = (CC.latActive or (op_longitudinal and CC.longActive) or CC.enabled) and not stock_in_control

    if op_want_control:
      entering_op = not self.op_owned_prev
      if entering_op:
        self.steer_cntr = (CS.stock_steer_counter + 1) % 16
        self.eac_cntr = (CS.stock_eac_counter + 1) % 16
        if not self.long_standby_prev:
          self.long_cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
        self.apply_angle_last = CS.out.steeringAngleDeg
        self.coop_steer.reset_override_state(self.apply_angle_last)
      self.long_standby_prev = False

      if entering_op or (self.frame - self.last_steer_frame >= 2):
        target_angle = CS.out.steeringAngleDeg if entering_op else actuators.steeringAngleDeg
        self.apply_angle_last = apply_steer_angle_limits_vm(target_angle, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                            lat_active, CarControllerParams, self.VM)
        steering_command = self.coop_steer.update(self.apply_angle_last, lat_active, self.CP_SP, CS, self.VM)
        self.steering_angle_sent = steering_command.steeringAngleDeg
        can_sends.append(self.tesla_can.create_steering_control(*steering_command, counter=self.steer_cntr))
        self.steer_cntr = (self.steer_cntr + 1) % 16
        self.last_steer_frame = self.frame

      op_will_own_steer = lat_active or (self.op_owned_prev and CC.enabled)
      if op_will_own_steer and (entering_op or (self.frame - self.last_eac_frame >= 10)):
        can_sends.append(self.tesla_can.create_steering_allowed(self.eac_cntr))
        self.eac_cntr = (self.eac_cntr + 1) % 16
        self.last_eac_frame = self.frame

      if self.CP.openpilotLongitudinalControl:
        if entering_op or (self.frame - self.last_long_frame >= 4):
          if lat_only_mode:
            state = 13 if CC.cruiseControl.cancel or CS.out.cruiseState.enabled else 4
            accel = 0.0
            long_active_cmd = False
          else:
            state = 13 if CC.cruiseControl.cancel or CS.out.accFaulted else 4
            accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX)) if CC.longActive and state != 13 else 0.0
            long_active_cmd = CC.longActive and not CS.out.accFaulted
          can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, self.long_cntr, CS.out.vEgo, long_active_cmd, CS.cruise_override))
          self.accel_sent = accel
          self.long_cntr = (self.long_cntr + 1) % 8
          self.last_long_frame = self.frame
      elif CC.cruiseControl.cancel:
        cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False, True))
        self.accel_sent = 0.0
    else:
      self.apply_angle_last = CS.out.steeringAngleDeg
      self.coop_steer.reset_override_state(self.apply_angle_last)
      self.steering_angle_sent = CS.out.steeringAngleDeg
      self.accel_sent = 0.0
      if self.op_owned_prev and not stock_in_control:
        can_sends.append(self.tesla_can.create_steering_control(self.apply_angle_last, False, counter=self.steer_cntr))
        self.steer_cntr = (self.steer_cntr + 1) % 16
        self.last_steer_frame = self.frame

      sent_long_cancel = False
      if CC.cruiseControl.cancel and not stock_in_control and (self.op_owned_prev or CS.op_cruise_latched or CS.eap_handoff_disengaging):
        sent_long_cancel = True
        if self.op_owned_prev:
          if self.CP.openpilotLongitudinalControl:
            cntr = self.long_cntr
            self.long_cntr = (self.long_cntr + 1) % 8
          else:
            cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
          can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False, True))
          self.last_long_frame = self.frame
        elif self.frame - self.last_long_frame >= 4:
          cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
          can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False, True))
          self.last_long_frame = self.frame
      elif CS.eap_exit_cancel_tacc and not stock_in_control:
        sent_long_cancel = True
        if self.frame - self.last_long_frame >= 4:
          cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
          can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False, True))
          self.last_long_frame = self.frame

      want_long_standby = (
        (not sent_long_cancel) and
        self.CP.openpilotLongitudinalControl and
        (not stock_in_control) and
        (not CS.out.stockAeb) and
        (not CS.eap_handoff_disengaging) and
        (not CS.eap_exit_cancel_tacc) and
        (not CS.op_cruise_latched) and
        (CS.out.gearShifter == GearShifter.drive) and
        CS.stock_acc_off
      )
      if want_long_standby:
        if not self.long_standby_prev:
          self.long_cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
        if (not self.long_standby_prev) or (self.frame - self.last_long_frame >= 4):
          can_sends.append(self.tesla_can.create_longitudinal_command(4, 0.0, self.long_cntr, CS.out.vEgo, False, False))
          self.long_cntr = (self.long_cntr + 1) % 8
          self.last_long_frame = self.frame
      self.long_standby_prev = want_long_standby

    self.op_owned_prev = op_want_control and (
      lat_active or self._blinker_lat_paused or (op_longitudinal and CC.longActive) or (self.op_owned_prev and CC.enabled)
    )

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.steering_angle_sent
    new_actuators.accel = self.accel_sent
    self.frame += 1
    return new_actuators, can_sends

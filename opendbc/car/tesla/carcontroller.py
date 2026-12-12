import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

GearShifter = structs.CarState.GearShifter


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% difference in max angle (from curvature factor)
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    self.coop_steer = CoopSteeringCarController()
    self.apply_angle_last = 0
    self.packer = CANPacker(dbc_names[Bus.party])
    self.tesla_can = TeslaCAN(CP, self.packer)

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

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []

    # Wait until the override condition clears before steering
    # Canceling is done on rising edge of CS.out.steeringDisengage and is handled generically with CC.cruiseControl.cancel
    lat_active = CC.latActive and not CS.out.steeringDisengage

    if self.coexist:
      stock_in_control = CS.summon or CS.out.stockLkas
      op_want_control = (CC.latActive or (self.CP.openpilotLongitudinalControl and CC.longActive) or CC.enabled) and not stock_in_control

      if op_want_control:
        entering_op = not self.op_owned_prev
        if entering_op:
          self.steer_cntr = (CS.stock_steer_counter + 1) % 16
          self.eac_cntr = (CS.stock_eac_counter + 1) % 16
          if not self.long_standby_prev:
            self.long_cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
          self.apply_angle_last = CS.out.steeringAngleDeg
        self.long_standby_prev = False

        if entering_op or (self.frame - self.last_steer_frame >= 2):
          target_angle = CS.out.steeringAngleDeg if entering_op else actuators.steeringAngleDeg
          self.apply_angle_last = apply_steer_angle_limits_vm(target_angle, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                              lat_active, CarControllerParams, self.VM)
          send_angle, send_enabled = self.coop_steer.update(self.apply_angle_last, lat_active, self.CP_SP, CS, self.VM)
          can_sends.append(self.tesla_can.create_steering_control(send_angle, send_enabled, self.steer_cntr))
          self.steer_cntr = (self.steer_cntr + 1) % 16
          self.last_steer_frame = self.frame

        op_will_own_steer = lat_active or (self.op_owned_prev and CC.enabled)
        if op_will_own_steer and (entering_op or (self.frame - self.last_eac_frame >= 10)):
          can_sends.append(self.tesla_can.create_steering_allowed(self.eac_cntr))
          self.eac_cntr = (self.eac_cntr + 1) % 16
          self.last_eac_frame = self.frame

        if self.CP.openpilotLongitudinalControl:
          if entering_op or (self.frame - self.last_long_frame >= 4):
            state = 13 if CC.cruiseControl.cancel else 4
            accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
            can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, self.long_cntr, CS.out.vEgo, CC.longActive, CS.cruise_override))
            self.long_cntr = (self.long_cntr + 1) % 8
            self.last_long_frame = self.frame
        elif CC.cruiseControl.cancel:
          cntr = (int(CS.das_control["DAS_controlCounter"]) + 1) % 8 if CS.das_control else 0
          can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False, True))
      else:
        self.apply_angle_last = CS.out.steeringAngleDeg
        if self.op_owned_prev and not stock_in_control:
          can_sends.append(self.tesla_can.create_steering_control(self.apply_angle_last, False, self.steer_cntr))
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
          self.long_standby_prev = True
        else:
          self.long_standby_prev = False

      self.op_owned_prev = op_want_control
    else:
      if self.frame % 2 == 0:
        # Angular rate limit based on speed
        self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                            lat_active, CarControllerParams, self.VM)

        can_sends.append(self.tesla_can.create_steering_control(*self.coop_steer.update(self.apply_angle_last, lat_active, self.CP_SP, CS, self.VM)))

      if self.frame % 10 == 0:
        can_sends.append(self.tesla_can.create_steering_allowed())

      # Longitudinal control
      if self.CP.openpilotLongitudinalControl:
        if self.frame % 4 == 0:
          state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
          accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
          cntr = (self.frame // 4) % 8
          can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, CC.longActive, CS.cruise_override))

      else:
        # Increment counter so cancel is prioritized even without openpilot longitudinal
        if CC.cruiseControl.cancel:
          cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
          can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False, True))

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.accel = self.coop_steer.coop_apply_angle_sat_last # debug
    new_actuators.curvature = float(self.coop_steer.debug_angle_desired_limited) # debug
    new_actuators.torque = float(self.coop_steer.angle_override) # debug

    self.frame += 1
    return new_actuators, can_sends

import copy
import math
import time
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.tesla.teslacan import get_steer_ctrl_type
from opendbc.car.tesla.values import CANBUS, GEAR_MAP, STEER_DISENGAGE_THRESHOLD, STEER_THRESHOLD, TeslaFlags, get_party_dbc
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

from opendbc.sunnypilot.car.tesla.carstate_ext import CarStateExt

ButtonType = structs.CarState.ButtonEvent.Type
STEERING_KNUCKLE_ARM_LENGTH_M = 0.11

# Scheme A OP/EAP coexistence timings
CRUISE_ENGAGE_DEBOUNCE_S = 0.40
DOUBLE_PULL_WINDOW_S = 0.60
EAP_HANDOFF_COOLDOWN_S = 2.5
EAP_EXIT_TACC_DEBOUNCE_S = 0.12
EAP_EXIT_TACC_MAX_S = 1.0


def blindspot_warning_active(value: int) -> bool:
  return blindspot_warning_level(value) > 0


def blindspot_warning_level(value: int) -> int:
  value = int(value)
  return value if value in (1, 2) else 0


class CarState(CarStateBase, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    self.can_define = CANDefine(get_party_dbc(CP))
    self.VM = VehicleModel(CP)
    self.shifter_values = self.can_define.dv["DI_systemStatus"]["DI_gear"]

    self.summon = False
    self.summon_prev = False
    self.autopark = False
    self.cruise_override = False
    self.cruise_enabled_prev = False

    self.hands_on_level = 0
    self.prev_acc_state = 0
    self.prev_speed_control_state = 0
    self.das_control = None
    self.das_steering_control = None
    self.stock_steer_counter = 0
    self.stock_eac_counter = 0

    # Scheme A coexistence state (gated behind TeslaFlagsSP.EAP_COEXIST)
    self.coexist = bool(CP_SP.flags & TeslaFlagsSP.EAP_COEXIST.value)
    self.op_cruise_latched = False
    self.cruise_debounce_start: float | None = None
    self.stock_eap_latched = False
    self.stock_eap_was_eap = False
    self.eap_exit_tacc_start: float | None = None
    self.eap_exit_cancel_tacc = False
    self.stock_acc_off = False
    self.stalk_down_prev = False
    self.stalk_up_prev = False
    self.stalk_up_mads_exit = False
    self.last_stalk_down_ts = -10.0
    self.eap_handoff_until = -10.0
    self.eap_handoff_disengaging = False

  def update_summon_state(self, summon_state: str, cruise_enabled: bool):
    summon_now = summon_state in (("STARTED", "ACTIVE", "COMPLETE", "PAUSED", "RESUMED", "SELFPARK_STARTED")
                                  if self.coexist else ("ACTIVE", "COMPLETE", "SELFPARK_STARTED"))
    if summon_now and not self.summon_prev and not self.cruise_enabled_prev:
      self.summon = True
    if not summon_now:
      self.summon = False
    self.summon_prev = summon_now
    self.cruise_enabled_prev = cruise_enabled

  @property
  def stock_parking(self) -> bool:
    return self.summon or self.autopark

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp_party = can_parsers[Bus.party]
    cp_ap_party = can_parsers[Bus.ap_party]
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # Vehicle speed
    ret.vEgoRaw = cp_party.vl["DI_speed"]["DI_vehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

    # Displayed speed: ~1% scale vs DI_vehicleSpeed, with half-unit hysteresis
    ui_speed_units = self.can_define.dv["DI_speed"]["DI_uiSpeedUnits"].get(int(cp_party.vl["DI_speed"]["DI_uiSpeedUnits"]), None)
    ui_speed_scale = 1.01
    if ui_speed_units == "DI_SPEED_KPH":
      ret.vEgoCluster = cp_party.vl["DI_speed"]["DI_uiSpeed"] * CV.KPH_TO_MS
    elif ui_speed_units == "DI_SPEED_MPH":
      ret.vEgoCluster = cp_party.vl["DI_speed"]["DI_uiSpeed"] * CV.MPH_TO_MS

    # Gas pedal
    ret.gasPressed = cp_party.vl["DI_speed"]["DI_accelPedalPressed"] == 1

    # Brake pedal
    ret.brakePressed = cp_party.vl["ESP_status"]["ESP_driverBrakeApply"] == 2

    # Steering wheel
    epas_status = cp_party.vl["EPAS3S_sysStatus"]
    self.hands_on_level = epas_status["EPAS3S_handsOnLevel"]
    ret.steeringAngleDeg = -epas_status["EPAS3S_internalSAS"]
    ret.steeringRateDeg = -cp_ap_party.vl["SCCM_steeringAngleSensor"]["SCCM_steeringAngleSpeed"]
    ret.steeringTorque = -epas_status["EPAS3S_torsionBarTorque"]
    # Convert rack force to estimated steering-wheel torque using static rack geometry only - as if EPS was not present
    ret.steeringTorqueEps = -epas_status["EPAS3S_steeringRackForce"] * STEERING_KNUCKLE_ARM_LENGTH_M / self.CP.steerRatio

    # stock handsOnLevel uses >0.5 for 0.25s, but is too slow
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    eac_status = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacStatus"].get(int(epas_status["EPAS3S_eacStatus"]), None)
    ret.steerFaultPermanent = eac_status == "EAC_FAULT"
    ret.steerFaultTemporary = eac_status == "EAC_INHIBITED"

    # Tesla EPS enforces steering disengagement on union of handsOnLevel (slow overrides) and high angle rate faults (fast overrides, high speed)
    eac_error_code = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacErrorCode"].get(int(epas_status["EPAS3S_eacErrorCode"]), None)
    eps_disengages = self.hands_on_level >= 3 or (eac_status == "EAC_INHIBITED" and
                                                         eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")
    ret.steeringDisengage = eps_disengages or abs(ret.steeringTorque) > STEER_DISENGAGE_THRESHOLD

    # Cruise state
    cruise_state = self.can_define.dv["DI_state"]["DI_cruiseState"].get(int(cp_party.vl["DI_state"]["DI_cruiseState"]), None)
    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)
    if speed_units in ("KPH", "MPH"):
      self.tesla_speed_units = speed_units

    # DI_autoparkState is used by Summon, not autopark (which uses DAS_autopilotState = ACTIVE_AUTOPARK)
    summon_state = self.can_define.dv["DI_state"]["DI_autoparkState"].get(int(cp_party.vl["DI_state"]["DI_autoparkState"]), None)
    cruise_enabled = cruise_state in ("ENABLED", "STANDSTILL", "OVERRIDE", "PRE_FAULT", "PRE_CANCEL")
    self.cruise_override = cruise_state in ("OVERRIDE")
    self.update_summon_state(summon_state, cruise_enabled)
    # Match panda safety: Autopark maneuver states APC_BACKWARD, APC_FORWARD, APC_PAUSE, APC_SELFPARK_START
    self.autopark = int(cp_ap_party.vl["DAS_control"]["DAS_accState"]) in (5, 6, 9, 11)

    lkas_ctrl_type = get_steer_ctrl_type(self.CP.flags, 2)
    lkas_type = int(cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"])
    autopilot_state = int(cp_ap_party.vl["DAS_status"]["DAS_autopilotState"])
    das_ap_state = self.can_define.dv["DAS_status"]["DAS_autopilotState"].get(autopilot_state, None)
    stock_ap_active = das_ap_state in ("ACTIVE_NOMINAL", "ACTIVE_RESTRICTED", "ACTIVE_NAV", "ACTIVE_FSD", "ABORTING")
    ret.stockLkas = (lkas_type != 0 or stock_ap_active) if self.coexist else (lkas_type == lkas_ctrl_type)

    self.stock_steer_counter = int(cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlCounter"])
    self.stock_eac_counter = int(cp_ap_party.vl["APS_eacMonitor"]["APS_eacMonitorCounter"])
    self.stock_acc_off = int(cp_ap_party.vl["DAS_control"]["DAS_accState"]) == 0

    if self.coexist:
      now = time.monotonic()
      veh = can_parsers.get(Bus.adas)
      if veh is not None and veh.can_valid:
        stalk_msg = veh.vl.get("SCCM_rightStalk")
        stalk_status = int(stalk_msg["SCCM_rightStalkStatus"]) if stalk_msg is not None else 0
        vcleft_msg = veh.vl.get("VCLEFT_switchStatus")
        right_scroll_pressed = int(vcleft_msg["VCLEFT_swcRightPressed"]) if vcleft_msg is not None else 0
      else:
        stalk_status = 0
        right_scroll_pressed = 0
      stalk_down = (stalk_status in (3, 4)) or (right_scroll_pressed == 2)
      stalk_down_rising = stalk_down and not self.stalk_down_prev
      self.stalk_down_prev = stalk_down

      stock_active = self.stock_parking or ret.stockLkas
      eac_status_raw = int(epas_status["EPAS3S_eacStatus"])
      op_steering_active = (eac_status_raw in (2, 4, 5)) and not stock_active

      if stalk_down_rising:
        is_double_pull = (now - self.last_stalk_down_ts) <= DOUBLE_PULL_WINDOW_S
        self.last_stalk_down_ts = now
        if is_double_pull and (self.op_cruise_latched or op_steering_active):
          self.eap_handoff_until = now + EAP_HANDOFF_COOLDOWN_S
          self.eap_handoff_disengaging = True
          self.cruise_debounce_start = None
        elif is_double_pull and self.cruise_debounce_start is not None:
          self.cruise_debounce_start = now
        elif self.stock_eap_latched and not stock_active and cruise_enabled:
          self.stock_eap_latched = False
          self.cruise_debounce_start = now

      if self.eap_handoff_disengaging:
        if (not cruise_enabled and not op_steering_active) or (now >= self.eap_handoff_until - (EAP_HANDOFF_COOLDOWN_S - 0.5)):
          self.eap_handoff_disengaging = False
          self.op_cruise_latched = False

      if stock_active:
        self.stock_eap_latched = True
        self.stock_eap_was_eap = ret.stockLkas and not self.stock_parking
        self.eap_exit_tacc_start = None
        self.eap_exit_cancel_tacc = False
        self.op_cruise_latched = False
        self.cruise_debounce_start = None
        self.eap_handoff_disengaging = False
        ret.cruiseState.enabled = False
      elif self.eap_handoff_disengaging:
        self.eap_exit_cancel_tacc = False
        ret.cruiseState.enabled = cruise_enabled
      elif not cruise_enabled:
        self.stock_eap_latched = False
        self.stock_eap_was_eap = False
        self.eap_exit_tacc_start = None
        self.eap_exit_cancel_tacc = False
        self.op_cruise_latched = False
        self.cruise_debounce_start = None
        ret.cruiseState.enabled = False
      elif now < self.eap_handoff_until:
        self.eap_exit_cancel_tacc = False
        ret.cruiseState.enabled = False
      elif self.stock_eap_latched:
        if self.stock_eap_was_eap:
          if self.eap_exit_tacc_start is None:
            self.eap_exit_tacc_start = now
          elapsed = now - self.eap_exit_tacc_start
          self.eap_exit_cancel_tacc = (EAP_EXIT_TACC_DEBOUNCE_S <= elapsed <= EAP_EXIT_TACC_MAX_S)
        else:
          self.eap_exit_cancel_tacc = False
        ret.cruiseState.enabled = False
      elif self.op_cruise_latched:
        self.eap_exit_cancel_tacc = False
        ret.cruiseState.enabled = True
      else:
        self.eap_exit_cancel_tacc = False
        if self.stock_acc_off and das_ap_state != "AVAILABLE":
          self.op_cruise_latched = True
          self.cruise_debounce_start = None
          ret.cruiseState.enabled = True
        else:
          if self.cruise_debounce_start is None:
            self.cruise_debounce_start = now
          if (now - self.cruise_debounce_start) >= CRUISE_ENGAGE_DEBOUNCE_S:
            self.op_cruise_latched = True
            self.cruise_debounce_start = None
            ret.cruiseState.enabled = True
          else:
            ret.cruiseState.enabled = False
    else:
      # Match panda safety cruise engaged logic
      ret.cruiseState.enabled = cruise_enabled and not self.stock_parking
    if speed_units == "KPH":
      ret.cruiseState.speedCluster = cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS
    elif speed_units == "MPH":
      ret.cruiseState.speedCluster = cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS
    # compensate cruising speed to avoid tesla speedometer showing above the max set speed
    ret.cruiseState.speed = max(ret.cruiseState.speedCluster / ui_speed_scale, 1e-3)

    ret.cruiseState.available = cruise_state == "STANDBY" or ret.cruiseState.enabled or (self.coexist and self.cruise_debounce_start is not None)
    ret.cruiseState.standstill = False  # This needs to be false, since we can resume from stop without sending anything special
    ret.standstill = cp_party.vl["ESP_B"]["ESP_vehicleStandstillSts"] == 1
    ret.accFaulted = cruise_state == "FAULT"

    acc_state = cp_ap_party.vl["DAS_control"]["DAS_accState"]
    button_events = [
      *create_button_events(
        acc_state,
        self.prev_acc_state,
        {13: ButtonType.cancel},
      ),
    ]
    self.prev_acc_state = acc_state

    if Bus.adas in can_parsers:
      try:
        stw_action = can_parsers[Bus.adas].vl["STW_ACTN_RQ"]
        speed_control_state = int(stw_action["SpdCtrlLvr_Stat"])
        button_events.extend(create_button_events(
          speed_control_state,
          self.prev_speed_control_state,
          {
            4: ButtonType.accelCruise,   # UP_2ND
            16: ButtonType.accelCruise,  # UP_1ST
            8: ButtonType.decelCruise,   # DN_2ND
            32: ButtonType.decelCruise,  # DN_1ST
          },
        ))
        self.prev_speed_control_state = speed_control_state
      except Exception:
        pass

    ret.buttonEvents = button_events

    # Gear
    ret.gearShifter = GEAR_MAP[self.can_define.dv["DI_systemStatus"]["DI_gear"].get(int(cp_party.vl["DI_systemStatus"]["DI_gear"]), "DI_GEAR_INVALID")]
    # The Tesla PARTY DBC has a yaw quality flag but no numerical yaw signal.
    # This is a VehicleModel estimate from measured steering/speed, not a CAN
    # yaw measurement. Preserve reverse direction in the estimated motion.
    yaw_speed = -abs(ret.vEgoRaw) if ret.gearShifter == structs.CarState.GearShifter.reverse else ret.vEgoRaw
    ret.yawRate = 0.0 if ret.standstill else self.VM.yaw_rate(math.radians(ret.steeringAngleDeg), yaw_speed, 0.0)

    # Doors
    ret.doorOpen = cp_party.vl["UI_warning"]["anyDoorOpen"] == 1

    # Blinkers
    ret.leftBlinker = cp_party.vl["UI_warning"]["leftBlinkerBlinking"] in (1, 2)
    ret.rightBlinker = cp_party.vl["UI_warning"]["rightBlinkerBlinking"] in (1, 2)

    # Seatbelt
    ret.seatbeltUnlatched = cp_party.vl["UI_warning"]["buckleStatus"] != 1

    # Blindspot
    self.tesla_blindspot_left_level = blindspot_warning_level(cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearLeft"])
    self.tesla_blindspot_right_level = blindspot_warning_level(cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearRight"])
    ret.leftBlindspot = self.tesla_blindspot_left_level > 0
    ret.rightBlindspot = self.tesla_blindspot_right_level > 0

    # AEB + FCW
    ret.stockAeb = cp_ap_party.vl["DAS_control"]["DAS_aebEvent"] == 1
    ret.stockFcw = int(cp_ap_party.vl["DAS_status"]["DAS_forwardCollisionWarning"]) == 1

    # Block auxiliary button injection through active, aborting, and fault AP
    # states. Only the idle/available states 0..2 are safe for it to resume.
    self.tesla_autopilot_active = autopilot_state not in (0, 1, 2)
    suppress_invalid_lkas = self._ap_hybrid_lkas_suppressed(autopilot_state)

    # Stock Autosteer should be disengaged (includes FSD) unless coexist mode is enabled
    if self.coexist:
      ret.invalidLkasSetting = ret.stockLkas or self.eap_handoff_disengaging
    elif not (self.CP.flags & TeslaFlags.MISSING_DAS_SETTINGS):
      ret.invalidLkasSetting = autopilot_state not in (0, 1, 2) # DISABLED, UNAVAILABLE, AVAILABLE

    # Buttons # ToDo: add Gap adjust button

    # Messages needed by carcontroller
    self.das_control = copy.copy(cp_ap_party.vl["DAS_control"])
    self.das_steering_control = copy.copy(cp_ap_party.vl["DAS_steeringControl"])

    CarStateExt.update(self, ret, ret_sp, can_parsers)
    if self.coexist:
      _stalk_up = stalk_status in (1, 2)
      _stalk_up_events = []
      if _stalk_up and not self.stalk_up_prev and op_steering_active and not stock_active:
        self.stalk_up_mads_exit = True
        _stalk_up_events.append(structs.CarState.ButtonEvent(pressed=True, type=ButtonType.lkas))
      elif not _stalk_up and self.stalk_up_mads_exit:
        self.stalk_up_mads_exit = False
        _stalk_up_events.append(structs.CarState.ButtonEvent(pressed=False, type=ButtonType.lkas))
      self.stalk_up_prev = _stalk_up
      if _stalk_up_events:
        ret.buttonEvents = [*ret.buttonEvents, *_stalk_up_events]
    # An AP hybrid session deliberately leaves Tesla AP active while SP may own
    # longitudinal control. Clear this at the source to avoid a
    # carState/carStateSP publication race.
    if suppress_invalid_lkas or self._ap_hybrid_lkas_suppressed(autopilot_state):
      ret.invalidLkasSetting = False
    # Tesla Autopark/Summon reports an active autopilot state; it is not a user LKAS setting
    if self.stock_parking:
      ret.invalidLkasSetting = False
      ret_sp.flags |= TeslaFlagsSP.STOCK_PARKING_ACTIVE.value

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    return {
      Bus.party: CANParser(get_party_dbc(CP), [], CANBUS.party),
      Bus.ap_party: CANParser(get_party_dbc(CP), [], CANBUS.autopilot_party),
      **CarStateExt.get_parser(CP, CP_SP),
    }

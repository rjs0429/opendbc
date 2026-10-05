from opendbc.car.avante_md import avantecan
from opendbc.car.avante_md.avantecan import CLU1_STALE_NANOS, VSM1, VSM1_STALE_NANOS
from opendbc.car.avante_md.cruise import CruiseStateMachine
from opendbc.car.avante_md.follow.command import FollowCommand
from opendbc.car.avante_md.follow.policy import FollowController, FollowPlan, wheel_from_cluster
from opendbc.car.avante_md.values import CanBus, CarControllerParams
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_driver_steer_torque_limits

AVANTE_CONTROL_READY_STABILIZE_NANOS = 200_000_000


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.params = CarControllerParams(CP)
    self.apply_torque_last = 0
    self.control_ready_last = False
    self.control_ready_stable_last = False
    self.control_ready_start_nanos = 0
    self.cruise = CruiseStateMachine()
    self.vsm1_frames = avantecan.StockFrames()
    self.clu1_frames = avantecan.StockFrames()
    self.follow = FollowController()
    self.follow_command: FollowCommand | None = None

  def set_follow_command(self, cmd: FollowCommand | None) -> None:
    """Plan for the next update only; without a fresh command each cycle the car does not follow."""
    self.follow_command = cmd

  def set_cruise_enabled(self, enabled: bool) -> None:
    """Whether the ECO switch long press may engage the stock cruise."""
    self.cruise.allow_engage = enabled

  def cruise_display_kph(self) -> float | None:
    """The estimated ECM set speed on the cluster scale, while cruise is engaged."""
    return self.follow.v_set_display_kph if self.cruise.engaged else None

  def update(self, CC, CS, now_nanos):
    can_sends = []
    CS.openpilot_enabled = CC.enabled

    vsm1_fresh = CS.vsm1_rx_raw is not None and (now_nanos - CS.vsm1_rx_nanos) <= VSM1_STALE_NANOS
    control_ready = (CC.latActive and
                     CS.vsm1_normal and
                     vsm1_fresh and
                     not CS.out.steerFaultTemporary and
                     not CS.out.steerFaultPermanent)

    if control_ready and not self.control_ready_last:
      self.control_ready_start_nanos = now_nanos
    elif not control_ready:
      self.control_ready_start_nanos = 0
    control_ready_stable = (control_ready and
                            (now_nanos - self.control_ready_start_nanos) >= AVANTE_CONTROL_READY_STABILIZE_NANOS)
    reset_torque_history = not self.control_ready_stable_last

    # The MDPS hears one copy of each ESC frame, so a new torque goes out with the next ESC frame.
    self.vsm1_frames.add(CS.vsm1_new_frames)
    esc_frame = self.vsm1_frames.take()
    apply_torque = 0
    if control_ready_stable:
      apply_torque = 0 if reset_torque_history else self.apply_torque_last
      if esc_frame is not None:
        new_torque = round(CC.actuators.torque * self.params.STEER_MAX * self.params.STEER_COMMAND_SIGN)
        apply_torque = apply_driver_steer_torque_limits(new_torque, apply_torque,
                                                        CS.out.steeringTorque, self.params)
        can_sends.append(avantecan.create_vsm1(esc_frame, apply_torque, True))
    elif esc_frame is not None and control_ready:
      can_sends.append(avantecan.create_vsm1(esc_frame, 0, False))
    elif esc_frame is not None:
      can_sends.append(CanData(VSM1, esc_frame, CanBus.SUB))

    clu1_fresh = CS.clu1_rx_raw is not None and (now_nanos - CS.clu1_rx_nanos) <= CLU1_STALE_NANOS
    v_cluster = CS.out.vEgoCluster * CV.MS_TO_KPH
    signals = CS.follow_signals
    plan = FollowPlan.from_command(self.follow_command)
    self.follow_command = None
    pitch = CC.orientationNED[1] if len(CC.orientationNED) == 3 else None
    request = self.follow.update(now_nanos, plan, self.cruise, CS.cruise_lamp_set, v_cluster, CS.out.vEgo,
                                 CS.out.aEgo, signals, pitch)
    self.cruise.update(now_nanos, CS.cruise_long_press, CS.cruise_lamps_valid, CS.cruise_lamp_main,
                       CS.cruise_lamp_set, v_cluster, CS.cruise_precond, clu1_fresh,
                       brake=signals.brake if signals.valid else None, follow_active=plan.valid, request=request,
                       coast_requested=plan.valid and plan.coast, urgent=CS.cruise_precond_urgent)
    self.follow.after_buttons(now_nanos, self.cruise)
    CS.follow_v_user_kph = self.follow.v_user_kph

    self.clu1_frames.add(CS.clu1_new_frames)
    cluster_frame = self.clu1_frames.take()
    if clu1_fresh and cluster_frame is not None:
      can_sends.append(avantecan.create_clu1(cluster_frame, self.cruise.sw_state, self.cruise.sw_main))

    self.apply_torque_last = apply_torque if control_ready_stable else 0
    self.control_ready_last = control_ready
    self.control_ready_stable_last = control_ready_stable

    new_actuators = CC.actuators.as_builder()
    v_set = self.follow.v_set_kph
    new_actuators.speed = wheel_from_cluster(v_set) * CV.KPH_TO_MS if v_set is not None and self.cruise.engaged else 0.
    new_actuators.accel = 0.
    if control_ready_stable:
      new_actuators.torque = apply_torque / self.params.STEER_MAX * self.params.STEER_COMMAND_SIGN
      new_actuators.torqueOutputCan = apply_torque
    else:
      new_actuators.torque = 0.
      new_actuators.torqueOutputCan = 0

    self.frame += 1
    return new_actuators, can_sends

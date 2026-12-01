import unittest
from types import SimpleNamespace

from opendbc.car import Bus, structs
from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import DBC
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


class Actuators:
  def __init__(self, steer_angle=3.0):
    self.steeringAngleDeg = steer_angle
    self.accel = 0.0

  def as_builder(self):
    return self


def make_cs(angle_request=10.0, control_type=2, haptic=1, v_ego=20.0, torque=0.0):
  out = structs.CarState()
  out.vEgo = v_ego
  out.vEgoRaw = v_ego
  out.steeringAngleDeg = 0.0
  out.steeringTorque = torque
  return SimpleNamespace(
    out=out,
    out_sp=structs.CarStateSP(),
    hands_on_level=0,
    das_steering_control={
      "DAS_steeringAngleRequest": angle_request,
      "DAS_steeringControlType": control_type,
      "DAS_steeringHapticRequest": haptic,
    },
    das_control={"DAS_controlCounter": 0},
  )


def make_cc(lat_active=True, steer_angle=3.0):
  return SimpleNamespace(
    enabled=lat_active,
    latActive=lat_active,
    actuators=Actuators(steer_angle),
    cruiseControl=SimpleNamespace(cancel=False),
    longActive=False,
  )


def make_cc_sp(mix=False):
  cp_sp = structs.CarParamsSP()
  if mix:
    cp_sp.flags |= int(TeslaFlagsSP.COOP_STEERING)
  return cp_sp


def make_cc_sp_inputs():
  return SimpleNamespace(longOwnerAvailable=False, longOwner="", longOwnerRequest=0)


class TestFsdLatBridge(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    self.dbc_names = {Bus.party: DBC[self.CP.carFingerprint][Bus.party]}

  def controller(self, mix=False):
    return CarController(self.dbc_names, self.CP, make_cc_sp(mix))

  def _steer_type(self, sends):
    addr, data, _bus = sends[0]
    self.assertEqual(addr, 0x488)
    return data[2] >> 5

  def test_bridge_always_uses_negated_stock_angle(self):
    cc = self.controller()
    cs = make_cs(angle_request=12.0, control_type=2)
    actuators, sends = cc.update(make_cc(steer_angle=1.0), make_cc_sp_inputs(), cs, 0)

    self.assertTrue(sends)
    self.assertEqual(actuators.steeringAngleDeg, -12.0)
    self.assertEqual(self._steer_type(sends), 2)

  def test_final_output_is_limited_after_bridge_and_mixing(self):
    cc = self.controller()
    cs = make_cs(angle_request=365.35, control_type=1)
    actuators, sends = cc.update(make_cc(), make_cc_sp_inputs(), cs, 0)

    self.assertEqual(actuators.steeringAngleDeg, -359.0)
    self.assertEqual(self._steer_type(sends), 1)

  def test_final_output_limit_preserves_steering_sign(self):
    cc = self.controller()
    cs = make_cs(angle_request=-365.35, control_type=1)
    actuators, sends = cc.update(make_cc(), make_cc_sp_inputs(), cs, 0)

    self.assertEqual(actuators.steeringAngleDeg, 359.0)
    self.assertEqual(self._steer_type(sends), 1)

  def test_bridge_type_zero_stays_none(self):
    cc = self.controller()
    cs = make_cs(angle_request=12.0, control_type=0)
    _actuators, sends = cc.update(make_cc(lat_active=True), make_cc_sp_inputs(), cs, 0)

    self.assertEqual(self._steer_type(sends), 0)

  def test_bridge_keeps_stock_type_when_lat_inactive(self):
    cc = self.controller()
    cs = make_cs(angle_request=12.0, control_type=1)
    _actuators, sends = cc.update(make_cc(lat_active=False), make_cc_sp_inputs(), cs, 0)

    self.assertEqual(self._steer_type(sends), 1)

  def test_driver_torque_builds_override_on_stock_angle(self):
    cc = self.controller(mix=True)
    cs = make_cs(angle_request=0.0, control_type=2, torque=2.0)
    actuators = None
    for frame in range(40):
      cs.das_steering_control["DAS_steeringControlType"] = 2
      actuators, _sends = cc.update(make_cc(steer_angle=5.0), make_cc_sp_inputs(), cs, frame * 20_000_000)

    self.assertIsNotNone(actuators)
    self.assertGreater(actuators.steeringAngleDeg, 0.0)


if __name__ == "__main__":
  unittest.main()

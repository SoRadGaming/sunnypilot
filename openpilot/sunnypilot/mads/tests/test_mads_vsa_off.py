"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

FORK(HONDA_ACCORD_9G_AU) push20: MADS pauses on the driver's confirmed VSA OFF switch (silentVsaOff, raised by
selfdrived's vsa_off_alert.py beside upstream's espDisabled) instead of soft-disabling to disabled, holds the pause
while VSA is off, and resumes by itself when it is on. Without silentVsaOff, upstream's espDisabled path is untouched.
The whole selfdrived path (alerts, sounds, openpilot engaged) is in
sunnypilot/selfdrive/selfdrived/tests/test_vsa_off_alert.py.
"""
from pathlib import Path
from types import SimpleNamespace

from openpilot.cereal import log, custom
from opendbc.car import structs
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import Events, ET
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.mads.state import GEARS_ALLOW_PAUSED_SILENT

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
SafetyModel = structs.CarParams.SafetyModel
MADS_PY = Path(__file__).parents[1] / "mads.py"
NO_GW = SimpleNamespace(present=False, grantValid=False, granted=False, grantSeq=0, grantReason=0)


def make(mocker, state=State.enabled):
  sd = mocker.MagicMock()
  sd.CP = structs.CarParams()
  sd.CP.brand = "honda"
  sd.CP_SP = structs.CarParamsSP()
  sd.params = mocker.MagicMock()
  sd.params.get_bool = mocker.MagicMock(side_effect=lambda k, *a, **kw: k == "Mads")
  sd.events = Events()
  sd.events_sp = EventsSP()
  sd.state_machine = StateMachine()
  sd.enabled = sd.enabled_prev = False
  sd.initialized = True
  cs = structs.CarState()
  cs.vEgo = 10.0
  cs.cruiseState.available = True
  sd.CS_prev = cs
  ps = mocker.MagicMock()
  ps.controlsAllowedLateral = True
  ps.safetyModel = SafetyModel.hondaNidec
  sd.sm = {'pandaStates': [ps], 'carStateSP': SimpleNamespace(linbusGateway=NO_GW)}
  mads = ModularAssistiveDrivingSystem(sd)
  mads.enabled_toggle = True
  mads.steering_mode_on_brake = MadsSteeringModeOnBrake.PAUSE
  mads.state_machine.state = state
  mads.enabled = state != State.disabled
  mads.active = state in (State.enabled, State.overriding, State.softDisabling)
  return mads, sd, cs


def frame(mads, sd, cs, esp=False, silent_vsa_off=False):
  sd.events.clear()
  sd.events_sp.clear()
  if esp:
    sd.events.add(EventName.espDisabled)
  if silent_vsa_off:
    sd.events_sp.add(EventNameSP.silentVsaOff)
  sd.state_machine.current_alert_types = [ET.PERMANENT]
  sd.state_machine.soft_disable_timer = max(0, sd.state_machine.soft_disable_timer - 1)
  mads.update(cs)
  return mads.state_machine.state


class TestMadsVsaOff(OpenpilotTestCase):
  def test_on_the_pause_list(self):
    self.assertIn(EventNameSP.silentVsaOff, GEARS_ALLOW_PAUSED_SILENT)

  def test_it_pauses_holds_and_resumes(self, mocker):
    for start in (State.enabled, State.overriding, State.paused):
      mads, sd, cs = make(mocker, start)
      states = [frame(mads, sd, cs, esp=True, silent_vsa_off=True) for _ in range(1000)]
      self.assertEqual(set(states), {State.paused}, start)
      self.assertTrue(mads.enabled and not mads.active)
      self.assertTrue(sd.events.has(EventName.espDisabled), "espDisabled is never removed")
      self.assertFalse(sd.events_sp.has(EventNameSP.silentLkasEnable), "no silent resume against NO_ENTRY")
      self.assertEqual(frame(mads, sd, cs), State.enabled, "resumed on the first frame VSA is on")

  def test_without_it_upstreams_soft_disable(self, mocker):
    mads, sd, cs = make(mocker)
    states = [frame(mads, sd, cs, esp=True) for _ in range(400)]
    self.assertEqual(states[0], State.softDisabling)
    self.assertEqual(states[-1], State.disabled)

  def test_a_disabled_mads_stays_disabled_until_asked(self, mocker):
    mads, sd, cs = make(mocker, State.disabled)
    self.assertEqual({frame(mads, sd, cs, esp=True, silent_vsa_off=True) for _ in range(200)}, {State.disabled})

  def test_espdisabled_is_not_stripped(self):
    src = MADS_PY.read_text(encoding="utf-8")
    self.assertNotIn("EventName.espDisabled", src)
    self.assertIn("if self.events_sp.has(EventNameSP.silentVsaOff):\n        self.transition_paused_state()", src)

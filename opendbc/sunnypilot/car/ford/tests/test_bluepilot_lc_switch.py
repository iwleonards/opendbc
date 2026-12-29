"""BluePilot (bp-full): Ford's own lane centering switch follows openpilot's (sunnypilot/car/ford/bluepilot/lc_switch.py)."""
import unittest
from types import SimpleNamespace as NS

from opendbc.can import CANPacker, CANParser
from opendbc.car.ford.values import FordFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.sunnypilot.car.ford.bluepilot.lc_switch import LcSwitch, MAX_PRESSES
from opendbc.sunnypilot.car.ford.tests.test_bluepilot_tron import Drive, STEPS_BEFORE, STRATEGY, DATA_FILE, fw_answers

DBC = "ford_lincoln_base_pt"
STEERING_DATA = 0x083
LA_OFF, LA_ON = 30, 12


class Truck:
  """Ford's camera as logged: a press flips its switch 0.05 s later and shows it, cruise engaging from off turns it on."""
  def __init__(self, ford=False, mads=False, deaf=False, tron=True, mads_setting=True):
    self.switch = LcSwitch(NS(flags=FordFlags.TRON if tron else 0,
                              alternativeExperience=ALTERNATIVE_EXPERIENCE.ENABLE_MADS if mads_setting else 0))
    self.ford, self.mads, self.deaf = ford, mads, deaf
    self.driver = 0        # frames left of the driver's press
    self.was_pressed = False
    self.flip_in = -1
    self.shown = []        # what the dash message said
    self.presses = 0       # openpilot's

  def run(self, seconds, press=False):
    if press:
      self.driver, self.mads = 15, not self.mads   # openpilot's own switch is the same button
    for _ in range(round(seconds * 100)):
      ours = self.switch.press(self.mads, self.ford, self.driver > 0)
      pressed = ours or self.driver > 0
      if pressed and not self.was_pressed:
        self.presses += ours
        self.flip_in = -1 if self.deaf else 5
      if self.flip_in == 0:
        self.ford = not self.ford
        self.shown.append(self.ford)
      self.flip_in -= 1
      self.driver -= 1
      self.was_pressed = pressed
    return self.shown


class TestLcSwitch(unittest.TestCase):
  def test_the_message_is_right_when_the_switches_agree(self):
    t = Truck()
    self.assertEqual(t.run(3., press=True), [True])
    self.assertEqual(t.run(3., press=True), [True, False])
    self.assertEqual(t.presses, 0)

  def test_left_on_from_the_last_drive(self):
    t = Truck(ford=True)
    self.assertEqual(t.run(3.), [False])         # openpilot starts off: the dash says so
    self.assertEqual(t.run(3., press=True), [False, True])

  def test_cruise_engaging_turned_ford_on(self):
    # 2026-12-28: cruise from off to engaged turned Ford's switch on, and the driver's press showed "off" as steering came on
    t = Truck()
    t.run(1.)
    t.ford = True
    t.run(1.5)
    t.run(3., press=True)
    self.assertEqual((t.shown[-1], t.ford, t.mads), (True, True, True))

  def test_a_press_before_it_caught_up_still_ends_right(self):
    t = Truck()
    t.ford = True
    t.run(.1)
    self.assertEqual(t.run(3., press=True), [False, True])

  def test_steering_ending_on_its_own_shows_off(self):
    t = Truck(ford=True, mads=True)
    t.run(1.)
    t.mads = False
    self.assertEqual(t.run(3.), [False])

  def test_gives_up_on_a_camera_that_does_not_answer(self):
    t = Truck(mads=True, deaf=True)
    t.run(20.)
    self.assertEqual(t.presses, MAX_PRESSES)

  def test_never_while_the_driver_holds_the_button(self):
    s = Truck().switch
    self.assertFalse(any(s.press(True, False, True) for _ in range(500)))

  def test_nothing_without_mads_off_tron_or_before_the_camera_reports(self):
    for t in (Truck(ford=True, tron=False), Truck(ford=True, mads_setting=False)):
      t.run(5.)
      self.assertEqual(t.presses, 0)
    s = Truck().switch
    self.assertFalse(any(s.press(True, None, False) for _ in range(500)))


class TestOnTheTruck(unittest.TestCase):
  """The whole car interface and the compiled panda safety: the press goes to the camera only, with the stalk's own values."""
  def test_press_reaches_the_camera(self):
    for la, expected in ((LA_ON, True), (LA_OFF, False)):
      with self.subTest(la=la):
        drive = Drive(fw_answers(STRATEGY, DATA_FILE))
        self.addCleanup(drive.close)
        drive.CP.alternativeExperience = int(ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
        for i in range(STEPS_BEFORE):
          drive.step(False)
          if i % 10 == 0:
            packer = CANPacker(DBC)
            drive.CI.update([(drive.t, [packer.make_can_msg("IPMA_Data", 2, {"LaActvStats_D_Dsply": la}),
                                        packer.make_can_msg("Steering_Data_FD1", 0, {"TurnLghtSwtch_D_Stat": 1})])])
        sent = [(dat, bus, ok) for addr, dat, bus, ok in drive.sent if addr == STEERING_DATA]
        self.assertEqual(bool(sent), expected)
        for dat, bus, ok in sent:
          parser = CANParser(DBC, [("Steering_Data_FD1", 10)], 2)
          parser.update([(0, [(STEERING_DATA, dat, bus)])])
          values = parser.vl["Steering_Data_FD1"]
          self.assertEqual((bus, ok, values["TjaButtnOnOffPress"], values["TurnLghtSwtch_D_Stat"]), (2, True, 1, 1))


if __name__ == "__main__":
  unittest.main()

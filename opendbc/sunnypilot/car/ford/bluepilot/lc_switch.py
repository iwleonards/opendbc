"""BluePilot (bp-full): on TRON, Ford's own lane centering switch, and with it the dash message, follows openpilot's.

The lane centering button works two switches: openpilot's MADS and the camera's own, which draws the "Lane Centering"
on/off message. They part easily: the camera keeps its switch from one drive to the next while MADS starts off, and Ford
turns it on by itself, with no message, when cruise goes from off to engaged. The driver's next press then says "off" just
as openpilot starts steering. Measured on a 2025 F-150: opposite for 58 % of 27 min of steering.

So while the two disagree, the button is pressed for the driver on the camera's bus, until the camera reports the switch
where MADS is (IPMA_Data LaActvStats_D_Dsply: 30 off, anything else on; it answers a press within 0.06 s). MADS doesn't
see these presses: the car state and the panda read the button on the main bus.

Needs MADS: without it openpilot has no switch of its own to follow.
"""
from opendbc.car.ford.values import CarControllerParams, FordFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

LA_OFF = 30          # IPMA_Data LaActvStats_D_Dsply with Ford's switch off
SETTLE_FRAMES = 30   # 0.3 s apart before a press: past the camera's answer to the driver's own
RETRY_FRAMES = 150   # 1.5 s from one press to the next
MAX_PRESSES = 2      # then leave it until openpilot's switch moves, the driver presses or the two agree


class LcSwitch:
  def __init__(self, CP):
    self.CP = CP
    self.want = False
    self.frames = 0  # how long the two have been apart

  def press(self, want: bool, ford: bool | None, driver_pressing: bool) -> bool:
    """Every controller frame: is the button to be held for the driver? ford is None until the camera has reported."""
    if not (self.CP.flags & FordFlags.TRON and self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS):
      return False
    if ford is None or ford == want or want != self.want or driver_pressing:
      self.want, self.frames = want, 0
      return False
    presses, frame = divmod(self.frames, RETRY_FRAMES)
    self.frames += 1
    return presses < MAX_PRESSES and SETTLE_FRAMES <= frame < SETTLE_FRAMES + CarControllerParams.TJA_PRESS_FRAMES

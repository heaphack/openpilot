import math
import time
from collections.abc import Callable

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.lib.roll_calibration import Phase, roll_calibration
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigPillButton, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller

ICON = "icons_mici/settings/device/lkas.png"


def offset_text(params) -> str:
  try:
    offset = float(params.get("RollMountOffsetDeg", return_default=True))
  except Exception:
    return "not set"
  return f"{offset:+.2f}°" if offset != 0. else "not set"


class RollCalibrationButton(BigButton):
  def __init__(self, reset_calibration: Callable[[], None]):
    super().__init__("roll calibration", offset_text(ui_state.params), description_icon=gui_app.texture(ICON, 122, 64),
                     description="Measures how far the device's roll is from the road's. Park on level ground, then on the same " +
                                 "spot facing the other way. Starting resets calibration.")
    self._page = RollCalibrationLayout(reset_calibration)
    self.set_click_callback(lambda: gui_app.push_widget(self._page))

  def refresh(self):
    self.set_value(offset_text(ui_state.params))


class RollCalibrationLayout(NavScroller):
  """Device settings page for roll_calibration. Driving to turn around closes it; reopening it carries on"""

  def __init__(self, reset_calibration: Callable[[], None]):
    super().__init__()
    self._reset_calibration = reset_calibration
    self._sm: messaging.SubMaster | None = None

    self._status = GreyBigButton("", "")
    self._action = BigPillButton("start", green=True)
    self._action.set_click_callback(self._on_action)
    self._action.set_visible(lambda: bool(self._action.text))
    self._start_over = BigPillButton("start over")
    self._start_over.set_click_callback(roll_calibration.start_over)
    self._start_over.set_visible(lambda: roll_calibration.phase in (Phase.SECOND, Phase.REVIEW))

    self._scroller.add_widgets([self._status, self._action, self._start_over])

  def show_event(self):
    super().show_event()
    if self._sm is None:
      self._sm = messaging.SubMaster(['deviceMotion'])
    device.set_override_interactive_timeout(300)  # stopped, nothing else closes the page

  def hide_event(self):
    super().hide_event()
    roll_calibration.pause()
    device.set_override_interactive_timeout(None)

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    motion, motion_valid = None, False
    if self._sm is not None:
      self._sm.update(0)
      if self._sm.updated['deviceMotion']:
        motion, motion_valid = self._sm['deviceMotion'], self._sm.valid['deviceMotion']
    roll_calibration.update(now, ui_state.started, ui_state.started_time, ui_state.sm['carState'].standstill, motion, motion_valid)
    self._show(now)

  def _show(self, now: float):
    # a card fits a short title and two lines
    rc = roll_calibration
    phase = rc.phase
    action, enabled = "", False

    if phase == Phase.IDLE:
      title, text = f"roll offset {offset_text(ui_state.params)}", "starting resets calibration"
      action, enabled = "start", not ui_state.engaged
    elif phase == Phase.RESTARTING:
      title, text, action = "restarting", "calibration was reset", "wait"
    elif phase in (Phase.FIRST, Phase.SECOND):
      title = "1 of 2" if phase == Phase.FIRST else "2 of 2"
      if rc.capturing:
        text, action = "hold still", f"{rc.capture_progress(now) * 100:.0f}%"
      else:
        if not ui_state.started:
          text = "turn the car on"
        elif rc.message:
          title, text = f"{title}: try again", rc.message
        elif phase == Phase.FIRST:
          text = "park on level ground"
        else:
          text = "park on the same spot facing the other way"
        wait = rc.settle_remaining(now)
        action, enabled = ("capture", True) if wait == 0. else (f"wait {math.ceil(wait)} s" if math.isfinite(wait) else "capture", False)
    elif phase == Phase.REVIEW:
      assert rc.offset is not None and rc.slope is not None
      offset, slope = math.degrees(rc.offset), math.degrees(rc.slope)
      if rc.offset_in_range:
        title = f"roll offset {offset:+.2f}°"
        text = f"device leans {'right' if offset > 0 else 'left'}\nspot slopes {abs(slope):.2f}°"
        action, enabled = "save", not ui_state.engaged
      else:
        title, text = f"offset {offset:+.1f}°", "over 5°: check the mount, then start over"
    else:  # SAVED
      title, text = f"saved {offset_text(ui_state.params)}", "openpilot restarts to use it"
      action, enabled = "done", True

    self._status.set_text(title)
    self._status.set_value(text)
    self._action.set_text(action)
    self._action.set_enabled(enabled)

  def _on_action(self):
    rc = roll_calibration
    if rc.phase == Phase.IDLE:
      if ui_state.engaged:
        gui_app.push_widget(BigDialog("", "Disengage to calibrate roll"))
        return

      def start():
        if not ui_state.engaged:
          self._reset_calibration()
          rc.start(time.monotonic(), ui_state.started)
      gui_app.push_widget(BigConfirmationDialog("slide to reset\n& start", gui_app.texture(ICON, 122, 64), start))
    elif rc.phase in (Phase.FIRST, Phase.SECOND):
      rc.capture(time.monotonic())
    elif rc.phase == Phase.REVIEW:
      if not ui_state.engaged:
        rc.save(ui_state.params, time.monotonic())
    elif rc.phase == Phase.SAVED:
      self.dismiss()

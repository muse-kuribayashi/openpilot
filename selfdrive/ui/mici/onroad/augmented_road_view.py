import math

import numpy as np
import pyray as rl
from cereal import car, log
from msgq.visionipc import VisionStreamType
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.alert_renderer import AlertRenderer
from openpilot.selfdrive.ui.mici.onroad.driver_state import DriverStateRenderer
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer
from openpilot.selfdrive.ui.mici.onroad.confidence_ball import ConfidenceBall
from openpilot.selfdrive.ui.mici.onroad.cameraview import CameraView
from openpilot.system.ui.lib.application import FontWeight, gui_app, MousePos, MouseEvent
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import BounceFilter
from openpilot.common.params import Params
from openpilot.common.transformations.camera import DEVICE_CAMERAS, DeviceCameraConfig, view_frame_from_device_frame
from openpilot.common.transformations.orientation import rot_from_euler
from enum import IntEnum

if gui_app.sunnypilot_ui():
  from openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer import HudRendererSP as HudRenderer
  from openpilot.selfdrive.ui.sunnypilot.ui_state import OnroadTimerStatus

OpState = log.SelfdriveState.OpenpilotState
CALIBRATED = log.LiveCalibrationData.Status.calibrated
ROAD_CAM = VisionStreamType.VISION_STREAM_ROAD
WIDE_CAM = VisionStreamType.VISION_STREAM_WIDE_ROAD
DEFAULT_DEVICE_CAMERA = DEVICE_CAMERAS["tici", "ar0231"]


class BookmarkState(IntEnum):
  HIDDEN = 0
  DRAGGING = 1
  TRIGGERED = 2

WIDE_CAM_MAX_SPEED = 5.0  # m/s (10 mph)
ROAD_CAM_MIN_SPEED = 10  # m/s (25 mph)

CAM_Y_OFFSET = 20

# Blinker / brake edge glow (fork feature): thin gradient bands on the camera-area edges.
# Orange on the side of the active turn signal; red at the top/bottom while braking.
# Note: this cereal generation has no carState.brakeLights, so braking is taken from
# brakePressed (driver pedal) OR aEgo <= -1.0 m/s^2 (covers system braking, e.g. stock ACC).
EDGE_GLOW_DEPTH = 26  # px, fade distance from the edge (core layer)
EDGE_GLOW_RED = rl.Color(0xFF, 0x1E, 0x1E, 0xC8)
EDGE_GLOW_CLEAR = rl.Color(0, 0, 0, 0)
EDGE_GLOW_BRAKE_AEGO = -1.0  # m/s^2

# Blinker glow animation. Note: on this car carState.leftBlinker/rightBlinker carry the
# stalk state only (measured in the 2026-12-03 logs: on-runs of 2.5-211 s, no toggling),
# so the lamp flash itself is not visible to the UI. The glow therefore runs its own
# flash cycle while the stalk is held: each cycle a wave of light spreads from the
# vertical centre of the edge out to both ends (ease-out), holds, then fades smoothly.
# 0.72 s is ~83 flashes/min, a typical rate for this class of car.
EDGE_GLOW_BLINK_PERIOD = 0.72  # s per flash cycle
EDGE_GLOW_BLINK_EXPAND = 0.34  # s for the wave to travel from centre to the ends
EDGE_GLOW_BLINK_HOLD_END = 0.42  # s; after this the flash fades out until the period ends
EDGE_GLOW_RELEASE = 0.18  # s fade-out tail after the stalk is released
EDGE_GLOW_SEGMENTS = 26  # vertical bands per edge (kept low: a few hundred rects/frame max)
EDGE_GLOW_LAYERS = ((2.3, 0.16), (1.5, 0.32), (1.0, 0.85))  # (depth multiplier, alpha) halo -> core
# Amber ramp along the edge: bright near the centre, deep orange toward the ends.
EDGE_GLOW_AMBER_HOT = (255, 219, 128)
EDGE_GLOW_AMBER_MID = (255, 166, 44)
EDGE_GLOW_AMBER_DEEP = (255, 108, 8)


# Lead vehicle speed chip (fork feature): shown at the top-right of the camera area
# only while radarState.leadOne is tracked. vLead was verified against vEgo + vRel in
# the 2026-12-03 logs (median difference 0.002 m/s), so it is used directly.
LEAD_SPEED_NUM_SIZE = 58
LEAD_SPEED_UNIT_SIZE = 28
LEAD_SPEED_MARGIN = 22  # px from the content rect's top-right corner
LEAD_SPEED_BG = rl.Color(8, 10, 14, 150)
LEAD_SPEED_BORDER = rl.Color(255, 255, 255, 36)
LEAD_SPEED_UNIT_COLOR = rl.Color(255, 255, 255, 190)
# Display smoothing for the chip: the raw radar vLead jitters by a few km/h from frame
# to frame, which made the number hard to read (Mo, 2026-12-04). The displayed value is
# exponentially smoothed, refreshed as text at most every UPDATE_INTERVAL, and rounded
# to whole km/h. A brief loss of the lead (<= HOLD) keeps the last value on screen
# instead of flickering off. Display only; nothing here feeds control.
LEAD_SPEED_SMOOTH_TAU = 0.8  # s, exponential smoothing time constant
LEAD_SPEED_UPDATE_INTERVAL = 0.25  # s, minimum interval between displayed-value updates
LEAD_SPEED_HOLD = 1.0  # s to keep showing the last value after the lead is lost


def _amber_at(u: float) -> tuple[int, int, int]:
  if u < 0.5:
    a, b, t = EDGE_GLOW_AMBER_HOT, EDGE_GLOW_AMBER_MID, u * 2.0
  else:
    a, b, t = EDGE_GLOW_AMBER_MID, EDGE_GLOW_AMBER_DEEP, (u - 0.5) * 2.0
  return (int(a[0] + (b[0] - a[0]) * t), int(a[1] + (b[1] - a[1]) * t), int(a[2] + (b[2] - a[2]) * t))


class BookmarkIcon(Widget):
  PEEK_THRESHOLD = 50  # If icon peeks out this much, snap it fully visible
  FULL_VISIBLE_OFFSET = 200  # How far onscreen when fully visible
  HIDDEN_OFFSET = -50  # How far offscreen when hidden

  def __init__(self, bookmark_callback):
    super().__init__()
    self._bookmark_callback = bookmark_callback
    self._icon = gui_app.texture("icons_mici/onroad/bookmark.png", 180, 180)
    self._offset_filter = BounceFilter(0.0, 0.1, 1 / gui_app.target_fps)

    # State
    self._interacting = False
    self._state = BookmarkState.HIDDEN
    self._swipe_start_x = 0.0
    self._swipe_current_x = 0.0
    self._is_swiping = False
    self._is_swiping_left: bool = False
    self._triggered_time: float = 0.0

  def is_swiping_left(self) -> bool:
    """Check if currently swiping left (for scroller to disable)."""
    return self._is_swiping_left

  def interacting(self):
    interacting, self._interacting = self._interacting, False
    return interacting

  def _update_state(self):
    if self._state == BookmarkState.DRAGGING:
      # Allow pulling past activated position with rubber band effect
      swipe_offset = self._swipe_start_x - self._swipe_current_x
      swipe_offset = min(swipe_offset, self.FULL_VISIBLE_OFFSET + 50)
      self._offset_filter.update(swipe_offset)

    elif self._state == BookmarkState.TRIGGERED:
      # Continue animating to fully visible
      self._offset_filter.update(self.FULL_VISIBLE_OFFSET)
      # Stay in TRIGGERED state for 1 second
      if rl.get_time() - self._triggered_time >= 1.5:
        self._state = BookmarkState.HIDDEN

    elif self._state == BookmarkState.HIDDEN:
      self._offset_filter.update(self.HIDDEN_OFFSET)

      if self._offset_filter.x < 1e-3:
        self._interacting = False

  def _handle_mouse_event(self, mouse_event: MouseEvent):
    if not ui_state.started:
      return

    if mouse_event.left_pressed:
      # Store relative position within widget
      self._swipe_start_x = mouse_event.pos.x
      self._swipe_current_x = mouse_event.pos.x
      self._is_swiping = True
      self._is_swiping_left = False
      self._state = BookmarkState.DRAGGING

    elif mouse_event.left_down and self._is_swiping:
      self._swipe_current_x = mouse_event.pos.x
      swipe_offset = self._swipe_start_x - self._swipe_current_x
      self._is_swiping_left = swipe_offset > 0
      if self._is_swiping_left:
        self._interacting = True

    elif mouse_event.left_released:
      if self._is_swiping:
        swipe_distance = self._swipe_start_x - self._swipe_current_x

        # If peeking past threshold, transition to animating to fully visible and bookmark
        if swipe_distance > self.PEEK_THRESHOLD:
          self._state = BookmarkState.TRIGGERED
          self._triggered_time = rl.get_time()
          self._bookmark_callback()
        else:
          # Otherwise, transition back to hidden
          self._state = BookmarkState.HIDDEN

        # Reset swipe state
        self._is_swiping = False
        self._is_swiping_left = False

  def _render(self, _):
    """Render the bookmark icon."""
    if self._offset_filter.x > 0:
      icon_x = self.rect.x + self.rect.width - round(self._offset_filter.x)
      icon_y = self.rect.y + (self.rect.height - self._icon.height) / 2  # Vertically centered
      rl.draw_texture_ex(self._icon, rl.Vector2(icon_x, icon_y), 0.0, 1.0, rl.WHITE)


class AugmentedRoadView(CameraView):
  def __init__(self, bookmark_callback=None, stream_type: VisionStreamType = VisionStreamType.VISION_STREAM_ROAD):
    super().__init__("camerad", stream_type)
    self._bookmark_callback = bookmark_callback
    self._set_placeholder_color(rl.BLACK)

    self.device_camera: DeviceCameraConfig | None = None
    self.view_from_calib = view_frame_from_device_frame.copy()
    self.view_from_wide_calib = view_frame_from_device_frame.copy()

    self._matrix_cache_key: tuple | None = None
    self._cached_matrix: np.ndarray | None = None
    self._content_rect = rl.Rectangle()
    self._last_click_time = 0.0

    # Bookmark icon with swipe gesture
    self._bookmark_icon = BookmarkIcon(bookmark_callback)

    self._model_renderer = ModelRenderer()
    self._hud_renderer = HudRenderer()
    self._alert_renderer = AlertRenderer()
    self._driver_state_renderer = DriverStateRenderer()
    self._confidence_ball = ConfidenceBall()
    self._offroad_label = UnifiedLabel("start the car to\nuse sunnypilot", 54, FontWeight.DISPLAY,
                                       text_color=rl.Color(255, 255, 255, int(255 * 0.9)),
                                       alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER,
                                       alignment_vertical=rl.GuiTextAlignmentVertical.TEXT_ALIGN_MIDDLE)

    self._fade_texture = gui_app.texture("icons_mici/onroad/onroad_fade.png")

    # Blinker / brake edge glow (fork feature, param BlinkerBrakeEdgeGlow, default on)
    self._edge_glow_params = Params()
    self._edge_glow_enabled = True
    self._edge_glow_checked_at = 0.0
    # Per-side blinker animation state: t0 = flash-cycle origin, off_t = release time.
    self._blinker_anim = {"left": {"t0": None, "off_t": None}, "right": {"t0": None, "off_t": None}}

    # Lead speed chip fonts
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)

    # Lead speed chip display state (smoothing / update throttle / hold)
    self._lead_smooth_ms: float | None = None  # smoothed vLead, m/s
    self._lead_shown_kmh: int | None = None  # value currently on screen, km/h
    self._lead_updated_at = 0.0  # rl.get_time() when the shown value last changed
    self._lead_seen_at: float | None = None  # rl.get_time() when the lead was last tracked
    self._lead_prev_at: float | None = None  # rl.get_time() of the previous draw call

  def is_swiping_left(self) -> bool:
    """Check if currently swiping left (for scroller to disable)."""
    return self._bookmark_icon.is_swiping_left()

  def _update_state(self):
    super()._update_state()

    # update offroad label
    if ui_state.panda_type == log.PandaState.PandaType.unknown:
      self._offroad_label.set_text("system booting")
    elif ui_state.ignition and not ui_state.started:
      self._offroad_label.set_text("openpilot can't start\ncheck alerts")
    else:
      self._offroad_label.set_text("start the car to\nuse sunnypilot")

  def _handle_mouse_release(self, mouse_pos: MousePos):
    # Don't trigger click callback if bookmark was triggered
    if not self._bookmark_icon.interacting():
      super()._handle_mouse_release(mouse_pos)

  def _render(self, _):
    # Draw text if not onroad
    if not ui_state.started:
      rl.draw_rectangle_rec(self.rect, rl.BLACK)
      self._offroad_label.render(self._rect)
      return

    self._switch_stream_if_needed(ui_state.sm)

    # Update calibration before rendering
    self._update_calibration()

    # Create inner content area with border padding
    self._content_rect = rl.Rectangle(
      self.rect.x,
      self.rect.y,
      self.rect.width - SIDE_PANEL_WIDTH,
      self.rect.height,
    )

    # Enable scissor mode to clip all rendering within content rectangle boundaries
    # This creates a rendering viewport that prevents graphics from drawing outside the border
    rl.begin_scissor_mode(
      int(self._content_rect.x),
      int(self._content_rect.y),
      int(self._content_rect.width),
      int(self._content_rect.height)
    )

    # Render the base camera view
    super()._render(self._content_rect)

    # Draw all UI overlays
    self._model_renderer.render(self._content_rect)

    # Fade out bottom of overlays for looks
    rl.draw_texture_ex(self._fade_texture, rl.Vector2(self._content_rect.x, self._content_rect.y), 0.0, 1.0, rl.WHITE)

    alert_to_render, not_animating_out = self._alert_renderer.will_render()

    # Hide DMoji when disengaged unless AlwaysOnDM is enabled
    should_draw_dmoji = (not self._hud_renderer.drawing_top_icons() and
                         (ui_state.status != UIStatus.DISENGAGED or ui_state.always_on_dm))
    self._driver_state_renderer.set_should_draw(should_draw_dmoji)
    self._driver_state_renderer.set_position(self._rect.x + 16, self._rect.y + 10)
    self._driver_state_renderer.render()

    self._hud_renderer.set_can_draw_top_icons(alert_to_render is None)
    self._hud_renderer.set_wheel_critical_icon(alert_to_render is not None and not not_animating_out and
                                               alert_to_render.visual_alert == car.CarControl.HUDControl.VisualAlert.steerRequired)
    self._alert_renderer.render(self._content_rect)
    self._hud_renderer.render(self._content_rect)

    # Draw fake rounded border
    rl.draw_rectangle_rounded_lines_ex(self._content_rect, 0.2 * 1.02, 10, 50, rl.BLACK)

    # End clipping region
    rl.end_scissor_mode()

    # Blinker / brake edge glow (drawn over the camera area edges, under the ball/bookmark)
    self._draw_signal_edges()

    # Lead vehicle speed chip (top-right, only while a lead is tracked)
    self._draw_lead_speed()

    # Custom UI extension point - add custom overlays here
    # Use self._content_rect for positioning within camera bounds
    self._confidence_ball.render(self.rect)

    self._bookmark_icon.render(self.rect)

  def _draw_signal_edges(self):
    # Param is re-read about once a second; any failure keeps the default (on).
    now = rl.get_time()
    if now - self._edge_glow_checked_at > 1.0:
      self._edge_glow_checked_at = now
      try:
        self._edge_glow_enabled = self._edge_glow_params.get_bool("BlinkerBrakeEdgeGlow")
      except Exception:
        self._edge_glow_enabled = True
    if not self._edge_glow_enabled:
      return

    sm = ui_state.sm
    if sm.recv_frame["carState"] < ui_state.started_frame:
      return
    cs = sm['carState']

    r = self._content_rect
    x, y, w, h = int(r.x), int(r.y), int(r.width), int(r.height)
    d = EDGE_GLOW_DEPTH
    self._draw_blinker_edge("left", cs.leftBlinker, now, x, y, w, h, d)
    self._draw_blinker_edge("right", cs.rightBlinker, now, x, y, w, h, d)
    if cs.brakePressed or cs.aEgo <= EDGE_GLOW_BRAKE_AEGO:
      rl.draw_rectangle_gradient_v(x, y, w, d, EDGE_GLOW_RED, EDGE_GLOW_CLEAR)
      rl.draw_rectangle_gradient_v(x, y + h - d, w, d, EDGE_GLOW_CLEAR, EDGE_GLOW_RED)

  def _draw_blinker_edge(self, side: str, active: bool, now: float, x: int, y: int, w: int, h: int, d: int):
    st = self._blinker_anim[side]
    if active:
      if st["t0"] is None:
        st["t0"] = now
      st["off_t"] = None
      t_ref, scale = now, 1.0
    else:
      if st["t0"] is None:
        return
      if st["off_t"] is None:
        st["off_t"] = now
      dt = now - st["off_t"]
      if dt >= EDGE_GLOW_RELEASE:
        st["t0"] = None
        st["off_t"] = None
        return
      t_ref, scale = st["off_t"], 1.0 - dt / EDGE_GLOW_RELEASE

    phase = (t_ref - st["t0"]) % EDGE_GLOW_BLINK_PERIOD
    # Wavefront travels centre -> ends with an ease-out cubic. It overshoots to 1.22 so
    # that, once arrived, the whole edge (u up to 1.0) is fully lit behind the soft edge.
    p = min(phase / EDGE_GLOW_BLINK_EXPAND, 1.0)
    front = 1.22 * (1.0 - (1.0 - p) ** 3)
    # Cycle envelope: full brightness until HOLD_END, then a smoothstep fade to the period end.
    if phase <= EDGE_GLOW_BLINK_HOLD_END:
      env = 1.0
    else:
      q = (phase - EDGE_GLOW_BLINK_HOLD_END) / (EDGE_GLOW_BLINK_PERIOD - EDGE_GLOW_BLINK_HOLD_END)
      env = 1.0 - q * q * (3.0 - 2.0 * q)
    env *= scale
    if env <= 0.01 or front <= 0.0:
      return

    seg_h = h / EDGE_GLOW_SEGMENTS
    half = h / 2.0
    for i in range(EDGE_GLOW_SEGMENTS):
      sy = y + i * seg_h
      u = abs((sy + seg_h / 2.0) - (y + half)) / half  # 0 at centre, 1 at the ends
      # Lit behind the wavefront, with a soft 0.22-wide leading edge.
      b = max(0.0, min(1.0, (front - u) / 0.22))
      if b <= 0.01:
        continue
      col = _amber_at(u)
      a = b * env
      for depth_mul, layer_alpha in EDGE_GLOW_LAYERS:
        alpha = int(255 * a * layer_alpha)
        if alpha <= 0:
          continue
        c_edge = rl.Color(col[0], col[1], col[2], alpha)
        depth = int(d * depth_mul)
        if side == "left":
          rl.draw_rectangle_gradient_h(x, int(sy), depth, int(seg_h) + 1, c_edge, EDGE_GLOW_CLEAR)
        else:
          rl.draw_rectangle_gradient_h(x + w - depth, int(sy), depth, int(seg_h) + 1, EDGE_GLOW_CLEAR, c_edge)

  def _draw_lead_speed(self):
    sm = ui_state.sm
    if sm.recv_frame["radarState"] < ui_state.started_frame:
      return
    lead = sm['radarState'].leadOne
    now = rl.get_time()

    if lead.status:
      raw = max(0.0, lead.vLead)
      if self._lead_smooth_ms is None or self._lead_seen_at is None or now - self._lead_seen_at > LEAD_SPEED_HOLD:
        # Fresh acquisition (or re-acquisition after a real gap): start from the raw value.
        self._lead_smooth_ms = raw
        self._lead_shown_kmh = int(round(raw * 3.6))
        self._lead_updated_at = now
      else:
        dt = now - self._lead_prev_at if self._lead_prev_at is not None else 0.0
        if dt > 0.0:
          alpha = 1.0 - math.exp(-dt / LEAD_SPEED_SMOOTH_TAU)
          self._lead_smooth_ms += alpha * (raw - self._lead_smooth_ms)
        if now - self._lead_updated_at >= LEAD_SPEED_UPDATE_INTERVAL:
          self._lead_shown_kmh = int(round(self._lead_smooth_ms * 3.6))
          self._lead_updated_at = now
      self._lead_seen_at = now
    else:
      # Lead lost: hold the last value briefly so the chip doesn't flicker, then hide.
      if self._lead_seen_at is None or now - self._lead_seen_at > LEAD_SPEED_HOLD:
        self._lead_smooth_ms = None
        self._lead_shown_kmh = None
        self._lead_seen_at = None
        self._lead_prev_at = now
        return
    self._lead_prev_at = now

    if self._lead_shown_kmh is None:
      return
    num = str(self._lead_shown_kmh)
    unit = "km/h"
    num_size = measure_text_cached(self._font_bold, num, LEAD_SPEED_NUM_SIZE)
    unit_size = measure_text_cached(self._font_medium, unit, LEAD_SPEED_UNIT_SIZE)
    pad_x, pad_y, gap = 20, 10, 8
    chip_w = pad_x * 2 + num_size.x + gap + unit_size.x
    chip_h = pad_y * 2 + LEAD_SPEED_NUM_SIZE
    r = self._content_rect
    cx = r.x + r.width - chip_w - LEAD_SPEED_MARGIN
    cy = r.y + LEAD_SPEED_MARGIN
    chip = rl.Rectangle(cx, cy, chip_w, chip_h)
    rl.draw_rectangle_rounded(chip, 0.35, 8, LEAD_SPEED_BG)
    rl.draw_rectangle_rounded_lines_ex(chip, 0.35, 8, 2, LEAD_SPEED_BORDER)
    tx = cx + pad_x
    rl.draw_text_ex(self._font_bold, num, rl.Vector2(tx, cy + pad_y - 4), LEAD_SPEED_NUM_SIZE, 0, rl.WHITE)
    unit_y = cy + pad_y + LEAD_SPEED_NUM_SIZE - LEAD_SPEED_UNIT_SIZE - 6
    rl.draw_text_ex(self._font_medium, unit, rl.Vector2(tx + num_size.x + gap, unit_y), LEAD_SPEED_UNIT_SIZE, 0, LEAD_SPEED_UNIT_COLOR)

  def _switch_stream_if_needed(self, sm):
    if sm['selfdriveState'].experimentalMode and WIDE_CAM in self.available_streams:
      v_ego = sm['carState'].vEgo
      if v_ego < WIDE_CAM_MAX_SPEED:
        target = WIDE_CAM
      elif v_ego > ROAD_CAM_MIN_SPEED:
        target = ROAD_CAM
      else:
        # Hysteresis zone - keep current stream
        target = self.stream_type
    else:
      target = ROAD_CAM

    if self.stream_type != target:
      self.switch_stream(target)

  def _update_calibration(self):
    # Update device camera if not already set
    sm = ui_state.sm
    if not self.device_camera and sm.seen['roadCameraState'] and sm.seen['deviceState']:
      self.device_camera = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]

    # Check if live calibration data is available and valid
    if not (sm.updated["liveCalibration"] and sm.valid['liveCalibration']):
      return

    calib = sm['liveCalibration']
    if len(calib.rpyCalib) != 3 or calib.calStatus != CALIBRATED:
      return

    # Update view_from_calib matrix
    device_from_calib = rot_from_euler(calib.rpyCalib)
    self.view_from_calib = view_frame_from_device_frame @ device_from_calib

    # Update wide calibration if available
    if hasattr(calib, 'wideFromDeviceEuler') and len(calib.wideFromDeviceEuler) == 3:
      wide_from_device = rot_from_euler(calib.wideFromDeviceEuler)
      self.view_from_wide_calib = view_frame_from_device_frame @ wide_from_device @ device_from_calib

  def _calc_frame_matrix(self, rect: rl.Rectangle) -> np.ndarray:
    cache_key = (
      ui_state.sm.recv_frame['liveCalibration'],
      int(self._content_rect.width),
      int(self._content_rect.height),
      self.stream_type,
      round(ui_state.sm['carState'].vEgo, 1),
    )

    if cache_key == self._matrix_cache_key and self._cached_matrix is not None:
      return self._cached_matrix

    # Get camera configuration
    device_camera = self.device_camera or DEFAULT_DEVICE_CAMERA
    is_wide_camera = self.stream_type == WIDE_CAM
    intrinsic = device_camera.ecam.intrinsics if is_wide_camera else device_camera.fcam.intrinsics
    calibration = self.view_from_wide_calib if is_wide_camera else self.view_from_calib
    if is_wide_camera:
      zoom = 0.7 * 1.5
    else:
      zoom = np.interp(ui_state.sm['carState'].vEgo, [10, 30], [0.8, 1.0])

    # Calculate transforms for vanishing point
    inf_point = np.array([1000.0, 0.0, 0.0])
    calib_transform = intrinsic @ calibration
    kep = calib_transform @ inf_point

    # Calculate center points and dimensions
    w, h = self._content_rect.width, self._content_rect.height
    cx, cy = intrinsic[0, 2], intrinsic[1, 2]

    # Calculate max allowed offsets with margins
    margin = 5
    max_x_offset = cx * zoom - w / 2 - margin
    max_y_offset = cy * zoom - h / 2 - margin

    # Calculate and clamp offsets to prevent out-of-bounds issues
    try:
      if abs(kep[2]) > 1e-6:
        x_offset = np.clip((kep[0] / kep[2] - cx) * zoom, -max_x_offset, max_x_offset)
        y_offset = np.clip((kep[1] / kep[2] - cy) * zoom + CAM_Y_OFFSET, -max_y_offset, max_y_offset)
      else:
        x_offset, y_offset = 0, 0
    except (ZeroDivisionError, OverflowError):
      x_offset, y_offset = 0, 0

    # Cache the computed transformation matrix to avoid recalculations
    self._matrix_cache_key = cache_key
    self._cached_matrix = np.array([
      [zoom * 2 * cx / w, 0, -x_offset / w * 2],
      [0, zoom * 2 * cy / h, -y_offset / h * 2],
      [0, 0, 1.0]
    ])

    # built without rect.x/y so cache stays hot during scroll. ModelRenderer adds offset at draw time
    video_transform = np.array([
      [zoom, 0.0, (w / 2 - x_offset) - (cx * zoom)],
      [0.0, zoom, (h / 2 - y_offset) - (cy * zoom)],
      [0.0, 0.0, 1.0]
    ])
    self._model_renderer.set_transform(video_transform @ calib_transform)

    return self._cached_matrix

  def show_event(self):
    if gui_app.sunnypilot_ui():
      ui_state.reset_onroad_sleep_timer(OnroadTimerStatus.RESUME)

  def hide_event(self):
    if gui_app.sunnypilot_ui():
      ui_state.reset_onroad_sleep_timer(OnroadTimerStatus.PAUSE)


if __name__ == "__main__":
  gui_app.init_window("OnRoad Camera View")
  road_camera_view = AugmentedRoadView(lambda: None, stream_type=ROAD_CAM)
  print("***press space to switch camera view***")
  try:
    for _ in gui_app.render():
      ui_state.update()
      if rl.is_key_released(rl.KeyboardKey.KEY_SPACE):
        if WIDE_CAM in road_camera_view.available_streams:
          stream = ROAD_CAM if road_camera_view.stream_type == WIDE_CAM else WIDE_CAM
          road_camera_view.switch_stream(stream)
      road_camera_view.render(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
  finally:
    road_camera_view.close()

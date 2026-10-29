from __future__ import annotations
import math

import numpy as np
import pyray as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

RADAR_TO_CAMERA = 1.52
TARGET_WIDTH = 1.85
TARGET_HEIGHT = 1.50
CAMERA_HEIGHT_DEFAULT = 1.22
MIN_DREL = 0.8
MAX_DREL = 110.0
MAX_LATERAL = 14.0
MAX_TARGETS = 16

NEAR_DISTANCE = 20.0
MID_DISTANCE = 45.0

NEAR_COLOR = rl.Color(255, 72, 72, 255)
MID_COLOR = rl.Color(255, 196, 48, 255)
FAR_COLOR = rl.Color(64, 210, 255, 255)
NO_DATA_COLOR = rl.Color(170, 180, 185, 255)


class RadarTrackRenderer:
  def __init__(self):
    self._transform: np.ndarray | None = None
    self._rect = rl.Rectangle()
    self._camera_height = CAMERA_HEIGHT_DEFAULT
    self._font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_bold = gui_app.font(FontWeight.BOLD)

  def set_transform(self, transform: np.ndarray) -> None:
    self._transform = transform.astype(np.float32)

  def render(self, rect: rl.Rectangle) -> None:
    self._rect = rect
    sm = ui_state.sm

    if not sm.seen["radarTracks"]:
      self._draw_status("RADAR WAIT", 0, NO_DATA_COLOR)
      return

    radar = sm["radarTracks"]
    valid = sm.valid["radarTracks"]
    points = list(radar.points)

    error_label = self._error_label(radar)
    if not valid or error_label is not None:
      self._draw_status(error_label or "RADAR INVALID", len(points), NO_DATA_COLOR)
      return

    if sm.valid["extrinsicsCalibration"] and len(sm["extrinsicsCalibration"].height):
      self._camera_height = float(sm["extrinsicsCalibration"].height[0])

    if not points or self._transform is None or ui_state.sm.recv_frame["radarTracks"] < ui_state.started_frame:
      self._draw_status("RADAR ACTIVE  0 TARGETS", 0, NO_DATA_COLOR)
      return

    v_ego = float(sm["carState"].vEgo) if sm.valid["carState"] else 0.0
    targets = sorted((p for p in points if math.isfinite(float(p.dRel)) and math.isfinite(float(p.yRel))),
                     key=lambda p: float(p.dRel))[:MAX_TARGETS]

    # Draw far targets first so nearby, more important targets stay visible on top.
    for point in reversed(targets):
      self._draw_target(point, v_ego)

    target_word = "TARGET" if len(targets) == 1 else "TARGETS"
    self._draw_status(f"RADAR ACTIVE  {len(targets)} {target_word}", len(targets), rl.WHITE)

  def _draw_target(self, point, v_ego: float) -> None:
    d_rel = float(point.dRel)
    y_rel = float(point.yRel)
    v_rel = float(point.vRel)

    if not (MIN_DREL <= d_rel <= MAX_DREL) or abs(y_rel) > MAX_LATERAL:
      return

    box = self._project_box(d_rel, y_rel)
    if box is None:
      return

    color = self._distance_color(d_rel)
    fill = rl.Color(color.r, color.g, color.b, 32)
    rl.draw_rectangle_rounded(box, 0.08, 5, fill)
    rl.draw_rectangle_rounded_lines_ex(box, 0.08, 5, 3.0, color)

    speed_scale = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    distance_scale = 1.0 if ui_state.is_metric else 3.28084
    distance_unit = "m" if ui_state.is_metric else "ft"
    speed_unit = "km/h" if ui_state.is_metric else "mph"
    lead_speed = max(0.0, v_ego + v_rel) * speed_scale
    label = f"#{int(point.trackId)} {d_rel * distance_scale:.0f}{distance_unit} {v_rel * speed_scale:+.0f} {lead_speed:.0f}{speed_unit}"
    self._draw_label(box, label, color)

  def _project_box(self, d_rel: float, y_rel: float) -> rl.Rectangle | None:
    x = d_rel + RADAR_TO_CAMERA
    y = -y_rel  # Radar y is left-positive; camera y is right-positive.
    half_width = TARGET_WIDTH / 2.0
    z_bottom = self._camera_height
    z_top = z_bottom - TARGET_HEIGHT
    corners = [
      self._project(x, y - half_width, z_bottom),
      self._project(x, y + half_width, z_bottom),
      self._project(x, y - half_width, z_top),
      self._project(x, y + half_width, z_top),
    ]
    if any(corner is None for corner in corners):
      return None

    screen = np.asarray(corners, dtype=np.float32)
    left, right = float(screen[:, 0].min()), float(screen[:, 0].max())
    top, bottom = float(screen[:, 1].min()), float(screen[:, 1].max())
    if right < self._rect.x or left > self._rect.x + self._rect.width or bottom < self._rect.y or top > self._rect.y + self._rect.height:
      return None

    max_width = max(14.0, self._rect.width * 0.8)
    max_height = max(18.0, self._rect.height * 0.8)
    width = float(np.clip(right - left, 14.0, max_width))
    height = float(np.clip(bottom - top, 18.0, max_height))
    center_x, center_y = (left + right) / 2.0, (top + bottom) / 2.0
    return rl.Rectangle(center_x - width / 2.0, center_y - height / 2.0, width, height)

  def _project(self, x: float, y: float, z: float) -> tuple[float, float] | None:
    if self._transform is None:
      return None
    projected = self._transform @ np.array([x, y, z], dtype=np.float32)
    if projected[2] <= 1e-5:
      return None
    return float(projected[0] / projected[2]), float(projected[1] / projected[2])

  def _draw_label(self, box: rl.Rectangle, text: str, color: rl.Color) -> None:
    font_size = 24
    text_size = measure_text_cached(self._font, text, font_size)
    padding_x, padding_y = 7, 3
    label_width = text_size.x + 2 * padding_x
    label_height = text_size.y + 2 * padding_y
    x = float(np.clip(box.x, self._rect.x + 4, self._rect.x + self._rect.width - label_width - 4))
    y = box.y - label_height - 5
    if y < self._rect.y + 4:
      y = box.y + 5
    y = float(np.clip(y, self._rect.y + 4, self._rect.y + self._rect.height - label_height - 4))

    label_rect = rl.Rectangle(x, y, label_width, label_height)
    rl.draw_rectangle_rounded(label_rect, 0.35, 6, rl.Color(0, 0, 0, 190))
    rl.draw_rectangle_rounded_lines_ex(label_rect, 0.35, 6, 1.5, color)
    rl.draw_text_ex(self._font, text, rl.Vector2(x + padding_x, y + padding_y), font_size, 0, rl.WHITE)

  def _draw_status(self, title: str, count: int, color: rl.Color) -> None:
    panel_width, panel_height = 392, 80
    x = self._rect.x + self._rect.width - panel_width - 28
    y = self._rect.y + 250
    panel = rl.Rectangle(x, y, panel_width, panel_height)
    rl.draw_rectangle_rounded(panel, 0.18, 8, rl.Color(0, 0, 0, 180))
    rl.draw_rectangle_rounded_lines_ex(panel, 0.18, 8, 2.0, rl.Color(255, 255, 255, 70))

    rl.draw_text_ex(self._font_bold, title, rl.Vector2(x + 14, y + 7), 25, 0, color)

    legend = [("<20m", NEAR_COLOR), ("20-45m", MID_COLOR), (">45m", FAR_COLOR)]
    for legend_x, (label, legend_color) in zip((x + 14, x + 134, x + 266), legend, strict=True):
      rl.draw_rectangle_rounded(rl.Rectangle(legend_x, y + 51, 13, 13), 0.2, 4, legend_color)
      rl.draw_text_ex(self._font, label, rl.Vector2(legend_x + 19, y + 48), 20, 0, rl.Color(230, 235, 238, 255))

  @staticmethod
  def _distance_color(d_rel: float) -> rl.Color:
    if d_rel <= NEAR_DISTANCE:
      return NEAR_COLOR
    if d_rel <= MID_DISTANCE:
      return MID_COLOR
    return FAR_COLOR

  @staticmethod
  def _error_label(radar) -> str | None:
    errors = radar.errors
    if errors.canError:
      return "RADAR CAN ERROR"
    if errors.radarFault:
      return "RADAR FAULT"
    if errors.wrongConfig:
      return "RADAR CONFIG"
    if errors.radarUnavailableTemporary:
      return "RADAR TEMPORARILY UNAVAILABLE"
    return None

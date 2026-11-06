from __future__ import annotations
import math

import numpy as np
import pyray as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

RADAR_TO_CAMERA = 1.52
TARGET_HEIGHT = 1.50
TARGET_MARKER_HALF_WIDTH = 9.0
TARGET_MARKER_HEIGHT = 16.0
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
      return

    v_ego = float(sm["carState"].vEgo) if sm.valid["carState"] else 0.0
    targets = sorted((p for p in points if math.isfinite(float(p.dRel)) and math.isfinite(float(p.yRel))),
                     key=lambda p: float(p.dRel))[:MAX_TARGETS]

    # Draw far targets first so nearby, more important targets stay visible on top.
    for point in reversed(targets):
      self._draw_target(point, v_ego)

  def _draw_target(self, point, v_ego: float) -> None:
    d_rel = float(point.dRel)
    y_rel = float(point.yRel)
    v_rel = float(point.vRel)

    if not (MIN_DREL <= d_rel <= MAX_DREL) or abs(y_rel) > MAX_LATERAL:
      return

    marker = self._project_marker(d_rel, y_rel)
    if marker is None:
      return

    color = self._distance_color(d_rel)
    self._draw_marker(marker, color)

    speed_scale = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    distance_scale = 1.0 if ui_state.is_metric else 3.28084
    distance_unit = "m" if ui_state.is_metric else "ft"
    speed_unit = "km/h" if ui_state.is_metric else "mph"
    lead_speed = max(0.0, v_ego + v_rel) * speed_scale
    label = f"#{int(point.trackId)} {d_rel * distance_scale:.0f}{distance_unit} {v_rel * speed_scale:+.0f} {lead_speed:.0f}{speed_unit}"
    self._draw_label(marker, label)

  def _project_marker(self, d_rel: float, y_rel: float) -> rl.Vector2 | None:
    center = self._project(d_rel + RADAR_TO_CAMERA, -y_rel, self._camera_height - TARGET_HEIGHT / 2.0)
    if center is None:
      return None

    x, y = center
    if not (self._rect.x <= x <= self._rect.x + self._rect.width and
            self._rect.y <= y <= self._rect.y + self._rect.height):
      return None
    return rl.Vector2(x, y)

  def _project(self, x: float, y: float, z: float) -> tuple[float, float] | None:
    if self._transform is None:
      return None
    projected = self._transform @ np.array([x, y, z], dtype=np.float32)
    if projected[2] <= 1e-5:
      return None
    return float(projected[0] / projected[2]), float(projected[1] / projected[2])

  @staticmethod
  def _draw_marker(pos: rl.Vector2, color: rl.Color) -> None:
    half_width = TARGET_MARKER_HALF_WIDTH
    height = TARGET_MARKER_HEIGHT
    marker = [(pos.x, pos.y - height / 2.0), (pos.x + half_width, pos.y + height / 2.0),
              (pos.x - half_width, pos.y + height / 2.0)]
    shadow = [(pos.x, pos.y - height / 2.0 - 2.0), (pos.x + half_width + 2.0, pos.y + height / 2.0 + 2.0),
              (pos.x - half_width - 2.0, pos.y + height / 2.0 + 2.0)]
    rl.draw_triangle_fan(shadow, len(shadow), rl.Color(0, 0, 0, 170))
    rl.draw_triangle_fan(marker, len(marker), color)

  def _draw_label(self, pos: rl.Vector2, text: str) -> None:
    font_size = 18
    text_size = measure_text_cached(self._font, text, font_size)
    x = float(np.clip(pos.x + TARGET_MARKER_HALF_WIDTH + 5.0,
                      self._rect.x + 4.0, self._rect.x + self._rect.width - text_size.x - 4.0))
    y = float(np.clip(pos.y - text_size.y / 2.0,
                      self._rect.y + 4.0, self._rect.y + self._rect.height - text_size.y - 4.0))
    rl.draw_text_ex(self._font, text, rl.Vector2(x + 1.0, y + 1.0), font_size, 0, rl.Color(0, 0, 0, 200))
    rl.draw_text_ex(self._font, text, rl.Vector2(x, y), font_size, 0, rl.WHITE)

  def _draw_status(self, title: str, count: int, color: rl.Color) -> None:
    font_size = 25
    panel_width = float(np.clip(measure_text_cached(self._font_bold, title, font_size).x + 28.0, 180.0,
                                self._rect.width - 28.0))
    panel_height = 44
    x = self._rect.x + self._rect.width - panel_width - 28
    y = self._rect.y + 250
    panel = rl.Rectangle(x, y, panel_width, panel_height)
    rl.draw_rectangle_rounded(panel, 0.18, 8, rl.Color(0, 0, 0, 180))
    rl.draw_rectangle_rounded_lines_ex(panel, 0.18, 8, 2.0, rl.Color(255, 255, 255, 70))

    rl.draw_text_ex(self._font_bold, title, rl.Vector2(x + 14, y + 8), font_size, 0, color)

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

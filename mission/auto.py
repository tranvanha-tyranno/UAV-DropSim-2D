"""
mission/auto.py -- Bộ điều khiển TỰ ĐỘNG cho UAV.

Mục tiêu:
  - UAV đi theo line trắng ở đoạn đầu để vào vùng thả.
  - Sau đó dùng camera để quét ziczac, tìm các vòng màu và thả đủ 5 bóng.

Các cổng được dùng:
  - vision.read()         -> ảnh camera hiện tại (ndarray RGB)
  - drone.get_telemetry() -> Telemetry(y_m, x_m, balls_left, dropped_count)
  - drone.command(cmd)    -> gửi HighLevelCommand

Luồng chính của policy():
  1. Hiệu chuẩn sai số hướng bằng một bước đi thử và telemetry thật.
  2. Nếu có dropper đang nằm đúng trên vòng chưa thả thì ưu tiên DROP.
  3. Nếu camera thấy vòng màu thì bay tới vòng đó.
  4. Nếu còn line trắng thì bám line để tiến vào vùng nhiệm vụ.
  5. Nếu mất line thì quét ziczac để mở rộng vùng tìm kiếm.

Lưu ý:
  - Mỗi lệnh MOVE bị engine giới hạn tối đa 0.5m.
  - Sai số hướng ẩn không được đọc trực tiếp, mà được bù bằng góc hiệu chuẩn.
  - Khi đã thả đủ 5 bóng hoặc hết bóng, controller trả NONE để kết thúc.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import numpy as np
import world
from drone.api import DroneAPI
from mission.command import HighLevelCommand
from mission.controller import Controller
from mission.loader import Mission
from vision.api import VisionAPI

ACT_EVERY = 4   # số tick giữa 2 hành động (để xem cho rõ)
TARGET_COUNT = world.N_DROPPERS
SCAN_WIDTH_M = 2.6
SCAN_FORWARD_M = 5.8
SCAN_ROW_STEP_M = 0.8


class AutoController(Controller):
    name = "auto"
    prompt = "[AUTO] "

    def __init__(self, vision: VisionAPI, drone: DroneAPI):
        super().__init__()
        self.vision = vision
        self.drone = drone
        self.mission = Mission.load()
        self._cooldown = 0
        self.done = False
        self._calib_from: Optional[Tuple[float, float]] = None
        self._bias_rad = 0.0
        self._calibrated = False
        self._target_pos: Optional[Tuple[float, float]] = None
        self._phase = "line"
        self._line_lost_ticks = 0
        self._scan_anchor: Optional[Tuple[float, float]] = None
        self._scan_points: List[Tuple[float, float]] = []
        self._scan_idx = 0
        self.message = "AUTO mission: tha bong het 5 o"

    def _calibrate_or_move(self, telemetry) -> Optional[HighLevelCommand]:
        """Đi thử 1 bước, đo drift thật qua telemetry để suy ra sai số hướng."""
        if self._calibrated:
            return None
        if self._calib_from is None:
            self._calib_from = (telemetry.y_m, telemetry.x_m)
            self.message = "Dang hieu chuan sai so huong..."
            return HighLevelCommand.move(world.MAX_STEP_M, 0.0)

        y0, x0 = self._calib_from
        dy = telemetry.y_m - y0
        dx = telemetry.x_m - x0
        if math.hypot(dy, dx) > 1e-6:
            self._bias_rad = math.atan2(dx, dy)
        self._calibrated = True
        self.message = f"Da hieu chuan: {math.degrees(self._bias_rad):+.2f} deg"
        return None

    def _move_to(self, telemetry, y_m: float, x_m: float) -> HighLevelCommand:
        """Tạo lệnh body-frame sao cho vector thật đi về tọa độ world mong muốn."""
        dy = y_m - telemetry.y_m
        dx = x_m - telemetry.x_m
        dist = math.hypot(dy, dx)
        if dist <= 1e-6:
            return HighLevelCommand.move(0.0, 0.0)

        step = min(world.MAX_STEP_M, dist)
        wy = dy * step / dist
        wx = dx * step / dist

        c = math.cos(self._bias_rad)
        s = math.sin(self._bias_rad)
        cmd_dy = c * wy + s * wx
        cmd_dx = -s * wy + c * wx
        return HighLevelCommand.move(cmd_dy, cmd_dx)

    @staticmethod
    def _components(mask: np.ndarray, min_pixels: int = 120) -> List[Dict[str, float]]:
        """Tách connected components đơn giản cho các vùng màu mục tiêu."""
        h, w = mask.shape
        seen = np.zeros(mask.shape, dtype=bool)
        ys, xs = np.nonzero(mask)
        comps: List[Dict[str, float]] = []

        for y0, x0 in zip(ys, xs):
            if seen[y0, x0]:
                continue

            stack = [(int(y0), int(x0))]
            seen[y0, x0] = True
            count = 0
            sum_y = 0
            sum_x = 0
            min_y = max_y = int(y0)
            min_x = max_x = int(x0)

            while stack:
                y, x = stack.pop()
                count += 1
                sum_y += y
                sum_x += x
                min_y = min(min_y, y)
                max_y = max(max_y, y)
                min_x = min(min_x, x)
                max_x = max(max_x, x)

                for ny, nx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                    if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        stack.append((ny, nx))

            if count >= min_pixels:
                comps.append({
                    "cx": sum_x / count,
                    "cy": sum_y / count,
                    "pixels": float(count),
                    "w": float(max_x - min_x + 1),
                    "h": float(max_y - min_y + 1),
                })
        return comps

    def _detect_line(self, frame) -> Optional[Dict[str, float]]:
        """Tìm đoạn line trắng hẹp trong camera để bám ở pha đầu."""
        rgb = frame.astype(np.int16)
        r = rgb[:, :, 0]
        g = rgb[:, :, 1]
        b = rgb[:, :, 2]
        mask = (r > 220) & (g > 220) & (b > 220)

        h, w = frame.shape[:2]
        center_x = (w - 1) / 2.0
        candidates = []
        for comp in self._components(mask, min_pixels=40):
            if comp["h"] < 55:
                continue
            if comp["w"] > 45:
                continue
            offset_m = (comp["cx"] - center_x) / world.SCALE
            comp["offset_m"] = offset_m
            candidates.append(comp)

        if not candidates:
            return None
        return max(candidates, key=lambda c: c["h"])

    def _detect_targets(self, telemetry, frame) -> List[Dict[str, float]]:
        """Nhận diện các vòng còn màu trong frame và đổi sang tọa độ world."""
        rgb = frame.astype(np.int16)
        r = rgb[:, :, 0]
        g = rgb[:, :, 1]
        b = rgb[:, :, 2]
        masks = [
            ("red", (r > 150) & (g < 120) & (b < 120), 0.50),
            ("yellow", (r > 180) & (g > 140) & (b < 120), 0.30),
            ("blue", (r < 120) & (g > 60) & (g < 170) & (b > 150), 0.20),
        ]

        h, w = frame.shape[:2]
        center_x = (w - 1) / 2.0
        center_y = (h - 1) / 2.0
        detections: List[Dict[str, float]] = []

        for color, mask, radius_m in masks:
            for comp in self._components(mask):
                rx = (comp["cx"] - center_x) / world.SCALE
                ry = (center_y - comp["cy"]) / world.SCALE
                wy = telemetry.y_m + ry
                wx = telemetry.x_m + rx
                if wy < 7.2 or wy > 13.6 or abs(wx) > 3.2:
                    continue
                comp.update({
                    "color": color,
                    "radius_m": radius_m,
                    "y_m": wy,
                    "x_m": wx,
                    "image_dist": math.hypot(rx, ry),
                })
                detections.append(comp)
        return detections

    def _pick_detection(self, detections: List[Dict[str, float]]) -> Dict[str, float]:
        if self._target_pos is None:
            return min(detections, key=lambda d: d["image_dist"])
        ty, tx = self._target_pos
        return min(detections, key=lambda d: math.hypot(d["y_m"] - ty, d["x_m"] - tx))

    def _follow_line_command(self, telemetry, frame) -> Optional[HighLevelCommand]:
        line = self._detect_line(frame)
        if line is None:
            self._line_lost_ticks += 1
            if self._line_lost_ticks >= 2:
                self._phase = "scan"
                self._start_scan(telemetry)
                return None
            return self._move_to(telemetry, telemetry.y_m + 0.35, telemetry.x_m)

        self._line_lost_ticks = 0
        # offset_m > 0 nghĩa là line đang ở bên phải ảnh, UAV cần dịch phải.
        dx_correction = max(-0.18, min(0.18, line["offset_m"] * 0.9))
        self.message = f"Bom line: lech {line['offset_m']:+.2f}m"
        return self._move_to(
            telemetry,
            telemetry.y_m + 0.45,
            telemetry.x_m + dx_correction,
        )

    def _start_scan(self, telemetry) -> None:
        self._scan_anchor = (telemetry.y_m, telemetry.x_m)
        self._scan_points = self._build_scan_points(telemetry.y_m, telemetry.x_m)
        self._scan_idx = 0
        self.message = "Het line, bat dau scan ziczac"

    @staticmethod
    def _build_scan_points(start_y: float, center_x: float) -> List[Tuple[float, float]]:
        """Quét ziczac theo vùng trước mặt, không dùng góc/vị trí sẵn của từng ô."""
        points = [(start_y, center_x)]
        rows = int(math.ceil(SCAN_FORWARD_M / SCAN_ROW_STEP_M))
        for row in range(rows + 1):
            y = start_y + row * SCAN_ROW_STEP_M
            left = center_x - SCAN_WIDTH_M
            right = center_x + SCAN_WIDTH_M
            if row % 2 == 0:
                points.extend([(y, left), (y, right)])
            else:
                points.extend([(y, right), (y, left)])
        return points

    def _next_scan_command(self, telemetry) -> HighLevelCommand:
        if not self._scan_points:
            self._start_scan(telemetry)

        y_m, x_m = self._scan_points[self._scan_idx]
        if math.hypot(y_m - telemetry.y_m, x_m - telemetry.x_m) < 0.18:
            self._scan_idx += 1
            if self._scan_idx >= len(self._scan_points):
                self._start_scan(telemetry)
            y_m, x_m = self._scan_points[self._scan_idx]
        self.message = f"Scan ziczac: diem {self._scan_idx + 1}/{len(self._scan_points)}"
        return self._move_to(telemetry, y_m, x_m)

    def policy(self, telemetry, frame) -> HighLevelCommand:
        """`frame` = ndarray ảnh camera; `telemetry` = Telemetry.

        Thuật toán:
        1. Đi thử 1 bước để suy ra sai số hướng từ telemetry.
        2. Bám line trắng ở đoạn đầu.
        3. Hết line thì quét ziczac trong vùng thả.
        4. Thấy vòng màu thì bay vào vòng đó và thả.
        """
        if telemetry.dropped_count >= TARGET_COUNT or telemetry.balls_left <= 0:
            return HighLevelCommand.none()

        calib_cmd = self._calibrate_or_move(telemetry)
        if calib_cmd is not None:
            return calib_cmd

        dropper = self.drone.suggest_dropper()
        if dropper is not None:
            return HighLevelCommand.drop(dropper)

        detections = self._detect_targets(telemetry, frame)
        if detections:
            target = self._pick_detection(detections)
            self._target_pos = (target["y_m"], target["x_m"])
            self.message = (
                f"Bat {target['color']}: "
                f"({target['y_m']:.2f}, {target['x_m']:.2f})"
            )

        if self._target_pos is not None:
            ty, tx = self._target_pos
            dist = math.hypot(ty - telemetry.y_m, tx - telemetry.x_m)
            if dist < 0.04 and not detections:
                self._target_pos = None
                return self._next_scan_command(telemetry)
            return self._move_to(telemetry, ty, tx)

        if self._phase == "line":
            line_cmd = self._follow_line_command(telemetry, frame)
            if line_cmd is not None:
                return line_cmd

        return self._next_scan_command(telemetry)

    # ═════════════════════════════════════════════════════════════════════════

    def update(self) -> None:
        if self.done:
            return
        self._cooldown -= 1
        if self._cooldown > 0:
            return
        self._cooldown = ACT_EVERY

        telem = self.drone.get_telemetry()
        cmd = self.policy(telem, self.vision.read())
        before = telem.dropped_count
        self.drone.command(cmd)
        after = self.drone.get_telemetry()
        if cmd.kind.name == "DROP":
            if after.dropped_count > before:
                self._target_pos = None
                self.message = (
                    f"Dropper {cmd.dropper + 1} TRUNG "
                    f"({after.dropped_count}/{TARGET_COUNT})"
                )
            else:
                self.message = f"Dropper {cmd.dropper + 1} truot."
        if cmd.kind.name == "NONE":
            self.done = True
            self.message = f"AUTO xong: da tha {after.dropped_count}/{TARGET_COUNT} o"

    def on_environment_reset(self) -> None:
        self.done = False
        self._cooldown = 0
        self._calib_from = None
        self._bias_rad = 0.0
        self._calibrated = False
        self._target_pos = None
        self._phase = "line"
        self._line_lost_ticks = 0
        self._scan_anchor = None
        self._scan_points = []
        self._scan_idx = 0

    def status_lines(self) -> List[str]:
        telem = self.drone.get_telemetry()
        bias = (
            f"{math.degrees(self._bias_rad):+.2f} deg"
            if self._calibrated else "dang hieu chuan"
        )
        target = "-"
        if self._target_pos is not None:
            target = f"({self._target_pos[0]:.2f},{self._target_pos[1]:.2f})"
        return [
            "Mission: drop_all_5",
            f"  da tha   : {telem.dropped_count}/{TARGET_COUNT}",
            f"  bong con : {telem.balls_left}/{TARGET_COUNT}",
            f"  phase    : {self._phase}",
            f"  lech huong: {bias}",
            f"  target   : {target}",
            ("  >> DONE <<" if self.done else "  dang chay..."),
        ]

#!/usr/bin/env python3
import argparse
import math
import sys
import threading
import time
from dataclasses import dataclass
from queue import Queue, Empty
from typing import Iterable, List, Optional, Tuple

import numpy as np

try:
    import serial  # pyserial
except Exception as exc:  # pragma: no cover
    serial = None  # type: ignore

try:
    import cv2
except Exception:
    cv2 = None  # type: ignore

try:
    from numba import njit  # type: ignore
except Exception:
    def njit(signature_or_function=None, **kwargs):  # fallback decorator
        def wrapper(func):
            return func
        if callable(signature_or_function):
            return signature_or_function
        return wrapper


HEADER_MAGIC = b"\x5A\xA5"
HEADER_LEN_WITHOUT_MAGIC = 13  # timestamp(2) + heading(2) + distance(4) + busy(1) + count(2)
PACKET_BASE_LEN = len(HEADER_MAGIC) + HEADER_LEN_WITHOUT_MAGIC  # 15 bytes
LIDAR_POINT_LEN = 5  # intensity(1) + angle(2) + distance(2)


@dataclass
class LidarPoint:
    intensity: int
    angle_deg: float
    distance_m: float


@dataclass
class SensorPacket:
    timestamp: int
    heading_deg: float
    total_distance_m: float
    busy: bool
    points: List[LidarPoint]


class SerialPacketParser:
    def __init__(self, port: str, baud_rate: int, timeout: float = 0.01) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed. Install with: pip install pyserial")
        self.port = port
        self.baud_rate = baud_rate
        self.timeout = timeout
        self._ser: Optional[serial.Serial] = None  # type: ignore[name-defined]
        self._buffer = bytearray()
        self._lock = threading.Lock()

    def open(self) -> None:
        self._ser = serial.Serial(self.port, self.baud_rate, timeout=self.timeout)  # type: ignore[name-defined]

    def close(self) -> None:
        if self._ser is not None and self._ser.is_open:
            self._ser.close()

    def _read_into_buffer(self) -> None:
        if self._ser is None:
            return
        try:
            data = self._ser.read(4096)
        except Exception:
            data = b""
        if data:
            with self._lock:
                self._buffer.extend(data)

    def _try_extract_packet(self) -> Optional[SensorPacket]:
        with self._lock:
            buf = self._buffer
            # Ensure we have at least the base header
            while True:
                idx = buf.find(HEADER_MAGIC)
                if idx < 0:
                    # Magic not found, keep last 1 byte (in case it's half of magic), drop others
                    if len(buf) > 1:
                        del buf[: len(buf) - 1]
                    return None
                if len(buf) - idx < PACKET_BASE_LEN:
                    # Not enough data for header yet
                    if idx > 0:
                        del buf[:idx]
                    return None
                # Potential header found; parse fields
                start = idx + len(HEADER_MAGIC)
                # Read header fields
                timestamp = int.from_bytes(buf[start : start + 2], byteorder="big", signed=False)
                heading_raw = int.from_bytes(buf[start + 2 : start + 4], byteorder="big", signed=False)
                total_dist_mm = int.from_bytes(buf[start + 4 : start + 8], byteorder="big", signed=False)
                busy_flag = buf[start + 8]
                point_count = int.from_bytes(buf[start + 9 : start + 11], byteorder="big", signed=False)
                total_len = PACKET_BASE_LEN + point_count * LIDAR_POINT_LEN
                if len(buf) - idx < total_len:
                    # Wait for full packet
                    if idx > 0:
                        del buf[:idx]
                    return None
                # We have a full packet
                packet_bytes = bytes(buf[idx : idx + total_len])
                del buf[: idx + total_len]
                # Parse packet_bytes
                # Re-parse from packet_bytes for clarity
                ts = int.from_bytes(packet_bytes[2:4], "big")
                heading_deg = (int.from_bytes(packet_bytes[4:6], "big") / 64.0) % 360.0
                total_distance_m = int.from_bytes(packet_bytes[6:10], "big") / 1000.0  # mm -> m
                busy = packet_bytes[10] != 0
                n = int.from_bytes(packet_bytes[11:13], "big")
                points: List[LidarPoint] = []
                offset = 13
                for _ in range(n):
                    intensity = packet_bytes[offset]
                    angle_deg = (int.from_bytes(packet_bytes[offset + 1 : offset + 3], "big") / 64.0) % 360.0
                    dist_m = (int.from_bytes(packet_bytes[offset + 3 : offset + 5], "big") / 4.0) / 1000.0
                    points.append(LidarPoint(intensity=intensity, angle_deg=angle_deg, distance_m=dist_m))
                    offset += 5
                # Sort points by angle to ensure ordered scan if needed
                points.sort(key=lambda p: p.angle_deg)
                return SensorPacket(
                    timestamp=ts,
                    heading_deg=heading_deg,
                    total_distance_m=total_distance_m,
                    busy=busy,
                    points=points,
                )

    def read_packets(self) -> Iterable[SensorPacket]:
        if self._ser is None:
            self.open()
        while True:
            self._read_into_buffer()
            pkt = self._try_extract_packet()
            if pkt is not None:
                yield pkt
            else:
                # short sleep to avoid busy loop
                time.sleep(0.001)


@njit(cache=True)
def clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else (hi if value > hi else value)


@njit(cache=True)
def world_to_grid(x_m: float, y_m: float, origin_x_cells: int, origin_y_cells: int, resolution_m_per_cell: float) -> Tuple[int, int]:
    gx = origin_x_cells + int(round(x_m / resolution_m_per_cell))
    gy = origin_y_cells - int(round(y_m / resolution_m_per_cell))  # y up -> grid row decreasing
    return gx, gy


@njit(cache=True)
def dda_ray_traverse_and_update(
    grid: np.ndarray,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    free_update: float,
    occ_update: float,
    min_log_odds: float,
    max_log_odds: float,
):
    height, width = grid.shape
    # Clip endpoints to grid bounds
    if x0 < 0:
        x0 = 0
    if x0 >= width:
        x0 = width - 1
    if y0 < 0:
        y0 = 0
    if y0 >= height:
        y0 = height - 1
    if x1 < 0:
        x1 = 0
    if x1 >= width:
        x1 = width - 1
    if y1 < 0:
        y1 = 0
    if y1 >= height:
        y1 = height - 1

    cx = x0
    cy = y0
    dx = x1 - x0
    dy = y1 - y0

    step_x = 0
    step_y = 0
    t_delta_x = 0.0
    t_delta_y = 0.0
    t_max_x = 0.0
    t_max_y = 0.0

    if dx > 0:
        step_x = 1
        t_delta_x = 1.0 / dx
        t_max_x = t_delta_x * 0.5
    elif dx < 0:
        step_x = -1
        t_delta_x = 1.0 / (-dx)
        t_max_x = t_delta_x * 0.5

    if dy > 0:
        step_y = 1
        t_delta_y = 1.0 / dy
        t_max_y = t_delta_y * 0.5
    elif dy < 0:
        step_y = -1
        t_delta_y = 1.0 / (-dy)
        t_max_y = t_delta_y * 0.5

    # Traverse cells until we reach the endpoint cell
    n_iter_safety = (abs(dx) + abs(dy)) + 1
    iters = 0
    while not (cx == x1 and cy == y1):
        # Update current cell as free
        grid[cy, cx] = clamp(grid[cy, cx] + free_update, min_log_odds, max_log_odds)
        if t_max_x < t_max_y:
            cx += step_x
            t_max_x += t_delta_x
        else:
            cy += step_y
            t_max_y += t_delta_y
        iters += 1
        if iters > n_iter_safety:
            break

    # Mark endpoint as occupied
    grid[y1, x1] = clamp(grid[y1, x1] + occ_update, min_log_odds, max_log_odds)


class OccupancyGridMapper:
    def __init__(
        self,
        map_size_m: float = 12.0,
        resolution_cm: float = 1.0,
        log_odds_free: float = -0.4,
        log_odds_occ: float = 0.85,
        log_odds_min: float = -4.0,
        log_odds_max: float = 4.0,
        max_range_m: float = 10.0,
    ) -> None:
        self.map_size_m = map_size_m
        self.resolution_m = resolution_cm / 100.0
        self.width_cells = int(round(map_size_m / self.resolution_m))
        self.height_cells = int(round(map_size_m / self.resolution_m))
        self.origin_x_cells = self.width_cells // 2
        self.origin_y_cells = self.height_cells // 2

        self.log_odds_map = np.zeros((self.height_cells, self.width_cells), dtype=np.float32)
        self.log_odds_free = float(log_odds_free)
        self.log_odds_occ = float(log_odds_occ)
        self.log_odds_min = float(log_odds_min)
        self.log_odds_max = float(log_odds_max)
        self.max_range_m = float(max_range_m)

    def update_with_scan(
        self,
        robot_x_m: float,
        robot_y_m: float,
        robot_theta_rad: float,
        points: List[LidarPoint],
        lidar_mount_deg: float = 0.0,
        min_range_m: float = 0.05,
    ) -> None:
        # Precompute robot grid cell
        rx, ry = world_to_grid(robot_x_m, robot_y_m, self.origin_x_cells, self.origin_y_cells, self.resolution_m)
        # Traverse each ray
        cos_theta = math.cos(robot_theta_rad)
        sin_theta = math.sin(robot_theta_rad)
        mount_rad = math.radians(lidar_mount_deg)
        for p in points:
            if p.distance_m <= min_range_m or p.distance_m > self.max_range_m:
                continue
            beam_world_angle = robot_theta_rad + mount_rad + math.radians(p.angle_deg)
            # Endpoint in world
            ex_m = robot_x_m + p.distance_m * math.cos(beam_world_angle)
            ey_m = robot_y_m + p.distance_m * math.sin(beam_world_angle)
            # Convert to grid
            ex, ey = world_to_grid(ex_m, ey_m, self.origin_x_cells, self.origin_y_cells, self.resolution_m)
            # Skip if completely out of bounds (quick check)
            if ex < 0 and rx < 0:
                continue
            if ex >= self.width_cells and rx >= self.width_cells:
                continue
            if ey < 0 and ry < 0:
                continue
            if ey >= self.height_cells and ry >= self.height_cells:
                continue
            # Update along the ray
            dda_ray_traverse_and_update(
                self.log_odds_map, rx, ry, ex, ey,
                self.log_odds_free, self.log_odds_occ,
                self.log_odds_min, self.log_odds_max,
            )

    def get_probability_map(self) -> np.ndarray:
        # Convert log-odds to probability
        prob = 1.0 - (1.0 / (1.0 + np.exp(self.log_odds_map)))
        return prob.astype(np.float32)

    def to_display_image(self, draw_robot: Optional[Tuple[float, float, float]] = None) -> np.ndarray:
        prob = self.get_probability_map()
        # Occupied = dark, Free = light
        img = (255.0 * (1.0 - prob)).clip(0, 255).astype(np.uint8)
        img = np.stack([img, img, img], axis=2)
        if draw_robot is not None:
            x_m, y_m, theta_rad = draw_robot
            rx, ry = world_to_grid(x_m, y_m, self.origin_x_cells, self.origin_y_cells, self.resolution_m)
            # Draw robot as a small triangle
            self._draw_robot(img, rx, ry, theta_rad)
        return img

    @staticmethod
    def _draw_robot(img: np.ndarray, x: int, y: int, theta: float, size_px: int = 10) -> None:
        h, w, _ = img.shape
        # Triangle points
        p1 = (int(x + size_px * math.cos(theta)), int(y - size_px * math.sin(theta)))
        p2 = (int(x + size_px * math.cos(theta + 2.5)), int(y - size_px * math.sin(theta + 2.5)))
        p3 = (int(x + size_px * math.cos(theta - 2.5)), int(y - size_px * math.sin(theta - 2.5)))
        color = (0, 0, 255)
        cv2.line(img, p1, p2, color, 1)
        cv2.line(img, p2, p3, color, 1)
        cv2.line(img, p3, p1, color, 1)


class CorrelativeScanMatcher:
    def __init__(
        self,
        grid_mapper: OccupancyGridMapper,
        angle_window_deg: float = 2.0,
        angle_step_deg: float = 0.5,
        trans_window_m: float = 0.10,
        trans_step_m: float = 0.02,
        sample_stride: int = 3,
        lidar_mount_deg: float = 0.0,
        min_range_m: float = 0.05,
    ) -> None:
        self.grid_mapper = grid_mapper
        self.angle_window_deg = angle_window_deg
        self.angle_step_deg = angle_step_deg
        self.trans_window_m = trans_window_m
        self.trans_step_m = trans_step_m
        self.sample_stride = max(1, sample_stride)
        self.lidar_mount_deg = lidar_mount_deg
        self.min_range_m = min_range_m

    def refine_pose(
        self,
        x_m: float,
        y_m: float,
        theta_rad: float,
        points: List[LidarPoint],
        max_candidates: int = 10000,
    ) -> Tuple[float, float, float]:
        # Precompute sampled endpoints for initial pose
        sampled_points = points[:: self.sample_stride]
        if len(sampled_points) == 0:
            return x_m, y_m, theta_rad

        occ_prob = self.grid_mapper.get_probability_map()
        origin_x = self.grid_mapper.origin_x_cells
        origin_y = self.grid_mapper.origin_y_cells
        res = self.grid_mapper.resolution_m

        best_score = -1e9
        best_pose = (x_m, y_m, theta_rad)

        angle_offsets = np.arange(-self.angle_window_deg, self.angle_window_deg + 1e-9, self.angle_step_deg)
        trans_offsets = np.arange(-self.trans_window_m, self.trans_window_m + 1e-9, self.trans_step_m)

        # Early cap to avoid excessive loops
        total_candidates = len(angle_offsets) * (len(trans_offsets) ** 2)
        # Adjust stride if too many candidates
        if total_candidates > max_candidates and len(sampled_points) > 30:
            stride = int(math.ceil(len(sampled_points) * total_candidates / max_candidates))
            sampled_points = sampled_points[:: stride]

        mount_rad = math.radians(self.lidar_mount_deg)

        for dtheta_deg in angle_offsets:
            theta_test = theta_rad + math.radians(dtheta_deg)
            cos_t = math.cos(theta_test)
            sin_t = math.sin(theta_test)
            for dx in trans_offsets:
                for dy in trans_offsets:
                    score = 0.0
                    for p in sampled_points:
                        if p.distance_m <= self.min_range_m or p.distance_m > self.grid_mapper.max_range_m:
                            continue
                        a = theta_test + mount_rad + math.radians(p.angle_deg)
                        ex = x_m + dx + p.distance_m * math.cos(a)
                        ey = y_m + dy + p.distance_m * math.sin(a)
                        gx = origin_x + int(round(ex / res))
                        gy = origin_y - int(round(ey / res))
                        if 0 <= gx < occ_prob.shape[1] and 0 <= gy < occ_prob.shape[0]:
                            score += occ_prob[gy, gx]
                    if score > best_score:
                        best_score = score
                        best_pose = (x_m + dx, y_m + dy, theta_test)
        return best_pose


def run(
    port: str,
    baud: int,
    map_size_m: float,
    resolution_cm: float,
    lidar_mount_deg: float,
    enable_scan_matching: bool,
    headless: bool,
    max_range_m: float,
    save_path: Optional[str],
) -> None:
    parser = SerialPacketParser(port=port, baud_rate=baud)
    mapper = OccupancyGridMapper(map_size_m=map_size_m, resolution_cm=resolution_cm, max_range_m=max_range_m)
    matcher = CorrelativeScanMatcher(mapper, lidar_mount_deg=lidar_mount_deg) if enable_scan_matching else None

    # Visualization guard
    if not headless and cv2 is None:
        print("OpenCV not available; running headless.")
        headless = True

    # State
    prev_total_dist_m: Optional[float] = None
    x_m = 0.0
    y_m = 0.0
    theta_rad = 0.0

    try:
        for packet in parser.read_packets():
            # Pose update from odometry
            theta_rad = math.radians(packet.heading_deg)
            if prev_total_dist_m is None:
                prev_total_dist_m = packet.total_distance_m
            delta_m = packet.total_distance_m - prev_total_dist_m
            # Guard against negative due to potential wrap or noise
            if delta_m < -0.01:
                delta_m = 0.0
            prev_total_dist_m = packet.total_distance_m

            x_m += delta_m * math.cos(theta_rad)
            y_m += delta_m * math.sin(theta_rad)

            # Optional scan matching refinement
            if matcher is not None and len(packet.points) > 0:
                x_m, y_m, theta_rad = matcher.refine_pose(x_m, y_m, theta_rad, packet.points)

            # Map update
            mapper.update_with_scan(x_m, y_m, theta_rad, packet.points, lidar_mount_deg=lidar_mount_deg)

            # Visualization
            if not headless:
                img = mapper.to_display_image(draw_robot=(x_m, y_m, theta_rad))
                cv2.imshow("SLAM", img)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    break
                if key == ord('s') and save_path:
                    cv2.imwrite(save_path, img)
        
    except KeyboardInterrupt:
        pass
    finally:
        parser.close()
        if not headless and cv2 is not None:
            # Final save
            if save_path:
                img = mapper.to_display_image(draw_robot=(x_m, y_m, theta_rad))
                cv2.imwrite(save_path, img)
            cv2.destroyAllWindows()


def main() -> None:
    default_port = 'COM9'  # Override with e.g. /dev/ttyUSB0 on Linux
    parser = argparse.ArgumentParser(description="Real-time SLAM from Serial LIDAR packets")
    parser.add_argument('--port', type=str, default=default_port, help="Serial port (e.g. COM9 or /dev/ttyUSB0)")
    parser.add_argument('--baud', type=int, default=115200, help="Serial baud rate")
    parser.add_argument('--map-size-m', type=float, default=12.0, help="Map size in meters (square)")
    parser.add_argument('--resolution-cm', type=float, default=1.0, help="Map resolution in centimeters per cell")
    parser.add_argument('--lidar-mount-deg', type=float, default=0.0, help="Mount angle offset of LIDAR in degrees")
    parser.add_argument('--max-range-m', type=float, default=10.0, help="Max range to consider for LIDAR points (meters)")
    parser.add_argument('--scan-matching', action='store_true', help="Enable small-window correlative scan matching")
    parser.add_argument('--headless', action='store_true', help="Disable OpenCV windows; run headless")
    parser.add_argument('--save-map', type=str, default=None, help="Path to save final map image and snapshots")

    args = parser.parse_args()

    try:
        run(
            port=args.port,
            baud=args.baud,
            map_size_m=args.map_size_m,
            resolution_cm=args.resolution_cm,
            lidar_mount_deg=args.lidar_mount_deg,
            enable_scan_matching=args.scan_matching,
            headless=args.headless,
            max_range_m=args.max_range_m,
            save_path=args.save_map,
        )
    except RuntimeError as e:
        print(f"Error: {e}")
        sys.exit(1)


if __name__ == '__main__':
    main()

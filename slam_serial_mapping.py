from __future__ import annotations

import argparse
import math
import queue
import sys
import threading
import time
from dataclasses import dataclass
from typing import Iterable, List, Optional, Tuple

import numpy as np

from serial_protocol import Frame, LidarPoint, SerialFrameParser
from occupancy_grid import OccupancyGridMap

# Optional Open3D ICP refinement
try:
    import open3d as o3d  # type: ignore

    O3D_AVAILABLE = True
except Exception:
    O3D_AVAILABLE = False

try:
    import serial  # type: ignore
except Exception as e:  # pragma: no cover
    print("pyserial is required. Install with: pip install pyserial", file=sys.stderr)
    raise


@dataclass
class Pose2D:
    x_m: float
    y_m: float
    theta_rad: float


class SerialReaderThread(threading.Thread):
    def __init__(self, port: str, baud: int, frame_queue: "queue.Queue[Frame]", stop_event: threading.Event):
        super().__init__(daemon=True)
        self._port = port
        self._baud = baud
        self._frame_queue = frame_queue
        self._stop_event = stop_event
        self._parser = SerialFrameParser()
        self._ser: Optional[serial.Serial] = None

    def run(self) -> None:  # pragma: no cover
        try:
            self._ser = serial.Serial(self._port, self._baud, timeout=0.05)
            # Flush input buffer
            self._ser.reset_input_buffer()
        except Exception as e:
            print(f"Failed to open serial port {self._port} @ {self._baud}: {e}", file=sys.stderr)
            return

        while not self._stop_event.is_set():
            try:
                to_read = self._ser.in_waiting if self._ser.in_waiting else 256
                data = self._ser.read(to_read)
                if data:
                    self._parser.feed(data)
                    frames = self._parser.parse_available()
                    for f in frames:
                        # Drop oldest if full to keep realtime
                        while True:
                            try:
                                self._frame_queue.put(f, timeout=0.001)
                                break
                            except queue.Full:
                                try:
                                    self._frame_queue.get_nowait()
                                except queue.Empty:
                                    break
                else:
                    time.sleep(0.002)
            except Exception as e:
                # On error, short backoff and continue
                time.sleep(0.01)

        try:
            if self._ser is not None:
                self._ser.close()
        except Exception:
            pass


def sort_points_by_angle(points: Iterable[LidarPoint]) -> List[LidarPoint]:
    return sorted(points, key=lambda p: p.angle_deg)


def points_to_polar(points: Iterable[LidarPoint]) -> List[Tuple[float, float]]:
    # Returns list of (angle_deg, distance_m)
    return [(p.angle_deg, p.distance_m) for p in points]


class ICPRefiner:
    def __init__(self, max_correspondence_dist_m: float = 0.15, max_iters: int = 30) -> None:
        self.max_corr = float(max_correspondence_dist_m)
        self.max_iters = int(max_iters)
        self._prev_scan_xyz: Optional[np.ndarray] = None

    def _to_point_cloud(self, scan_xy: np.ndarray) -> "o3d.geometry.PointCloud":
        pc = o3d.geometry.PointCloud()
        if scan_xy.shape[1] == 2:
            xyz = np.hstack([scan_xy, np.zeros((scan_xy.shape[0], 1), dtype=scan_xy.dtype)])
        else:
            xyz = scan_xy
        pc.points = o3d.utility.Vector3dVector(xyz.astype(np.float64))
        return pc

    @staticmethod
    def _se2_to_se3(xytheta: Tuple[float, float, float]) -> np.ndarray:
        x, y, th = xytheta
        c = math.cos(th)
        s = math.sin(th)
        T = np.eye(4)
        T[0, 0] = c
        T[0, 1] = -s
        T[1, 0] = s
        T[1, 1] = c
        T[0, 3] = x
        T[1, 3] = y
        return T

    @staticmethod
    def _se3_to_se2(T: np.ndarray) -> Tuple[float, float, float]:
        x = float(T[0, 3])
        y = float(T[1, 3])
        th = math.atan2(T[1, 0], T[0, 0])
        return x, y, th

    def refine(
        self,
        odom_delta_xytheta: Tuple[float, float, float],
        prev_scan_world_xy: np.ndarray,
        curr_scan_world_xy: np.ndarray,
    ) -> Tuple[float, float, float]:
        # Initialize from odometry
        T_init = self._se2_to_se3(odom_delta_xytheta)

        src = self._to_point_cloud(curr_scan_world_xy)
        dst = self._to_point_cloud(prev_scan_world_xy)

        icp_result = o3d.pipelines.registration.registration_icp(
            src,
            dst,
            max_correspondence_distance=self.max_corr,
            init=T_init,
            estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPoint(),
            criteria=o3d.pipelines.registration.ICPConvergenceCriteria(
                max_iteration=self.max_iters
            ),
        )

        T = icp_result.transformation
        return self._se3_to_se2(T)


def main() -> None:
    parser = argparse.ArgumentParser(description="Real-time SLAM mapping from serial LiDAR data")
    parser.add_argument("--port", default="COM9", help="Serial port, e.g., COM9 or /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--map-size-cm", type=int, default=1200, help="Map size (square) in centimeters")
    parser.add_argument("--resolution-cm", type=float, default=1.0, help="Map resolution (cell size) in centimeters")
    parser.add_argument("--no-gui", action="store_true", help="Disable live visualization")
    parser.add_argument("--save-interval-s", type=float, default=0.0, help="If >0, save map PNG every N seconds")
    parser.add_argument("--icp", action="store_true", help="Enable Open3D ICP refinement (optional)")
    args = parser.parse_args()

    map_size_m = float(args.map_size_cm) / 100.0
    res_m = float(args.resolution_cm) / 100.0

    # Initialize grid map
    grid = OccupancyGridMap(width_m=map_size_m, height_m=map_size_m, resolution_m=res_m)

    # Frame queue and serial reader thread
    frame_queue: "queue.Queue[Frame]" = queue.Queue(maxsize=10)
    stop_event = threading.Event()
    reader = SerialReaderThread(args.port, args.baud, frame_queue, stop_event)
    reader.start()

    pose = Pose2D(x_m=0.0, y_m=0.0, theta_rad=0.0)
    prev_total_distance_m: Optional[float] = None
    last_save_ts = time.time()

    # Visualization setup
    if not args.no_gui:
        import matplotlib.pyplot as plt  # Imported lazily to avoid headless issues

        plt.ion()
        fig, ax = plt.subplots(figsize=(6, 6))
        img = ax.imshow(
            grid.probabilities(),
            cmap="gray",
            vmin=0.0,
            vmax=1.0,
            origin="upper",
            extent=[0, grid.width_cells, grid.height_cells, 0],
            interpolation="nearest",
        )
        ax.set_title("Occupancy Grid Map (live)")
        ax.set_xlabel("columns")
        ax.set_ylabel("rows")
        ax.set_aspect("equal")
        # Robot marker
        robot_dot, = ax.plot([], [], "ro", markersize=4)
        heading_line, = ax.plot([], [], "r-", linewidth=1)
        plt.show(block=False)
    else:
        plt = None
        img = None
        ax = None
        robot_dot = None
        heading_line = None

    # ICP refinement (optional)
    icp_refiner: Optional[ICPRefiner] = None
    prev_scan_world_xy: Optional[np.ndarray] = None
    if args.icp and O3D_AVAILABLE:
        icp_refiner = ICPRefiner()
    elif args.icp and not O3D_AVAILABLE:
        print("Open3D not available; ICP disabled.")

    def frame_to_world_points(frame: Frame, pose_now: Pose2D) -> np.ndarray:
        pts = []
        for p in frame.points:
            if p.distance_m <= 0.0 or not np.isfinite(p.distance_m):
                continue
            ang = math.radians(p.angle_deg) + pose_now.theta_rad
            x = pose_now.x_m + p.distance_m * math.cos(ang)
            y = pose_now.y_m + p.distance_m * math.sin(ang)
            pts.append((x, y))
        if len(pts) == 0:
            return np.zeros((0, 2), dtype=np.float32)
        return np.asarray(pts, dtype=np.float32)

    try:
        while True:
            try:
                frame = frame_queue.get(timeout=0.1)
            except queue.Empty:
                # Periodic save even without new frames
                if args.save_interval_s > 0 and (time.time() - last_save_ts) >= args.save_interval_s:
                    last_save_ts = time.time()
                    if not args.no_gui:
                        # Update visualization before save
                        if img is not None:
                            img.set_data(grid.probabilities())
                            import matplotlib.pyplot as plt  # type: ignore

                            plt.draw()
                            plt.pause(0.001)
                    # Save image
                    try:
                        import imageio.v2 as imageio  # type: ignore

                        prob = grid.probabilities()
                        imageio.imwrite("map.png", (prob * 255).astype(np.uint8))
                        print("Saved map.png")
                    except Exception:
                        pass
                continue

            # Estimate pose from odometry: use total distance and absolute heading
            heading_rad = math.radians(frame.heading_deg)
            if prev_total_distance_m is None:
                prev_total_distance_m = frame.total_distance_m
                pose.theta_rad = heading_rad
            else:
                delta_d = frame.total_distance_m - prev_total_distance_m
                prev_total_distance_m = frame.total_distance_m
                # Move along current heading
                pose.x_m += delta_d * math.cos(heading_rad)
                pose.y_m += delta_d * math.sin(heading_rad)
                pose.theta_rad = heading_rad

            # Sort points by angle (data may be out of order)
            sorted_points = sort_points_by_angle(frame.points)

            # Optional ICP refinement against previous scan
            if icp_refiner is not None and prev_scan_world_xy is not None and len(sorted_points) > 5:
                # Build current scan in world using odometry-only pose
                curr_scan_world_xy = frame_to_world_points(frame, pose)
                # Odometry delta since last scan: approx diff in world; for initialization use (0,0,0)
                odom_delta = (0.0, 0.0, 0.0)
                try:
                    dx, dy, dth = icp_refiner.refine(odom_delta, prev_scan_world_xy, curr_scan_world_xy)
                    # Apply refinement
                    c = math.cos(dth)
                    s = math.sin(dth)
                    rx = pose.x_m * c - pose.y_m * s + dx
                    ry = pose.x_m * s + pose.y_m * c + dy
                    pose.x_m = rx
                    pose.y_m = ry
                    pose.theta_rad = (pose.theta_rad + dth)
                except Exception:
                    pass
                prev_scan_world_xy = curr_scan_world_xy
            else:
                # Update previous scan for next ICP if enabled later
                prev_scan_world_xy = frame_to_world_points(frame, pose)

            # Convert to polar (angle, distance) for mapping
            polar_scan = [(p.angle_deg, p.distance_m) for p in sorted_points if p.distance_m > 0.0]

            # Update occupancy grid
            grid.update_with_scan(
                robot_x_m=pose.x_m,
                robot_y_m=pose.y_m,
                robot_theta_rad=pose.theta_rad,
                scan_points=polar_scan,
            )

            # Visualization update
            if not args.no_gui and img is not None:
                img.set_data(grid.probabilities())
                # Update robot marker
                r, c = grid.world_to_map(pose.x_m, pose.y_m)
                if robot_dot is not None:
                    robot_dot.set_data([c], [r])
                if heading_line is not None:
                    # Small line indicating heading
                    r2 = r - 10 * math.sin(pose.theta_rad)  # rows increase downward
                    c2 = c + 10 * math.cos(pose.theta_rad)
                    heading_line.set_data([c, c2], [r, r2])
                import matplotlib.pyplot as plt  # type: ignore

                plt.draw()
                plt.pause(0.001)

            # Periodic save
            if args.save_interval_s > 0 and (time.time() - last_save_ts) >= args.save_interval_s:
                last_save_ts = time.time()
                try:
                    import imageio.v2 as imageio  # type: ignore

                    prob = grid.probabilities()
                    imageio.imwrite("map.png", (prob * 255).astype(np.uint8))
                    print("Saved map.png")
                except Exception:
                    pass

    except KeyboardInterrupt:
        print("\nExiting...")
    finally:
        stop_event.set()
        reader.join(timeout=2.0)


if __name__ == "__main__":
    main()

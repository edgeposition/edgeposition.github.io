from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

MAGIC = b"\x5A\xA5"


@dataclass
class LidarPoint:
    intensity: int
    angle_deg: float
    distance_m: float


@dataclass
class Frame:
    timestamp: int
    heading_deg: float
    total_distance_m: float
    busy: bool
    points: List[LidarPoint]


class SerialFrameParser:
    """
    Incremental parser for the custom binary protocol frames.

    Frame format (big-endian):
    - 0x5A 0xA5 (2 bytes)
    - timestamp (2 bytes)
    - heading (2 bytes) -> divide by 64.0 => degrees
    - total distance (4 bytes) -> millimeters; divide by 1000 => meters
    - busy flag (1 byte) -> 0x01 busy, 0x00 idle
    - lidar point count (2 bytes)
    - repeated for count times:
        * intensity (1 byte)
        * angle (2 bytes) -> divide by 64.0 => degrees
        * distance (2 bytes) -> divide by 4.0 => millimeters; /1000 => meters
    """

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, data: bytes) -> None:
        if not data:
            return
        self._buffer.extend(data)

    def _try_parse_one(self) -> Optional[Frame]:
        buf = self._buffer
        # Find magic header
        idx = buf.find(MAGIC)
        if idx == -1:
            # Keep last byte if it could be start of header
            if len(buf) > 1:
                last = buf[-1:]
                buf.clear()
                if last == MAGIC[:1]:
                    buf.extend(last)
            return None

        if idx > 0:
            # Discard leading noise
            del buf[:idx]

        # Need at least fixed header size (2+2+2+4+1+2 = 13 bytes)
        if len(buf) < 13:
            return None

        mv = memoryview(buf)
        # mv[0:2] == MAGIC
        timestamp = int.from_bytes(mv[2:4], byteorder="big", signed=False)
        heading_raw = int.from_bytes(mv[4:6], byteorder="big", signed=False)
        total_dist_raw_mm = int.from_bytes(mv[6:10], byteorder="big", signed=False)
        busy_flag = int(mv[10])
        point_count = int.from_bytes(mv[11:13], byteorder="big", signed=False)

        total_len = 13 + point_count * 5
        if point_count < 0 or point_count > 4000:
            # Clearly invalid, resync by dropping first byte
            del buf[0]
            return None

        if len(buf) < total_len:
            # Wait for more bytes
            return None

        # Parse point array
        points: List[LidarPoint] = []
        off = 13
        for _ in range(point_count):
            intensity = int(mv[off])
            ang_raw = int.from_bytes(mv[off + 1 : off + 3], byteorder="big", signed=False)
            dist_raw_quarter_mm = int.from_bytes(
                mv[off + 3 : off + 5], byteorder="big", signed=False
            )
            angle_deg = ang_raw / 64.0
            distance_m = (dist_raw_quarter_mm / 4.0) / 1000.0
            points.append(
                LidarPoint(
                    intensity=intensity,
                    angle_deg=angle_deg,
                    distance_m=distance_m,
                )
            )
            off += 5

        frame = Frame(
            timestamp=timestamp,
            heading_deg=heading_raw / 64.0,
            total_distance_m=total_dist_raw_mm / 1000.0,
            busy=(busy_flag == 0x01),
            points=points,
        )

        # Consume bytes for this frame
        del buf[:total_len]
        return frame

    def parse_available(self) -> List[Frame]:
        frames: List[Frame] = []
        while True:
            f = self._try_parse_one()
            if f is None:
                break
            frames.append(f)
        return frames

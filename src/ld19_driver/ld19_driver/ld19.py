"""
Driver minimal pour LiDAR LDROBOT LD19 / STL-19P (UART 230400 bauds, 8N1).

Trame de 47 octets (little-endian) :
  0      : 0x54  (header)
  1      : 0x2C  (ver/len : 12 points)
  2-3    : vitesse de rotation (deg/s)
  4-5    : angle de début (0.01 deg)
  6-41   : 12 x [distance (2 octets, mm) + intensité (1 octet)]
  42-43  : angle de fin (0.01 deg)
  44-45  : timestamp (ms, boucle à 30000)
  46     : CRC8 (poly 0x4D) calculé sur les 46 premiers octets

Les angles croissent dans le sens horaire (vu du dessus), 0° = avant du capteur.
"""
import struct
from dataclasses import dataclass
from typing import Iterator, List, Optional, Tuple

import serial  # pip install pyserial

HEADER = 0x54
VERLEN = 0x2C
POINTS_PER_PACKET = 12
PACKET_SIZE = 47
SYNC = bytes([HEADER, VERLEN])


def _make_crc_table() -> List[int]:
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = ((crc << 1) ^ 0x4D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        table.append(crc)
    return table


_CRC_TABLE = _make_crc_table()


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = _CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


# (angle_deg, distance_mm, intensité 0-255)
Point = Tuple[float, int, int]


@dataclass
class Packet:
    speed: int            # deg/s
    start_angle: float    # deg
    end_angle: float      # deg
    timestamp: int        # ms
    points: List[Point]


def parse_packet(pkt: bytes) -> Packet:
    _, _, speed, start = struct.unpack_from("<BBHH", pkt, 0)
    end, timestamp = struct.unpack_from("<HH", pkt, 42)
    start_deg = start / 100.0
    end_deg = end / 100.0

    # interpolation linéaire des angles entre début et fin (gestion du passage 360 -> 0)
    step = ((end_deg - start_deg) % 360.0) / (POINTS_PER_PACKET - 1)

    points: List[Point] = []
    for i in range(POINTS_PER_PACKET):
        dist, inten = struct.unpack_from("<HB", pkt, 6 + 3 * i)
        points.append(((start_deg + step * i) % 360.0, dist, inten))
    return Packet(speed, start_deg, end_deg, timestamp, points)


class LD19:
    def __init__(self, port: str = "/dev/ttyUSB0", baudrate: int = 230400):
        self.ser = serial.Serial(port, baudrate, timeout=1)
        self._buf = bytearray()
        self.crc_errors = 0

    def close(self) -> None:
        self.ser.close()

    def read_packet(self) -> Optional[Packet]:
        """Retourne un paquet valide (CRC ok), ou None en cas de timeout."""
        while True:
            i = self._buf.find(SYNC)
            if i >= 0 and len(self._buf) - i >= PACKET_SIZE:
                pkt = bytes(self._buf[i:i + PACKET_SIZE])
                if crc8(pkt[:-1]) == pkt[-1]:
                    del self._buf[:i + PACKET_SIZE]
                    return parse_packet(pkt)
                self.crc_errors += 1
                del self._buf[:i + 1]   # fausse synchro, on continue la recherche
                continue
            if i > 0:
                del self._buf[:i]       # on jette ce qui précède l'en-tête
            elif i < 0:
                del self._buf[:-1]      # garde 1 octet (peut être le 0x54)
            data = self.ser.read(max(1, self.ser.in_waiting))
            if not data:
                return None
            self._buf += data

    def packets(self) -> Iterator[Packet]:
        while True:
            p = self.read_packet()
            if p is not None:
                yield p

    def scans(self) -> Iterator[List[Point]]:
        """Regroupe les paquets en tours complets (360°), ~450 points à 10 Hz."""
        scan: List[Point] = []
        last_start: Optional[float] = None
        for p in self.packets():
            if last_start is not None and p.start_angle < last_start:
                yield scan
                scan = []
            scan.extend(p.points)
            last_start = p.start_angle

"""Return RoadPi model detections to the camera ESP32 over the local hotspot."""

from ipaddress import IPv4Address
import logging
import socket
from struct import Struct
from time import monotonic
from urllib.parse import urlsplit

PORT = 32106
HEADER = Struct("<4sIQ")  # RPN1, frame ID, ESP32 capture time in microseconds
BOX = Struct("<ff")  # Confidence and normalized bounding-box center Y
BOXES_PER_DATAGRAM = 16

_socket = None
_last_error = float("-inf")


def relay_detections(camera_url, frame, boxes):
    """Called with the pipeline lock held. Never block on network I/O."""
    if not camera_url or not boxes:
        return
    seconds, dot, microseconds = frame.timestamp.partition(".")
    if (not dot or not 1 <= len(seconds) <= 11 or len(microseconds) != 6
            or not seconds.isascii() or not seconds.isdecimal()
            or not microseconds.isascii() or not microseconds.isdecimal()):
        return
    try:
        address = str(IPv4Address(urlsplit(camera_url).hostname))
        capture_us = int(seconds) * 1_000_000 + int(microseconds)
    except ValueError:
        return
    frame_id = (frame.number - 1) % 0xFFFFFFFF + 1
    header = HEADER.pack(b"RPN1", frame_id, capture_us)
    records = []
    for box in boxes:
        score = box["score"]
        _, top, _, bottom = box["xyxy"]
        if 0 <= score <= 1 and 0 <= top <= bottom <= 1:
            records.append(BOX.pack(score, (top + bottom) / 2))
    if not records:
        return

    global _socket, _last_error
    try:
        if _socket is None:
            _socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            _socket.setblocking(False)
        for offset in range(0, len(records), BOXES_PER_DATAGRAM):
            _socket.sendto(header + b"".join(records[offset:offset + BOXES_PER_DATAGRAM]),
                           (address, PORT))
    except OSError as exc:
        now = monotonic()
        if now - _last_error >= 5:
            logging.warning("ESP-NOW relay could not send camera metadata: %s", exc)
            _last_error = now

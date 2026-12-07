"""Camera capture timestamps for the vision client (T-P7).

The camera firmware puts the capture time of each frame (ms since camera boot) in an
"X-Timestamp" multipart header and reports the same clock at GET /status. The client
measures the camera -> PC wall-clock offset once per connection and converts capture
times to PC epoch milliseconds, which Mission Control (same PC) can compare with its
own clock. No third-party imports, so this module is unit-tested on any machine.
"""

from typing import Optional, Tuple
from urllib.parse import urlsplit, urlunsplit

_TIMESTAMP_HEADER = b"X-Timestamp:"


def status_url_for(stream_url: str) -> str:
    """http://host/stream -> http://host/status."""
    parts = urlsplit(stream_url)
    return urlunsplit((parts.scheme, parts.netloc, "/status", "", ""))


def last_frame_timestamp_ms(buffer: bytes, end: int) -> Optional[int]:
    """Value of the last X-Timestamp header in buffer[:end], or None."""
    pos = buffer.rfind(_TIMESTAMP_HEADER, 0, end)
    if pos == -1:
        return None
    start = pos + len(_TIMESTAMP_HEADER)
    line_end = buffer.find(b"\r\n", start, end)
    if line_end == -1:
        return None
    try:
        return int(buffer[start:line_end].strip())
    except ValueError:
        return None


def clock_offset_ms(request_sent_ms: float, reply_received_ms: float, camera_ms: float) -> Tuple[float, float]:
    """Offset to add to camera ms to get PC ms, assuming the camera read its clock
    halfway through the round trip. Returns (offset_ms, round_trip_ms)."""
    round_trip_ms = reply_received_ms - request_sent_ms
    midpoint_ms = request_sent_ms + 0.5 * round_trip_ms
    return midpoint_ms - camera_ms, round_trip_ms

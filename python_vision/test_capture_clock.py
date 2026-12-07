"""Tests for capture_clock.py. Run: python3 -m unittest discover -s python_vision -p "test_*.py"."""

import unittest

from capture_clock import clock_offset_ms, last_frame_timestamp_ms, status_url_for


class CaptureClockTest(unittest.TestCase):
    def test_status_url_replaces_the_stream_path(self):
        self.assertEqual(status_url_for("http://192.0.2.10/stream"), "http://192.0.2.10/status")
        self.assertEqual(status_url_for("http://cam.local:81/stream"), "http://cam.local:81/status")

    def test_last_timestamp_before_the_jpeg_is_used(self):
        buf = (
            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 2\r\nX-Timestamp: 1000\r\n\r\n\xff\xd8\xff\xd9\r\n"
            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 2\r\nX-Timestamp: 1063\r\n\r\n\xff\xd8"
        )
        second_jpeg = buf.rfind(b"\xff\xd8")
        self.assertEqual(last_frame_timestamp_ms(buf, second_jpeg), 1063)
        first_jpeg = buf.find(b"\xff\xd8")
        self.assertEqual(last_frame_timestamp_ms(buf, first_jpeg), 1000)

    def test_missing_or_incomplete_header_gives_none(self):
        self.assertIsNone(last_frame_timestamp_ms(b"--frame\r\nContent-Length: 2\r\n\r\n", 30))
        self.assertIsNone(last_frame_timestamp_ms(b"X-Timestamp: 12", 15))
        self.assertIsNone(last_frame_timestamp_ms(b"X-Timestamp: abc\r\n", 18))

    def test_offset_uses_the_round_trip_midpoint(self):
        offset, rtt = clock_offset_ms(request_sent_ms=10_000.0, reply_received_ms=10_040.0, camera_ms=500.0)
        self.assertEqual(rtt, 40.0)
        self.assertEqual(offset, 10_020.0 - 500.0)


if __name__ == "__main__":
    unittest.main()

"""Read the multipart MJPEG stream produced by Espressif's Arduino camera server."""
from urllib.request import build_opener, ProxyHandler, Request

MAX_JPEG = 4 * 1024 * 1024


def _line(response):
    line = response.readline(4097)
    if not line:
        raise EOFError("Camera closed the stream")
    if len(line) > 4096:
        raise ValueError("Camera header line too long")
    return line.rstrip(b"\r\n")


def camera_frames(url):
    opener = build_opener(ProxyHandler({}))
    with opener.open(Request(url, headers={"Connection": "close"}), timeout=5) as response:
        boundary = response.headers.get_param("boundary")
        if not boundary or response.headers.get_content_type() != "multipart/x-mixed-replace":
            raise ValueError("Expected the camera's multipart JPEG stream")
        marker = b"--" + boundary.encode("ascii")
        while True:
            line = _line(response)
            while line == b"":
                line = _line(response)
            if line == marker + b"--":
                return
            if line != marker:
                raise ValueError("Invalid camera stream boundary")
            headers = {}
            for _ in range(32):
                line = _line(response)
                if not line:
                    break
                name, sep, value = line.partition(b":")
                if not sep:
                    raise ValueError("Malformed camera frame header")
                headers[name.strip().lower()] = value.strip()
            else:
                raise ValueError("Too many camera frame headers")
            size = int(headers.get(b"content-length", 0))
            if not 0 < size <= MAX_JPEG:
                raise ValueError("Invalid camera JPEG size")
            data = response.read(size)
            if len(data) != size:
                raise EOFError("Truncated camera JPEG")
            if not data.startswith(b"\xff\xd8"):
                raise ValueError("Camera supplied a non-JPEG frame")
            yield headers.get(b"x-timestamp", b"").decode("ascii"), data

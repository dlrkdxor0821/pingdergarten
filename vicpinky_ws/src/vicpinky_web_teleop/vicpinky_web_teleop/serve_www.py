#!/usr/bin/env python3

from __future__ import annotations

import argparse
import http.server
import os
import subprocess
import socketserver
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


BOUNDARY = b"--frame"


def _iter_jpeg_frames_from_ffmpeg(
    device: str,
    width: int,
    height: int,
    fps: int,
) -> "tuple[subprocess.Popen[bytes], callable]":
    """
    Spawn ffmpeg producing concatenated JPEG frames on stdout.
    Returns (proc, frame_reader()) where frame_reader() yields bytes frames.
    """
    cmd = [
        "ffmpeg",
        "-hide_banner",
        "-loglevel",
        "error",
        "-f",
        "v4l2",
        "-input_format",
        "mjpeg",
        "-video_size",
        f"{width}x{height}",
        "-framerate",
        str(int(fps)),
        "-i",
        device,
        "-f",
        "mjpeg",
        "pipe:1",
    ]
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
    )
    if proc.stdout is None:
        raise RuntimeError("ffmpeg stdout pipe failed")

    # Scan for JPEG SOI/EOI markers in a byte buffer.
    buf = bytearray()

    def frames():
        nonlocal buf
        SOI = b"\xff\xd8"
        EOI = b"\xff\xd9"
        while True:
            chunk = proc.stdout.read(4096)
            if not chunk:
                break
            buf.extend(chunk)
            while True:
                soi = buf.find(SOI)
                if soi < 0:
                    # keep buffer bounded
                    if len(buf) > 2_000_000:
                        del buf[:-1024]
                    break
                eoi = buf.find(EOI, soi + 2)
                if eoi < 0:
                    break
                frame = bytes(buf[soi : eoi + 2])
                del buf[: eoi + 2]
                yield frame

    return proc, frames


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True


class TeleopHandler(http.server.SimpleHTTPRequestHandler):
    def translate_path(self, path: str) -> str:
        # For streaming endpoints, skip filesystem translation (handled by do_GET)
        if path.startswith("/stream.mjpg"):
            return ""
        return super().translate_path(path)

    def do_GET(self):  # noqa: N802
        if self.path.startswith("/stream.mjpg"):
            self._handle_stream()
            return
        return super().do_GET()

    def _handle_stream(self) -> None:
        # Defaults; can be overridden by env for quick testing
        device = os.environ.get("VICPINKY_CAM_DEVICE", "/dev/video0")
        width = int(os.environ.get("VICPINKY_CAM_W", "640"))
        height = int(os.environ.get("VICPINKY_CAM_H", "480"))
        fps = int(os.environ.get("VICPINKY_CAM_FPS", "15"))

        try:
            proc, frame_iter = _iter_jpeg_frames_from_ffmpeg(device, width, height, fps)
        except Exception as e:
            self.send_error(500, f"Failed to start ffmpeg: {e}")
            return

        self.send_response(200)
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
        self.send_header("Pragma", "no-cache")
        self.send_header("Connection", "close")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()

        try:
            for jpg in frame_iter():
                self.wfile.write(BOUNDARY + b"\r\n")
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode())
                self.wfile.write(jpg)
                self.wfile.write(b"\r\n")
        except BrokenPipeError:
            pass
        finally:
            try:
                proc.terminate()
            except Exception:
                pass
            try:
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass


def main() -> None:
    parser = argparse.ArgumentParser(description="Serve vicpinky_web_teleop static UI + MJPEG stream.")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--dir", default=None, help="Directory to serve (defaults to pkg share/www)")
    parser.add_argument("--cam-device", default="/dev/video0")
    parser.add_argument("--cam-width", type=int, default=640)
    parser.add_argument("--cam-height", type=int, default=480)
    parser.add_argument("--cam-fps", type=int, default=15)
    args, _unknown = parser.parse_known_args()

    if args.dir is None:
        share_dir = Path(get_package_share_directory("vicpinky_web_teleop"))
        args.dir = str(share_dir / "www")

    web_dir = Path(args.dir).resolve()
    if not web_dir.exists():
        raise SystemExit(f"www directory not found: {web_dir}")

    os.chdir(web_dir)
    with ThreadingHTTPServer((args.host, args.port), TeleopHandler) as httpd:
        # pass camera params via env for handler
        os.environ["VICPINKY_CAM_DEVICE"] = str(args.cam_device)
        os.environ["VICPINKY_CAM_W"] = str(args.cam_width)
        os.environ["VICPINKY_CAM_H"] = str(args.cam_height)
        os.environ["VICPINKY_CAM_FPS"] = str(args.cam_fps)
        print(f"Serving {web_dir} on http://{args.host}:{args.port} (stream: /stream.mjpg)")
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()


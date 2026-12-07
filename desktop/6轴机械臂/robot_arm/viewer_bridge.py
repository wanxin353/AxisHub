"""Publish the controller's in-memory feedback to the local viewer."""
import json
import math
import os
import secrets
import subprocess
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread


def start_viewer(controller, project_root):
    token = secrets.token_urlsafe(32)

    class FeedbackHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path != "/feedback":
                self.send_error(404)
                return
            payload = json.dumps(controller.snapshot(), allow_nan=False).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def do_POST(self):
            if self.path != "/move" or self.headers.get("Authorization") != token:
                self.send_error(403)
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 1024:
                    raise ValueError("Invalid request size")
                targets = json.loads(self.rfile.read(size))
                if not isinstance(targets, list) or len(targets) != 6 or any(
                    type(value) not in (int, float) or not math.isfinite(value) for value in targets
                ):
                    raise ValueError("Expected six finite angles")
                state = controller.snapshot()
                if (not state["connected"] or not state["referenced"] or not state["setup_confirmed"]
                    or state["latched"] or state["busy"] or not all(
                        a["online"] and a["enabled"] and a["ready"] and not a["fault"] for a in state["axes"]
                    )):
                    self.send_error(409)
                    return
                speed = min(1.0, *(min(a.max_speed_deg_s, a.max_motor_rpm * 6 / a.ratio)
                                   for a in controller.config.axes))
                for axis, target in zip(controller.config.axes, targets):
                    axis.validate_target(target, speed)
                controller.move_all(targets, speed)
            except (ValueError, OverflowError):
                self.send_error(400)
                return
            self.send_response(202)
            self.end_headers()

        def log_message(self, *_):
            pass

    bridge = ThreadingHTTPServer(("127.0.0.1", 0), FeedbackHandler)
    try:
        viewer = subprocess.Popen(
            ["node", str(project_root / "URDF查看器" / "server.cjs")],
            env={**os.environ, "AXISHUB_FEEDBACK_PORT": str(bridge.server_port), "AXISHUB_MOVE_TOKEN": token},
        )
    except OSError:
        bridge.server_close()
        raise
    Thread(target=bridge.serve_forever, daemon=True).start()

    def cleanup():
        viewer.terminate()
        bridge.shutdown()
        bridge.server_close()

    return cleanup

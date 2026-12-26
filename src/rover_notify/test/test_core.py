import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

from rover_notify import core


def test_an_end_is_told_once_and_only_after_a_change():
    watch = core.Watch()
    assert watch.status(core.SUCCEEDED, "area A", "") is None  # old news at the start
    watch.status(core.NAVIGATING, "area B", "")
    assert watch.status(core.SUCCEEDED, "area B", "arrived")["event"] == "mission_finished"
    assert watch.status(core.SUCCEEDED, "area B", "arrived") is None
    watch.status(core.NAVIGATING, "area C", "")
    assert watch.status(core.FAILED, "area C", "")["event"] == "mission_failed"


def test_stuck_once_until_it_moves_again():
    watch = core.Watch(stuck_after=60.0, stuck_radius=0.3)
    watch.status(core.NAVIGATING, "area B", "")
    assert watch.position(0.0, 0.0, 0.0) is None
    assert watch.position(0.1, 0.0, 59.0) is None
    assert watch.position(0.1, 0.0, 60.0)["event"] == "robot_stuck"
    assert watch.position(0.1, 0.0, 200.0) is None
    assert watch.position(1.0, 0.0, 210.0) is None
    assert watch.position(1.0, 0.0, 280.0)["event"] == "robot_stuck"


def test_standing_still_at_rest_is_not_stuck():
    watch = core.Watch(stuck_after=1.0)
    watch.status(0, "", "")
    assert watch.position(0.0, 0.0, 0.0) is None
    assert watch.position(0.0, 0.0, 100.0) is None


def test_only_web_addresses():
    assert core.valid("https://example.org/hook")
    assert not core.valid("file:///etc/passwd")
    assert not core.valid("example.org")


def test_posts_json_and_keeps_the_address_out_of_the_log():
    received, log = [], []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            received.append(json.loads(self.rfile.read(int(self.headers["Content-Length"]))))
            self.send_response(204)
            self.end_headers()

        def log_message(self, *args):
            pass

    server = HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    sender = core.Sender(f"http://127.0.0.1:{server.server_port}/secret-token", log.append)
    sender.send({"event": "mission_finished"})
    sender.wait()
    server.shutdown()
    assert received == [{"event": "mission_finished"}]
    broken = core.Sender("http://127.0.0.1:1/secret-token", log.append)
    broken.send({"event": "mission_failed"})
    broken.wait()
    assert log[-1].startswith("could not send mission_failed")
    assert not any("secret" in line for line in log)

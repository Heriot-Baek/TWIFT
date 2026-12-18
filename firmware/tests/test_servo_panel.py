"""Offline tests for the panel/Uno boundary, without USB or Docker."""

import errno
from io import StringIO
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import MagicMock, patch

from firmware import servo_panel
from firmware.servo_panel import ServoSession, TSF_FORCE_PER_COUNT


class SimulatorLauncherTest(unittest.TestCase):
    def setUp(self):
        scratch = TemporaryDirectory(dir=servo_panel.PROJECT)
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        docker = self.root / "docker"
        docker.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
        docker.chmod(0o700)

    def launch(self, **env):
        return subprocess.run(
            [str(servo_panel.PROJECT / "run.sh"), "--force-stream", "--demo", "--headless", "--steps", "5"],
            env={"PATH": f"{self.root}:/usr/bin:/bin", **env}, text=True, capture_output=True, timeout=5,
        )

    def test_reconnect_after_rename_and_current_panel(self):
        for prefix in ("PREVIOUS", "TWIFT"):
            directory = self.root / (prefix.lower() + "-mujoco-test")
            directory.mkdir()
            (directory / "mode").write_text("active\n")
            result = self.launch(**{prefix + "_MUJOCO_CONTROL_DIR": str(directory),
                                    prefix + "_MUJOCO_TASK": "jenga"})
            self.assertEqual(result.returncode, 0, result.stderr)
            args = result.stdout.splitlines()
            self.assertIn(f"type=bind,source={directory},target=/run/twift,readonly", args)
            self.assertEqual(args[args.index("--mode-file") + 1], "/run/twift/mode")
            self.assertEqual(args[args.index("--task") + 1], "jenga")

    def test_standalone_stream_and_missing_control_file(self):
        result = self.launch()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("--mode-file", result.stdout)
        missing = self.launch(TWIFT_MUJOCO_CONTROL_DIR=str(self.root))
        self.assertNotEqual(missing.returncode, 0)
        self.assertIn("control file", missing.stderr)


class StartupTest(unittest.TestCase):
    def duplicate(self, data, *args):
        response = MagicMock(status=200)
        response.headers.get_content_type.return_value = "application/json"
        response.read.return_value = data
        with patch.object(servo_panel, "ThreadingHTTPServer",
                          side_effect=OSError(errno.EADDRINUSE, "in use")), \
             patch.object(servo_panel, "HTTPConnection") as client, \
             patch.object(servo_panel, "ServoSession") as session, \
             patch("sys.argv", ["servo_panel.py", "--port", "9123", *args]), \
             patch("sys.stdout", new_callable=StringIO) as out, \
             patch("sys.stderr", new_callable=StringIO) as err:
            client.return_value.getresponse.return_value.__enter__.return_value = response
            result = servo_panel.main()
            session.assert_not_called()
            client.return_value.request.assert_called_once_with("GET", "/api/state")
            client.return_value.close.assert_called_once_with()
            return result, out.getvalue() + err.getvalue()

    def test_busy_port_reuses_existing_panel_without_commands(self):
        state = ServoSession(demo=True, mode="mujoco").state()
        state.update(demo=False, following=True)
        status, message = self.duplicate(json.dumps(state))
        self.assertEqual(status, 0)
        self.assertIn("http://127.0.0.1:9123/", message)
        self.assertIn("MuJoCo", message)
        self.assertNotIn("Reconnect", message)
        state.update(following=False, connection="closed")
        self.assertIn("Reconnect", self.duplicate(json.dumps(state))[1])
        self.assertEqual(self.duplicate(json.dumps(state), "--demo")[0], 1)

    def test_other_listener_is_not_a_panel(self):
        for data in (b'{"mode":"tsf"}', b'not json', b'[]'):
            status, message = self.duplicate(data)
            self.assertEqual(status, 1)
            self.assertNotIn("http://", message)


class ShutdownTest(unittest.TestCase):
    def stop(self, state, *replies):
        client = MagicMock()
        responses = []
        for reply in replies:
            response = MagicMock(status=200)
            response.read.return_value = reply if isinstance(reply, bytes) else json.dumps(reply).encode()
            responses.append(response)
        client.getresponse.return_value.__enter__.side_effect = responses
        with patch.object(servo_panel, "existing_panel", return_value=state) as lookup, \
             patch.object(servo_panel, "HTTPConnection", return_value=client), \
             patch.object(servo_panel.socket, "create_connection", side_effect=ConnectionRefusedError), \
             patch.object(servo_panel, "ThreadingHTTPServer") as server, \
             patch("sys.argv", ["servo_panel.py", "--port", "9123", "--stop"]), \
             patch("sys.stdout", new_callable=StringIO), patch("sys.stderr", new_callable=StringIO):
            if isinstance(state, Exception):
                lookup.side_effect = state
            status = servo_panel.main()
            server.assert_not_called()
            lookup.assert_called_once_with(9123, stopping=True)
        self.posts = [call.kwargs["headers"] for call in client.request.call_args_list if call.args[0] == "POST"]
        return status, [call.args[1] for call in client.request.call_args_list]

    page = b'<meta name="twift-control" content="test_session-abc">'

    def test_shutdown_uses_the_running_panels_header(self):
        for name in ("twift", "previous"):
            page = self.page.replace(b"twift", name.encode())
            self.assertEqual(self.stop({"following": False}, page, {"connection": "closed"})[0], 0)
            self.assertEqual(self.posts, [{
                "Origin": "http://127.0.0.1:9123", f"X-{name.upper()}-Control": "test_session-abc",
            }])

    def test_finish_trial_then_exit(self):
        result = self.stop({"following": True}, self.page, {"active": False, "last": [205, 205]},
                           {"connection": "closed"})
        self.assertEqual(result, (0, ["/", "/api/tsf/stop", "/api/stop"]))
        self.assertEqual(self.stop({"following": False}, self.page, {"connection": "closed"}),
                         (0, ["/", "/api/stop"]))

    def test_no_exit_without_confirmed_release(self):
        self.assertEqual(self.stop({"following": True}, self.page, {"active": False, "last": [205, None]}),
                         (1, ["/", "/api/tsf/stop"]))

    def test_no_commands_if_unavailable_or_busy(self):
        self.assertEqual(self.stop(ConnectionRefusedError()), (0, []))
        self.assertEqual(self.stop(None), (1, []))
        self.assertEqual(self.stop({"following": False}, b"<html>Other site</html>"), (1, ["/"]))
        for field in ("resetting", "releasing", "calibrating_contact"):
            self.assertEqual(self.stop({field: True}), (1, []))


class FollowTest(unittest.TestCase):
    def test_tick_and_channel_order(self):
        panel = ServoSession(demo=True)
        panel.record_follow("FOLLOW,300,305,11,12,0,1024,98,247,274")
        self.assertEqual(panel.follow_pulses, [305, 300])
        self.assertEqual(panel.pressure_state()["samples"][-1][1:], [11, 12])
        self.assertEqual(panel.trace_state()["samples"], [(98, 11, 12, 0, 1024, 300, 305)])
        panel.record_follow("FOLLOW,304,304,1024,11,0,0,100,0,0")
        panel.record_follow("FOLLOW,411,205,130,11,0,0,102,0,0")
        panel.record_follow("FOLLOW,205,205,130,11,0,0")
        self.assertEqual(len(panel.pressure), 1)
        self.assertEqual(panel.follow_pulses, [305, 300])
        panel.record_follow("FOLLOW,302,308")
        self.assertEqual(panel.follow_pulses, [305, 300])
        self.assertEqual(panel.contact_pulses, [274, 247])
        self.assertEqual(len(panel.pressure), 1)

    def test_both_sources(self):
        for mode in ("mujoco", "tsf"):
            panel = ServoSession(demo=True, mode=mode)
            now = time.monotonic()
            for i in range(5):
                panel.pressure.append((now - i * 0.02, 10, 11))
            for finger, force in enumerate((3, 60)):
                if mode == "tsf":
                    panel.tsf_zero[finger] = [0] * 28
                    panel.record_tsf_frame(finger, now, [round(force / TSF_FORCE_PER_COUNT)] + [0] * 27)
                else:
                    panel.mujoco_history[finger].append((now, force))
            with patch.object(panel, "reset_mujoco_trial") as reset:
                panel.start_follow({0: (0, 1 / TSF_FORCE_PER_COUNT, 4.74),
                                    1: (1, 1 / TSF_FORCE_PER_COUNT, 13.75)}, wearable_scale=3)
            try:
                if mode == "mujoco":
                    reset.assert_called_once_with()
                else:
                    reset.assert_not_called()
                end = time.monotonic() + 0.25
                while panel.state()["follow_targets"][0] is None and time.monotonic() < end:
                    time.sleep(0.001)
                self.assertEqual(panel.state()["follow_targets"], [1.0, 13.75])
                self.assertEqual(panel.state()["follow_scale"], 3)
            finally:
                panel.stop_and_release()
            self.assertEqual(panel.state()["last"], [205, 205])
            self.assertFalse(panel.state()["following"])


if __name__ == "__main__":
    unittest.main()

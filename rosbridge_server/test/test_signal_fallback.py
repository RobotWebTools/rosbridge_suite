"""
rosbridge_websocket must shut down cleanly where asyncio has no signal handlers.

On Windows, loop.add_signal_handler() raises NotImplementedError. Simulate that
on Linux by patching it in a child process, then check that SIGINT and SIGTERM
still stop the server cleanly.
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path

SCRIPT = Path(__file__).parents[1] / "scripts" / "rosbridge_websocket.py"

CHILD = """
import asyncio, runpy, sys

def add_signal_handler(*args, **kwargs):
    raise NotImplementedError

asyncio.SelectorEventLoop.add_signal_handler = add_signal_handler
script = sys.argv[1]
sys.argv = ["rosbridge_websocket", "--ros-args", "-p", "port:=0"]
runpy.run_path(script, run_name="__main__")
"""

STARTED = "Rosbridge WebSocket server started"
TIMEOUT = 20.0


class TestSignalFallback(unittest.TestCase):
    def run_until_signal(self, sig: signal.Signals) -> tuple[int, str]:
        proc = subprocess.Popen(  # noqa: S603
            [sys.executable, "-c", CHILD, str(SCRIPT)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env={**os.environ, "PYTHONUNBUFFERED": "1"},
        )
        assert proc.stdout is not None
        lines: list[str] = []
        started = threading.Event()

        def read() -> None:
            assert proc.stdout is not None
            for line in proc.stdout:
                lines.append(line)
                if STARTED in line:
                    started.set()

        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        try:
            deadline = time.monotonic() + TIMEOUT
            while not started.is_set() and proc.poll() is None and time.monotonic() < deadline:
                started.wait(0.1)
            # Give async_main a moment to get past the signal handler setup.
            time.sleep(1.0)
            self.assertIsNone(proc.poll(), "server exited early:\n" + "".join(lines))
            proc.send_signal(sig)
            returncode = proc.wait(timeout=TIMEOUT)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
        reader.join(timeout=5.0)
        return returncode, "".join(lines)

    def test_sigint(self) -> None:
        returncode, output = self.run_until_signal(signal.SIGINT)
        self.assertEqual(returncode, 0, output)
        self.assertIn("Exiting due to SIGINT", output)

    def test_sigterm(self) -> None:
        returncode, output = self.run_until_signal(signal.SIGTERM)
        self.assertEqual(returncode, 0, output)
        self.assertIn("Exiting due to SIGINT", output)


if __name__ == "__main__":
    unittest.main()

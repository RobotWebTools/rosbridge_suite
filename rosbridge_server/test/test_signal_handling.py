"""
rosbridge_websocket must shut down cleanly when it receives a signal.

This is checked with the regular asyncio signal handlers, and also where asyncio
has none (Windows), which is simulated by run_without_signal_handlers.py.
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
NO_SIGNAL_HANDLERS = Path(__file__).parent / "run_without_signal_handlers.py"

SERVER_ARGS = ["--ros-args", "-p", "port:=0"]
STARTED = "Rosbridge WebSocket server started"
TIMEOUT = 20.0


class TestSignalHandling(unittest.TestCase):
    def run_until_signal(
        self, sig: signal.Signals, *, without_signal_handlers: bool = False
    ) -> tuple[int, str]:
        """Start the server, send it sig, and return its exit code and output."""
        command = [sys.executable, str(SCRIPT), *SERVER_ARGS]
        if without_signal_handlers:
            command = [sys.executable, str(NO_SIGNAL_HANDLERS), str(SCRIPT), *SERVER_ARGS]

        proc = subprocess.Popen(  # noqa: S603
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env={**os.environ, "PYTHONUNBUFFERED": "1"},
        )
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

    def assert_clean_exit(self, sig: signal.Signals, *, without_signal_handlers: bool) -> None:
        returncode, output = self.run_until_signal(
            sig, without_signal_handlers=without_signal_handlers
        )
        self.assertEqual(returncode, 0, output)
        self.assertIn("Exiting due to SIGINT", output)

    def test_sigint(self) -> None:
        self.assert_clean_exit(signal.SIGINT, without_signal_handlers=False)

    def test_sigterm(self) -> None:
        self.assert_clean_exit(signal.SIGTERM, without_signal_handlers=False)

    def test_sigint_without_signal_handlers(self) -> None:
        self.assert_clean_exit(signal.SIGINT, without_signal_handlers=True)

    def test_sigterm_without_signal_handlers(self) -> None:
        self.assert_clean_exit(signal.SIGTERM, without_signal_handlers=True)


if __name__ == "__main__":
    unittest.main()

"""
Run a script in a process where asyncio has no signal handlers.

On Windows, loop.add_signal_handler() raises NotImplementedError. This simulates
that on any platform, so the signal.signal() fallback can be tested.

Usage: run_without_signal_handlers.py SCRIPT [ARGS...]
"""

from __future__ import annotations

import asyncio
import runpy
import sys
from typing import Any


def add_signal_handler(*_args: Any, **_kwargs: Any) -> None:  # noqa: ANN401
    raise NotImplementedError


if __name__ == "__main__":
    asyncio.SelectorEventLoop.add_signal_handler = add_signal_handler  # type: ignore[method-assign,assignment]
    script, *args = sys.argv[1:]
    sys.argv = [script, *args]
    runpy.run_path(script, run_name="__main__")

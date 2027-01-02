# SPDX-License-Identifier: GPL-2.0-only
"""
conftest.py - the suite's place in emu68-common's harness (emu68test.plugin:
--install-dir, --build-dir, --run-dir, the report, logic_program). README.md
says what the suite covers.
"""
from __future__ import annotations

from pathlib import Path

import pytest

TESTS = Path(__file__).resolve().parent
pytest.register_assert_rewrite("emu68test")

from emu68test import plugin  # noqa: E402

plugin.configure(plugin.Suite(name="xhci-legacy.device", component="emu68-xhci-driver-legacy", tests_dir=TESTS, ram="RAM:xhci-legacy"))
pytest_plugins = ["emu68test.plugin"]

# SPDX-License-Identifier: GPL-2.0-only
"""emu68-common's code gates (emu68test/gates.py) on the suite's own programs, and its check for addresses in the
source on all of the component."""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest

from emu68test.gates import Gates

pytestmark = pytest.mark.gates

COMPONENT = Path(__file__).resolve().parents[2]
CHECK = COMPONENT.parent / "emu68-common" / "scripts" / "address-literal-check.py"
GATES = Gates(root=COMPONENT, sources=sorted((COMPONENT / "tests" / "logic").glob("*.c")),
              allow_list=COMPONENT / "tests" / "complexity-allow.txt")


def test_every_function_of_the_programs_has_its_kernel_doc():
    assert GATES.kerneldoc_findings() == []


def test_every_function_of_the_programs_stays_within_the_complexity_limit():
    assert GATES.complexity_findings() == []


def test_no_peripheral_address_is_written_into_the_source():
    done = subprocess.run([sys.executable, "-I", str(CHECK), str(COMPONENT)], capture_output=True, text=True)
    assert done.returncode == 0, done.stdout + done.stderr

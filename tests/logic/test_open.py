# SPDX-License-Identifier: GPL-2.0-only
"""How a unit finds its controller and the RAM that reaches (UnitOpen() under vamos): the BCM2711's own from the
device tree, by the contract's rules (emu68-driver-stack/docs/devicetree-contract.md, 5.2 and 8.1), one on
PCIe through a fake pcie.library, the RP1's two in a Pi 5 with a fake interrupt.library or with
gic400.library alone, as on Emu68 26.0."""
from __future__ import annotations

from pathlib import Path

import pytest

pytestmark = pytest.mark.logic

OWN = Path(__file__).resolve().parents[1] / "trees"
BOARDS = ("cm4", "cm4-guest", "pi3-guest", "pi5", "pi5-v26", "pi5-guest")
LOW, HIGH = (0x01000000, 0x31A00000), (0x40000000, 0x78800000)      # a CM4's two blocks of RAM
RAM = (LOW[0], HIGH[1])
ALL = (0, 0xFFFFFFFF)
CAPLENGTH = 0x20
ONBOARD = "xhci@7e9c0000"
PCI_COMMAND_MASTER = 0x4
PCIE = "open=1"             # unit 0 is the board's own controller


@pytest.fixture
def steps(logic_program, tree_blobs):
    """What the driver did at each of the steps given, on a tree."""
    blobs = tree_blobs(*BOARDS, *(path.stem for path in OWN.glob("*.dts")), own=OWN)
    program = logic_program("LogicOpen")

    def run(tree: str, *given: str, version: int = 2) -> list[dict[str, str]]:
        _, _, *found = program.run(f"resource={version}", f"tree=TREES:{tree}.dtb", *given, volumes={"TREES": blobs}).steps()
        assert len(found) == len(given)
        return found

    return run


def offset(step: dict[str, str]) -> int:
    return int(step["offset_high"], 16) << 32 | int(step["offset_low"], 16)


def window(step: dict[str, str]) -> tuple[int, int]:
    return int(step["start"], 16), int(step["end"], 16)


def assert_refused(step: dict[str, str]) -> None:
    assert step["error"] != "0"
    assert (step["running"], step["owned"], step["claimed"]) == ("0", "no", "")


# ---- The BCM2711's own controller ----

@pytest.mark.parametrize("tree, registers, reached", [("cm4", 0xF89C0000, ALL), ("cm4-guest", 0xF29C0000, RAM)])
def test_the_cm4_s_controller_is_found_on_either_form_of_the_tree(steps, tree, registers, reached):
    """Today's form has the GPU's addresses, which are not taken for the CPU's (8.1)."""
    (step,) = steps(tree, "open=0")
    assert (step["error"], step["running"], step["claimed"], step["interrupt"]) == ("0", "1", ONBOARD, "208")
    assert int(step["registers"], 16) == registers
    assert int(step["operational"], 16) == registers + CAPLENGTH
    assert offset(step) == 0
    assert window(step)[0] <= RAM[0] and window(step)[1] >= RAM[1]
    assert reached in (ALL, window(step))


@pytest.mark.parametrize("tree, expected, reached", [
    ("moved", 0x40000000, RAM), ("past-32-bits", 0x10_00000000, RAM), ("second-block", 0, HIGH),
])
def test_the_dma_window_of_the_board_s_controller(steps, tree, expected, reached):
    (step,) = steps(tree, "open=0")
    assert (step["error"], offset(step), window(step)) == ("0", expected, reached)


@pytest.mark.parametrize("tree", ["disabled", "reserved", "no-reach", "no-interrupt", "pi3-guest"])
def test_a_controller_the_driver_may_not_or_cannot_use(steps, tree):
    (step,) = steps(tree, "open=0")
    assert_refused(step)


def test_a_controller_with_32_address_bits(steps):
    """5.3.6, AC64 of the xHCI Specification: RAM past them is out of its reach."""
    _, near = steps("moved", "narrow", "open=0")
    assert (near["error"], offset(near), window(near)) == ("0", 0x40000000, RAM)
    _, past = steps("past-32-bits", "narrow", "open=0")
    assert_refused(past)


def test_the_controller_is_known_by_what_it_is_not_by_its_name(steps):
    (step,) = steps("other-name", "open=0")
    assert (step["error"], step["claimed"], step["interrupt"]) == ("0", "usb@7ea00000", "209")


def test_two_drivers_do_not_share_the_controller(steps):
    _, refused, _, opened, closed = steps("cm4-guest", "claim", "open=0", "unclaim", "open=0", "close")
    assert_refused(refused)
    assert (opened["error"], opened["claimed"]) == ("0", ONBOARD)
    assert (closed["running"], closed["claimed"]) == ("0", "")


def test_a_failed_start_gives_the_controller_back(steps):
    _, failed, _, opened = steps("cm4-guest", "failing=1", "open=0", "failing=0", "open=0")
    assert_refused(failed)
    assert opened["error"] == "0"


# ---- A controller on PCIe ----

@pytest.mark.parametrize("bus", ["0,0", "0,0x40000000", "0x10,0", "0x12,0xC0000000"])
def test_the_dma_offset_and_the_window_of_a_board(steps, bus):
    high, low = (int(half, 16) for half in bus.split(","))
    *_, step = steps("cm4-guest", f"offset={bus}", "window=0x40000000,0x80000000", PCIE)
    assert (step["error"], step["running"], step["owned"], step["masters"]) == ("0", "1", "yes", "1")
    assert (int(step["registers"], 16), step["claimed"]) == (0x1000, "")
    assert (offset(step), window(step)) == (high << 32 | low, (0x40000000, 0x80000000))


@pytest.mark.parametrize("tags, expected", [(1, 0x10_00000000), (0, 0)])
def test_an_older_pcie_library(steps, tags, expected):
    """What it does not know stays as it is: all RAM, at its own address."""
    *_, step = steps("cm4-guest", "offset=0x10,0", "window=0,0x1000", f"library={tags}", PCIE)
    assert (step["error"], offset(step), window(step)) == ("0", expected, ALL)


@pytest.mark.parametrize("libraries", [(), ("interrupts=0",)])
def test_the_cm4_s_controller_takes_its_line_from_either_interrupt_library(steps, libraries):
    """interrupt.library, or gic400.library on an Emu68 without it: the same number, a level as the tree says."""
    *_, step = steps("cm4-guest", *libraries, "open=0")
    assert (step["error"], step["interrupt"], step["flags"]) == ("0", "208", "0")


def test_without_an_interrupt_library_only_a_board_on_pcie_opens(steps):
    """The board's interrupt is pcie.library's, so the driver asks for no interrupt library there."""
    _, _, onboard, board = steps("cm4-guest", "interrupts=0", "gic400=0", "open=0", PCIE)
    assert_refused(onboard)
    assert (board["error"], board["owned"]) == ("0", "yes")


@pytest.mark.parametrize("board", ["taken=1", "mapped=0", "vendor=0xffff"])
def test_a_board_the_driver_cannot_use(steps, board):
    _, step = steps("cm4-guest", board, PCIE)
    assert_refused(step)
    assert step["masters"] == "0"


def test_a_failed_start_gives_the_board_back(steps):
    _, failed, _, opened, closed = steps("cm4-guest", "failing=1", PCIE, "failing=0", PCIE, "close")
    assert_refused(failed)
    assert (opened["error"], opened["owned"]) == ("0", "yes")
    assert (closed["running"], closed["owned"]) == ("0", "no")


def test_the_second_board_does_not_exist(steps):
    (step,) = steps("cm4-guest", "open=2")
    assert_refused(step)


@pytest.mark.parametrize("stuck", ["stuck=0", "stuck=1"])
def test_a_board_is_left_quiet_for_the_next_session(steps, stuck):
    """ColdReboot() restarts the 68k alone: the controller is halted, its interrupt goes off, it is reset (5.4.1 of the
    xHCI Specification: no register is written meanwhile), and its bus mastering goes off, also when the reset fails.
    The command register's other bits stay, and nothing is freed or given back."""
    _, opened, left = steps("cm4-guest", stuck, PCIE, "reset")
    before, after = (int(step["command"], 16) for step in (opened, left))
    assert before & PCI_COMMAND_MASTER
    assert after == before & ~PCI_COMMAND_MASTER
    assert (left["halt_call"], left["shutdown_call"], left["reset_call"]) == ("1", "2", "3")
    assert (left["running"], left["owned"]) == ("1", "yes")


# ---- The Pi 5's, in its RP1 ----

PI5_RAM = (0x01000000, 0x78000000)
RP1_OFFSET = 0x10_00000000
EDGE = "1"          # INTF_EDGE


@pytest.mark.parametrize("tree", ["pi5-guest", "pi5-dma-order", "pi5-usb-order"])
@pytest.mark.parametrize("unit, registers, line", [(0, 0xF3200000, 31), (1, 0xF3300000, 36)])
def test_the_pi_5_s_controllers(steps, tree, unit, registers, line):
    """In the order of their registers, whichever the resource finds first. The RP1 has the RAM at two offsets."""
    (step,) = steps(tree, f"open={unit}")
    assert (step["error"], step["claimed"]) == ("0", f"bcm2712-xhci-{unit}")
    assert (step["interrupt"], step["flags"]) == (str(1000 + line), EDGE)
    assert (int(step["registers"], 16), int(step["operational"], 16)) == (registers, registers + CAPLENGTH)
    assert (offset(step), window(step)) == (RP1_OFFSET, PI5_RAM)


@pytest.mark.parametrize("unit, registers, node", [(0, 0xF3200000, "usb@200000"), (1, 0xF3300000, "usb@300000")])
def test_a_pi_5_controller_s_usb_core_is_set_up_before_it_starts(steps, unit, registers, node):
    """As its own node asks. The one on PCIe is no such core."""
    (step,) = steps("pi5-guest", f"open={unit}")
    assert (int(step["core"], 16), step["core_node"]) == (registers, node)
    (step,) = steps("pi5-guest", "open=2")
    assert (int(step["core"], 16), step["core_node"]) == (0, "")


def test_a_pi_5_controller_with_32_address_bits(steps):
    """The higher addresses are out of its reach, the RAM's own are not."""
    _, step = steps("pi5-guest", "narrow", "open=0")
    assert (step["error"], offset(step), window(step)) == ("0", 0, PI5_RAM)


def test_the_pi_5_s_pcie_controllers_follow(steps):
    (step,) = steps("pi5-guest", "open=2")
    assert (step["error"], step["owned"]) == ("0", "yes")


def test_a_controller_that_is_not_for_drivers_has_no_unit(steps):
    (step,) = steps("pi5-one-usb", "open=0")
    assert (step["error"], int(step["registers"], 16)) == ("0", 0xF3300000)
    (step,) = steps("pi5-one-usb", "open=1")
    assert (step["error"], step["owned"]) == ("0", "yes")


# Emu68 26.0 and the tree of the later ones, with gic400.library alone
WITHOUT_INTERRUPT_LIBRARY = ("interrupts=0", "gic400=1")
ENABLE, ACKNOWLEDGE, WAITS = 0x1, 0x4, 0x8      # the bits of a line's register in the RP1's interrupt block


@pytest.mark.parametrize("tree, version", [("pi5-v26", 1), ("pi5-guest", 1), ("pi5-guest", 2)])
@pytest.mark.parametrize("unit, registers, line, number", [(0, 0xF3200000, 31, 191), (1, 0xF3300000, 36, 196)])
def test_a_pi_5_without_interrupt_library(steps, tree, version, unit, registers, line, number):
    """The controller has the GIC's interrupt that Emu68 connected its line to. Emu68 set the line up to wait for an
    acknowledge after each interrupt, which nobody gives there: that is off, and the line sends."""
    *_, step = steps(tree, *WITHOUT_INTERRUPT_LIBRARY, f"open={unit}", version=version)
    assert (step["error"], step["claimed"]) == ("0", f"bcm2712-xhci-{unit}")
    assert (step["interrupt"], step["flags"]) == (str(number), EDGE)
    assert int(step["rp1_line"]) == line
    assert int(step["rp1_bits"]) & (ENABLE | ACKNOWLEDGE | WAITS) == ENABLE | ACKNOWLEDGE
    assert (int(step["registers"], 16), int(step["operational"], 16)) == (registers, registers + CAPLENGTH)
    assert (offset(step), window(step)) == (RP1_OFFSET, PI5_RAM)


def test_with_interrupt_library_the_line_is_left_to_it(steps):
    (step,) = steps("pi5-guest", "open=0")
    assert (step["error"], step["rp1_line"]) == ("0", "-1")


def test_a_pi_5_without_any_interrupt_library(steps):
    *_, refused, _, opened = steps("pi5-guest", "interrupts=0", "gic400=0", "open=0", "interrupts=1", "open=0")
    assert_refused(refused)
    assert opened["error"] == "0"


@pytest.mark.parametrize("tree", ["pi5-v26-no-usb-node", "pi5-v26-other-usb-node"])
def test_an_emu68_that_does_not_give_the_gic_s_interrupt(steps, tree):
    """The line is not touched either."""
    *_, step = steps(tree, *WITHOUT_INTERRUPT_LIBRARY, "open=0", version=1)
    assert_refused(step)
    assert step["rp1_line"] == "-1"


def test_a_failed_start_gives_the_pi_5_s_controller_back(steps):
    _, failed, _, opened, closed = steps("pi5-guest", "failing=1", "open=1", "failing=0", "open=1", "close")
    assert_refused(failed)
    assert opened["error"] == "0"
    assert (closed["running"], closed["claimed"]) == ("0", "")


@pytest.mark.parametrize("libraries", [(), WITHOUT_INTERRUPT_LIBRARY])
@pytest.mark.parametrize("tree", ["pi5-no-dma", "pi5-no-line", "pi5-other-line"])
def test_a_pi_5_controller_without_ram_or_interrupt(steps, tree, libraries):
    """None of the RAM in reach, no interrupt in the tree, or one that is not the RP1's or interrupt.library refuses."""
    *_, step = steps(tree, *libraries, "open=0")
    assert_refused(step)

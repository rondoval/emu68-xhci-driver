# SPDX-License-Identifier: GPL-2.0-only
"""Every address the controller gets (the driver under vamos, against the controller of xhc.c): it finds the rings,
the contexts and the data by its own addresses alone, whatever lies between the bus and the 68k. The section numbers
are those of the xHCI Specification 1.2b."""
from __future__ import annotations

from pathlib import Path

import pytest

pytestmark = pytest.mark.logic

OWN = Path(__file__).resolve().parents[1] / "trees"
FAR = 0x50000000                    # where the place "far" is (dma.c)
WINDOW = 0x10000                    # 6.4.1: no TRB's buffer goes over a multiple of this
PACKET_ISO = 192
CROSSING = 0x1_00000000 - FAR - 0x100000    # 1 MiB into "far" the bus address passes 4 GiB
OFFSETS = [
    pytest.param(0, id="none"),
    pytest.param(0x40000000, id="low"),
    pytest.param(0x10_00000000, id="past-32-bits"),
    pytest.param(CROSSING, id="crossing-4-GiB"),
    pytest.param(0x1_00000000 - 0x100000, id="crossing-4-GiB-in-the-pool"),
]
EINVAL, ENOMEM = "-1", "-7"        # errors.h of emu68-common
ERR_HCI_ERROR, ERR_DEVICE_STALL, ERR_TIMEOUT, ERR_ALLOC_ERROR = "3", "4", "6", "12"  # hcd_api.h
USB2, USB3 = 1, 3                  # root ports of xhc.c; the device has another one
HIGH, SUPER = 3, 4                 # speeds (xhc.h)
CONNECTION, ENABLE, RESET = 0x1, 0x2, 0x10              # wPortStatus (USB 2.0 11.24.2.7)
PORT_STATES = CONNECTION | ENABLE | RESET
C_CONNECTION, C_RESET = 0x1, 0x10  # wPortChange
CLEAR_C_RESET = 20                 # its feature selector
DEVICE_SEEN = f"port_clear=2,{CLEAR_C_RESET}"    # the change of the device's own port: one hub has all the ports


@pytest.fixture
def run(logic_program, tree_blobs):
    """Run LogicDma: what it prints at each step, none of whose addresses led the controller astray."""
    blobs = tree_blobs("vamos-ram", own=OWN)
    program = logic_program("LogicDma")

    def steps(*given: str) -> list[dict[str, str]]:
        found = program.run("tree=TREES:vamos-ram.dtb", *given, volumes={"TREES": blobs}).steps()
        assert len(found) == len(given) + 1
        for step in found:
            assert (step["strays"], step["broken"]) == ("0", "0"), "an address led the controller astray"
            assert step["spoiled"] == "0", "a device was sent other data"
            assert step["repeats"] == "0", "a packet was dropped as one that had come before"
            assert step["cache_strays"] == "0", "a cache operation missed the controller's RAM"
            assert step["locks"] == "0", "a semaphore is still held"
        return found[1:]

    return steps


def at(offset: int) -> str:
    """An offset as the start steps take it."""
    return f"{offset >> 32:#x},{offset & 0xffffffff:#x}"


@pytest.fixture(params=OFFSETS)
def steps(request, run):
    """What the controller saw at each of the steps given, with a device already there."""
    def after(*given: str) -> list[dict[str, str]]:
        started, device, *found = run(f"start={at(request.param)}", "device", *given)
        assert (started["error"], device["error"], device["slots"]) == ("0", "0", "1")
        return found

    return after


def moved(step: dict[str, str]) -> tuple[str, int, int]:
    """Where the step's one transfer was, its bytes, and the TRBs it was made of."""
    assert (step["error"], step["completed"], step["transfers"], step["data"]) == ("0", "1", "1", "yes")
    assert step["actual"] == step["bytes"]
    return step["place"], int(step["bytes"]), int(step["buffers"])


def status(step: dict[str, str]) -> int:
    """wPortStatus, of a step that reads it."""
    return int(step["port_status"], 16)


# ---- Transfers ----

@pytest.mark.parametrize("transfer", [
    "control_in=ram,0,64", "control_out=ram,0,300", "read=ram,0,4096", "write=ram,0,4096", "poll=ram,0,64",
    f"iso_read=ram,0,{PACKET_ISO}", f"iso_write=ram,0,{PACKET_ISO}",
])
def test_the_data_of_a_transfer(steps, transfer):
    (step,) = steps(transfer)
    assert moved(step) == ("buffer", int(transfer.split(",")[2]), 1)


@pytest.mark.parametrize("transfer", [
    "control_in=slow,0,64", "control_out=slow,0,300", "read=slow,0,5000", "write=slow,0,100000", "poll=slow,0,64",
    f"iso_read=slow,0,{PACKET_ISO}", f"iso_write=slow,0,{PACKET_ISO}", "control_in=ram,1,64", "poll=ram,3,64",
])
def test_a_buffer_the_controller_cannot_use_is_copied_through_the_pool(steps, transfer):
    """RAM it does not reach, and data from a device that shares a cache line."""
    first, again = steps(transfer, transfer)
    assert moved(first)[:2] == moved(again)[:2] == ("pool", int(transfer.split(",")[2]))
    assert first["held"] == again["held"], "a buffer was not given back"


@pytest.mark.parametrize("command", ["read", "write"])
@pytest.mark.parametrize("start,size,buffers", [
    pytest.param(0, WINDOW, 1, id="one-window"),
    pytest.param(WINDOW - 0x200, 0x400, 2, id="over-a-boundary"),
    pytest.param(0, 2 * WINDOW + 0x200, 3, id="three-windows"),
])
def test_a_buffer_is_cut_where_a_trb_s_has_to_end(steps, command, start, size, buffers):
    (step,) = steps(f"{command}=ram,{start},{size}")
    assert moved(step) == ("buffer", size, buffers)


@pytest.mark.parametrize("start,size", [(0, 0x400000), (0xC0000, 0x80000), (0x200, 0x800000)])
def test_a_large_transfer(steps, start, size):
    """Through several ring segments, and past 4 GiB inside it at one of the offsets."""
    (step,) = steps(f"read=far,{start:#x},{size:#x}")
    assert moved(step) == ("buffer", size, -(-(start % WINDOW + size) // WINDOW))


def test_a_long_transfer_from_a_device_that_shares_its_first_and_last_cache_line(steps):
    step, again = steps("read=ram,5,100000", "read=ram,5,100000")
    assert moved(step)[:2] == moved(again)[:2] == ("pool", 100000)
    assert step["held"] == again["held"]


@pytest.mark.parametrize("stream,place", [
    ("audio_out=ram,40", "buffer"),
    ("audio_out=slow,40", "pool"),
    pytest.param("audio_in=ram,40", "pool", id="audio_in=ram,40: always through the driver's own buffers"),
    ("audio_out=ram,700", "buffer"),
    ("audio_in=ram,700", "pool"),
])
def test_an_audio_stream(steps, stream, place):
    """700 packets go round the ring more than once."""
    step, again = steps(stream, stream)
    packets = int(step["completed"])
    assert (step["error"], step["data"], step["place"]) == ("0", "yes", place)
    assert packets >= int(stream.split(",")[1])
    assert int(step["transfers"]) == packets
    assert int(step["actual"]) == int(step["bytes"]) == packets * PACKET_ISO
    assert step["held"] == again["held"]


# ---- Rings ----

def test_a_ring_that_wraps(steps):
    for step in steps("queue=200", "queue=200", "queue=200"):
        assert (step["error"], step["data"], step["place"]) == ("0", "yes", "buffer")
        assert int(step["completed"]) == int(step["transfers"]) == 200


def test_a_ring_that_grows(steps):
    before, *grown = steps("read=ram,0,0", "queue=900", "queue=900", "queue=900")
    for step in grown:
        assert (step["error"], step["data"], step["place"]) == ("0", "yes", "buffer")
        assert int(step["completed"]) == int(step["transfers"]) == 900
    assert int(grown[0]["held"]) > int(before["held"]), "the ring did not grow: 900 reads do not test that"
    assert grown[2]["held"] == grown[0]["held"]


def test_a_ring_that_grows_after_it_wrapped(steps):
    """The transfers that wrapped to the start of the segment the ring began in stay ahead of the new segments."""
    before, step = steps("queue=10", "queue=600")
    assert (step["error"], step["completed"], step["data"]) == ("0", "600", "yes")
    assert int(step["held"]) > int(before["held"]), "the ring did not grow: 600 reads do not test that"


def test_a_ring_that_grows_after_an_odd_number_of_wraps(steps):
    """4.9.2.3: at cycle state 0 the new segments' TRBs, Link TRBs too, start with their cycle bits set to 1."""
    before, *grown = steps("queue=300", "queue=900", "queue=900", "queue=900")
    for step in grown:
        assert (step["error"], step["completed"], step["data"]) == ("0", "900", "yes")
    assert int(grown[0]["held"]) > int(before["held"]), "the ring did not grow: 900 reads do not test that"


@pytest.mark.parametrize("count", [3, 300])
def test_transfers_that_are_aborted(steps, count):
    """4.6.9 and 4.6.10: the endpoint stops where the controller says, and goes on behind what is taken away."""
    step, after = steps(f"abort={count}", "read=ram,0,512")
    assert (step["error"], step["data"]) == ("0", "yes")
    assert (int(step["completed"]), step["aborted"], int(step["transfers"])) == (count + 1, "2", count - 1)
    assert moved(after) == ("buffer", 512, 1)


def test_the_other_transfers_after_an_abort(steps):
    """4.6.9: a stopped endpoint goes on when software rings its doorbell."""
    (step,) = steps("abort_last=3")
    assert (step["completed"], step["aborted"], step["transfers"]) == ("3", "2", "1")


@pytest.mark.parametrize("count", [3, 300])
def test_an_abort_while_another_one_ends(steps, count):
    """4.6.10: the endpoint is still stopped when the Set TR Dequeue Pointer for the first one completes."""
    step, after = steps(f"abort_late={count}", "read=ram,0,512")
    assert (step["error"], step["data"]) == ("0", "yes")
    assert (int(step["completed"]), step["aborted"], int(step["transfers"])) == (count, "2", count - 2)
    assert moved(after) == ("buffer", 512, 1)


@pytest.mark.parametrize("aborted,came", [
    pytest.param(0, WINDOW, id="that-one-between-trbs"), pytest.param(0, WINDOW + 1000, id="that-one-in-a-trb"),
    pytest.param(1, WINDOW, id="the-next-one-between-trbs"), pytest.param(1, WINDOW + 1000, id="the-next-one-in-a-trb"),
])
def test_an_abort_in_the_middle_of_a_transfer(steps, aborted, came):
    """4.6.9: the transfer that stays goes on where the endpoint stopped. Started again, its TRB would move more."""
    step, after = steps(f"abort_inside={aborted},{came}", "read=ram,0,512")
    assert (step["error"], step["data"], step["completed"], step["aborted"]) == ("0", "yes", "2", "1")
    assert int(step["bytes"]) == (came + 64 if aborted == 0 else 2 * WINDOW)
    assert int(step["transfers"]) == (2 if aborted == 0 else 1)
    assert moved(after) == ("buffer", 512, 1)


@pytest.mark.parametrize("count,ended", [pytest.param(3, 1, id="one"), pytest.param(3, 2, id="all-before-it"),
                                         pytest.param(300, 255, id="a-whole-segment")])
def test_an_abort_when_transfers_ahead_of_it_have_just_ended(steps, count, ended):
    """4.6.9: their events come before the one of the Stop Endpoint. After a whole segment the endpoint stops at a Link
    TRB, which belongs to no transfer."""
    step, after = steps(f"abort_behind={count},{ended}", "read=ram,0,512")
    assert (step["error"], step["data"]) == ("0", "yes")
    assert (int(step["completed"]), step["aborted"], int(step["transfers"])) == (count, "1", count - 1)
    assert moved(after) == ("buffer", 512, 1)


def test_reads_that_wait_for_a_place_on_the_ring_are_copied_through_the_pool_too(steps):
    """The ring cannot grow without memory. All of the bounce buffers there are come back each time."""
    found = steps("write=slow,0,5000", "exhaust", "queue_behind=8", "queue_behind=8", "queue_behind=8")
    for step in found[2:]:
        assert (step["error"], step["completed"], step["data"]) == ("0", "608", "yes")


def test_a_control_transfer_after_a_stall(steps):
    step, after = steps("stall_control", "control_in=ram,0,64")
    assert (step["error"], step["completed"]) == (ERR_DEVICE_STALL, "1")
    assert moved(after) == ("buffer", 64, 1)


def test_a_bulk_transfer_after_a_halt_was_cleared(steps):
    step, after = steps("stall_bulk", "read=ram,0,512")
    assert (step["error"], step["completed"]) == (ERR_DEVICE_STALL, "2")
    assert moved(after) == ("buffer", 512, 1)


def test_a_halt_cleared_that_there_was_not(steps):
    """The request starts the device's data toggle or sequence number anew all the same (USB 2.0 9.4.5), so the
    controller's has to start anew with it, before the request is answered."""
    _, cleared, after = steps("read=ram,0,512", "clear_halt", "read=ram,0,512")
    assert (cleared["error"], cleared["completed"]) == ("0", "1")
    assert moved(after) == ("buffer", 512, 1)


def test_a_halt_cleared_when_the_controller_does_not_follow(steps):
    """The request fails, for the two sides are apart, and another one brings them together."""
    _, refused, cleared, after = steps("read=ram,0,512", "clear_refused", "clear_halt", "read=ram,0,512")
    assert (refused["error"], refused["completed"]) == (ERR_HCI_ERROR, "1")
    assert (cleared["error"], cleared["completed"]) == ("0", "1")
    assert moved(after) == ("buffer", 512, 1)


@pytest.mark.parametrize("quiet,waited", [
    pytest.param(100, "yes", id="that-answers-late"), pytest.param(1500, "no", id="that-does-not-answer"),
])
def test_a_control_transfer_after_a_stall_behind_a_hub(steps, quiet, waited):
    """4.6.8: nothing goes to the endpoint before the hub's translator has let go of the refused transfer. A hub
    that does not answer holds it up for a second only."""
    hub, step, after = steps("hub", f"stall_behind_hub={quiet}", "read=ram,0,512")
    assert (hub["error"], hub["slots"]) == ("0", "3")
    assert (step["error"], step["completed"], step["actual"]) == (ERR_DEVICE_STALL, "2", "64")
    assert step["data"] == waited
    assert moved(after) == ("buffer", 512, 1)


@pytest.mark.parametrize("hang", ["timeout", "timeout_queued"])
def test_a_command_that_hangs_is_aborted(steps, hang):
    """4.6.1.2: the command ring starts again behind it, with the next command when one waits."""
    step, after = steps(hang, "read=ram,0,512")
    assert (step["error"], step["slots"]) == (ERR_TIMEOUT, "1")
    assert moved(after) == ("buffer", 512, 1)


@pytest.mark.parametrize("before,slots", [([], 1), (["destroy"], 0), (["stall_control"], 1),
                                          (["stall_control", "destroy"], 0)])
def test_the_command_ring_goes_on_from_any_place(steps, before, slots):
    """5.4.5: its pointer counts groups of four commands, so those before the next one must not run again. Each command
    before the one that hangs moves it by a place: an Enable Slot that runs twice takes a second slot."""
    *_, step, _, device, read = steps(*before, "timeout", "destroy", "device", "read=ram,0,512")
    assert (step["error"], step["slots"]) == (ERR_TIMEOUT, str(slots))
    assert (device["error"], device["slots"]) == ("0", "1")
    assert moved(read) == ("buffer", 512, 1)


# ---- The device and the driver ----

def test_devices_that_come_and_go(steps):
    gone, back, read, gone_again = steps("destroy", "device", "read=ram,0,512", "destroy")
    assert (gone["error"], gone["slots"]) == ("0", "0")
    assert (back["error"], back["slots"]) == ("0", "1")
    assert moved(read) == ("buffer", 512, 1)
    assert gone_again["held"] == gone["held"]


def test_no_memory_is_left_behind(steps):
    *_, stopped = steps("read=slow,0,5000", "write=slow,0,100000", "audio_in=ram,40", "stop")
    assert stopped["taken"] == "0"


@pytest.mark.parametrize("transfer", ["read=slow,0,0x30000", "write=slow,0,0x30000"])
def test_a_transfer_is_refused_when_there_is_no_memory_to_copy_it_through(steps, transfer):
    """And not handed to the controller with an address it does not reach."""
    _, step, _, after = steps("exhaust", transfer, "refill", transfer)
    assert (step["error"], step["transfers"]) == (ERR_ALLOC_ERROR, "0")
    assert moved(after)[0] == "pool"


def test_a_transfer_there_is_no_memory_to_track(steps):
    """It is answered, its bounce buffer comes back, and the controller never sees it. The endpoint is lost until the
    device is configured again."""
    before, step, _, _, after = steps("read=slow,0,0x30000", "read_untracked=slow,0,0x30000", "destroy", "device",
                                      "read=slow,0,0x30000")
    assert (step["error"], step["completed"], step["transfers"]) == (ERR_ALLOC_ERROR, "1", "0")
    assert step["held"] == before["held"]
    assert moved(after)[:2] == ("pool", 0x30000)


@pytest.mark.parametrize("segments", [pytest.param(1, id="control"), pytest.param(3, id="next")])
def test_a_device_there_is_no_memory_for_a_whole_ring_of(run, segments):
    """A ring starts with two segments. The one that got only its first, the control endpoint's or the next, is freed,
    and the device works once there is memory."""
    _, _, failed, _, _, _, read = run("start=0,0", f"segments={segments}", "device", "segments_back", "destroy", "device",
                                      "read=ram,0,512")
    assert failed["error"] == ERR_ALLOC_ERROR
    assert moved(read) == ("buffer", 512, 1)


@pytest.mark.parametrize("number", range(1, 13))
def test_a_device_with_an_allocation_that_fails(run, number):
    """Each in turn, up to those of the control endpoint and the first after them. The controller gets no address of a
    ring that is not there, and the device can be made again."""
    *_, read = run("start=0,0", f"fail={number}", "device", "fail=0", "destroy", "device", "read=ram,0,512")
    assert moved(read) == ("buffer", 512, 1)


def test_no_start_with_an_allocation_that_fails(run):
    """Each in turn, until there are no more. All of the memory comes back."""
    for number in range(1, 100):
        _, step = run(f"fail={number}", "start=0,0")
        if step["error"] == "0":
            break
        assert (step["error"], step["taken"]) == (ENOMEM, "0"), f"allocation {number}"
    assert 10 < number < 99, "the start has other allocations than this test takes it to have"


# ---- The root hub ----

@pytest.mark.parametrize("feature,port,speed", [
    pytest.param("port_reset", USB2, HIGH, id="usb2"), pytest.param("port_reset", USB3, SUPER, id="usb3"),
    pytest.param("port_warm_reset", USB3, SUPER, id="usb3-warm"),
])
def test_a_port_reset_holds_nothing_up(run, feature, port, speed):
    """4.19.5: the request is answered while the reset runs (a wait for its end would end the run, see ask_port()), and
    the transfers of a device on another port go on. The hub class learns of the end as a change of the port, a USB 2 hub's
    for all of them: the stack is shown no other."""
    *_, asked, during, waits, read, ended, after = run(
        "start=0,0", "device", DEVICE_SEEN, f"port_plug={port},{speed}", f"port_clear={port},{CLEAR_C_RESET}",
        f"{feature}={port}", f"port_status={port}", f"port_watch={port}", "read=ram,0,512",
        f"port_end={port},{speed}", f"port_status={port}")
    assert (asked["error"], asked["resets"]) == ("0", "1")
    assert (status(during) & PORT_STATES, int(during["port_change"], 16)) == (CONNECTION | RESET, 0)
    assert (waits["error"], waits["completed"]) == ("0", "0")
    assert moved(read) == ("buffer", 512, 1)
    assert (ended["error"], ended["completed"]) == ("0", "1")
    assert (status(after) & PORT_STATES, int(after["port_change"], 16)) == (CONNECTION | ENABLE, C_RESET)


def test_a_port_whose_link_does_not_come_up(run):
    """The Error state, and a reset that does not help: that is a change as well. The one from before is cleared as the
    reset starts: still set, it would keep the event for the end away (4.19.2)."""
    *_, asked, waits, read, ended, after = run(
        "start=0,0", "device", DEVICE_SEEN, f"port_break={USB3}", f"port_reset={USB3}", f"port_watch={USB3}",
        "read=ram,0,512", f"port_end={USB3},0", f"port_status={USB3}")
    assert (asked["error"], asked["resets"]) == ("0", "1")
    assert (waits["error"], waits["completed"]) == ("0", "0")
    assert moved(read) == ("buffer", 512, 1)
    assert (ended["error"], ended["completed"]) == ("0", "1")
    assert status(after) & PORT_STATES == 0
    assert int(after["port_change"], 16) == C_CONNECTION | C_RESET


@pytest.mark.parametrize("port,speed", [pytest.param(USB2, HIGH, id="usb2"), pytest.param(USB3, SUPER, id="usb3")])
def test_a_port_reset_asked_for_again(run, port, speed):
    """While the first one runs it is the same one; afterwards it is another."""
    *_, asked, again, _, later = run(
        "start=0,0", "device", f"port_plug={port},{speed}", f"port_reset={port}", f"port_reset={port}",
        f"port_end={port},{speed}", f"port_reset={port}")
    assert [(step["error"], step["resets"]) for step in (asked, again, later)] == [("0", "1"), ("0", "1"), ("0", "2")]


# ---- A PC's firmware ----

@pytest.mark.parametrize("firmware", ["firmware=1", "firmware=0"])
def test_a_controller_is_taken_over_from_the_firmware(run, firmware):
    """4.22.1, 7.1: before the first command to the controller (xhc.c counts one that comes too early as broken), also
    from a firmware that does not answer. Its interrupts are off, its events cleared, the reserved bits as they were."""
    _, started, _, read, _, again = run(firmware, "start=0,0", "device", "read=ram,0,512", "stop", "start=0,0")
    for step in (started, again):
        assert step["error"] == "0"
        assert (int(step["legacy_support"], 16), int(step["legacy_control"], 16)) == (0xA5540001, 0x000E1FEE)
    assert moved(read) == ("buffer", 512, 1)


# ---- What the controller reaches ----

@pytest.mark.parametrize("offset", OFFSETS)
def test_ram_outside_the_controller_s_window_is_copied_through_ram_inside(run, offset):
    """A window of the pool's RAM alone: the "ram" place is Emu68's too, but not the controller's."""
    *_, read, write, control, audio = run(f"start_pool={at(offset)}", "device", "read=ram,0,5000", "write=ram,0,5000",
                                          "control_in=ram,0,64", "audio_out=ram,40")
    assert moved(read)[:2] == moved(write)[:2] == ("pool", 5000)
    assert moved(control)[:2] == ("pool", 64)
    assert (audio["error"], audio["place"]) == ("0", "pool")


@pytest.mark.parametrize("offset", [0, 0x40000000])
def test_a_controller_without_64_bit_addresses(run, offset):
    """5.3.6, AC64: it works as long as the RAM is below 4 GiB on the bus."""
    *_, read = run(f"start_32bit={at(offset)}", "device", "read=ram,0,512")
    assert moved(read) == ("buffer", 512, 1)


def test_a_controller_without_64_bit_addresses_gets_no_ram_past_them(run):
    """The pool's RAM is below 4 GiB on the bus and "far" is not: it would have to be copied, and cannot be."""
    *_, near, _, far = run(f"start_32bit={at(0x1_00000000 - FAR)}", "device", "read=ram,0,512", "exhaust",
                           "read=far,0,0x30000")
    assert moved(near) == ("buffer", 512, 1)
    assert (far["error"], far["transfers"]) == (ERR_ALLOC_ERROR, "0")


def test_no_start_when_the_controller_reaches_no_ram(run):
    (step,) = run(f"start_32bit={at(0x10_00000000)}")
    assert (step["error"], step["taken"]) == (ENOMEM, "0")


def test_no_start_at_an_offset_that_moves_the_64_kb_boundaries(run):
    """6.4.1: the buffers are cut by their 68k addresses."""
    (step,) = run(f"start={at(0x8000)}")
    assert (step["error"], step["taken"]) == (EINVAL, "0")

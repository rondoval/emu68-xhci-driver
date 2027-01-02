# xhci-legacy.device test suite

Host tests: the driver's own sources, built as m68k programs and run under vamos. They touch no
register and need no Amiga. What only hardware shows (the controller itself, interrupts, caches,
real devices) is not covered here.

```sh
tests/run.sh host             # everything, a minute
tests/run.sh host -k audio    # pytest options go through
```

The suite builds on the stack's common test harness (emu68-common's `testing/README.md`), which it takes
from the stack's install tree, so build this component first, from the root of the stack:
`scripts/docker-build.sh --target emu68-xhci-driver-legacy`. It also needs vamos and `dtc`. The first
run makes `tests/.venv`. For a build in other folders set `EMU68_TESTING` to
`<install dir>/share/emu68-testing` and give `--build-dir` and `--install-dir`.

| Part | What it covers |
|---|---|
| `logic/dma.c`, `test_dma.py` | `LogicDma`: every address the controller gets, from the rings and contexts to the transfers' data, the way back from its events, and how the resets of its root ports run. It sends a USB stack's requests to the unit task's `ProcessCommand()` |
| `logic/open.c`, `test_open.py` | `LogicOpen`: how a unit finds its controller, on the boards' device trees, those in `trees/`, a fake `pcie.library` and a fake `interrupt.library`, or with `gic400.library` alone, and the RAM it reaches; how one on PCIe is left when the 68k restarts |
| `logic/xhc.c`, `xhc.h` | The controller that `LogicDma` runs against |
| `logic/registers.h` | Leads the driver's register writes to it |
| `trees/` | Device trees of no real board, each the CM4's or the PI5's with one thing changed |
| `gates/` | Kernel-doc and complexity of the programs; no peripheral address written into the component's source |

**The controller has a controller's knowledge.** It gets its registers and the distance between the bus
and the 68k's RAM from the test, never from the driver. It takes the commands and transfers from the
rings, follows the pointers as the xHCI Specification 1.2b says, moves the data, checks what it sends to a
device, and posts the events. What would lead a real one astray makes the test fail:

- `strays`: an address that leads to no RAM the controller reaches, one that lacks the offset or its high
  half for example.
- `broken`: a structure over a page boundary (table 6-1), a buffer over a 64 KB one (6.4.1), a TD handed
  over in part, a command to a controller that a PC's firmware still runs (4.22.1).
- `spoiled`: a device was sent other data.
- `repeats`: only one side of an endpoint started its data toggle or sequence number anew, and a packet was
  dropped for it.
- `cache_strays`: a cache operation outside that RAM.

**The offsets** are 0, as on a Pi 4, one below 4 GiB, one past 32 bits, one that puts the 4 GiB boundary
inside a transfer, and one that puts it where the driver's own structures are. Every test of
`test_dma.py` that starts with a device runs with each.

**The places** for buffers: `ram` the controller reaches, `slow` it does not, as Chip RAM. `far` is a range
of addresses with no memory behind it, for transfers larger than vamos's 8 MiB: the controller compares
addresses there and moves nothing.

**A step after another shows what is left behind:** `held` is what the driver holds of its DMA pool, and
goes back to the value before the step; `taken` is RAM the pool itself holds, none after `stop`.

`xhc.c`, `xhc.h` and `registers.h` are the same in both xHCI drivers. Change them in both.

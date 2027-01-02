# emu68-xhci-driver — agent notes

## Build

This repo is a submodule of the `emu68-driver-stack` superbuild, at
`components/emu68-xhci-driver-context`. Build only through the stack's container
wrapper — never host `cmake`, since build trees are configured at `/work`
inside the toolchain container:

```sh
cd ../..    # emu68-driver-stack root
./scripts/docker-build.sh --target emu68-xhci-driver-context
```

- The prefix must already carry `emu68-common`, `emu68-pcie-library` and
  `emu68-interrupt-library`, and `emu68-gic400-library` for its headers. The interrupt of
  a controller that is no PCI board goes through emu68-common's `intline.h`:
  `interrupt.library` 2 where Emu68 carries it, `gic400.library` otherwise, opened when
  the first such unit opens. A board on
  PCIe needs neither, as `pcie.library` has its interrupt.
- Debug backend: `EMU68_CONFIGURE_ARGS="-DEMU68_DEBUG_BACKEND=serial"` (`pistorm`
  default | `serial` | `off`), chosen stack-wide via `emu68-common`. `serial`
  links `debug.lib` and is not ROM-able.
- Target `emu68-xhci-driver-context` → `xhci.device` → `DEVS/USBHardware/xhci.device`.
- The driver is ROM-able: the link fails on any writable data section, so no
  mutable globals.
- Always build after C changes; it must come back clean of warnings. Then `tests/run.sh host`: the
  driver's own sources under vamos, a minute, no Amiga ([`tests/README.md`](tests/README.md)). A new
  place that hands the controller an address gets a case in `tests/logic/dma.c`.

## Layout

`xhci.device/src/` is the device/unit layer, `src/xhci/` the xHCI core,
`include/` the headers. `tests/` is the host suite.

## Architecture

- **The controllers on the board come first**: unit 0 is the OTG port on a Pi 4B / CM4,
  units 0 and 1 are the RP1's two on a Pi 5. The PCIe xHCI controllers (VL805 etc.) follow.
- **Addresses:** RAM is a pointer, what a controller uses is a `bus_addr_t` (emu68-common's
  `types.h`), and what it reads from memory is a `__le64`: `xhci_bus_addr()` makes the bus address,
  for a register, TRB or context, and `xhci_ram_ptr()` gives the pointer back.
- **Which RAM a controller reaches, and at which offset,** `unit.c` finds out: for the BCM2711's own
  from its device tree node (`dma_mem_find_window()`; the node by compatible and status), for one on
  PCIe from `pcie.library` (`PRM_DMAOffset`, `PRM_DMAWindow`; an old library leaves all RAM at its own
  address). `xhci_find_dma_ram()` drops the other blocks from `ctrl->dma_ctx`, by which `dmaPool` and
  the bounce decision go: no other place has to know the window.
- **The RP1's controllers** (`src/rp1.c`) are the tree's `snps,dwc3` nodes, in the order of their
  registers. `interrupt.library` knows the RP1's lines. Emu68 26.0 has `gic400.library` alone: there
  `/emu68/bcm2712-xhci` gives the GIC's interrupt of each controller, and `rp1_free_line()` takes
  the RP1's line out of the mode in which every interrupt waits for an acknowledge, as nothing
  acknowledges it. `src/dwc3.c` applies the
  settings their nodes ask for, before the controller starts. `rp1.c`, `rp1.h`, `dwc3.c` and
  `dwc3.h` are the same files in emu68-xhci-driver-legacy: change both.
- The unit task polls at 100 ms (`UNIT_TASK_POLL_DELAY_MS`); command-ring
  operations time out at 5 s (`CMD_TIMEOUT_MS`). The ISR only signals the task —
  event-ring draining and command completion are task context.
- **Root hubs:** two protocol-pure emulations, SuperSpeed and USB2, addressed by
  the reserved context handles. The stack sees wire-truth descriptors.
- **Device addressing:** devices are keyed by the opaque context handle (== xHCI
  slot id); `xhci_address` is the wire address from `ADDRESS_DEVICE`. The driver
  never sends `SET_ADDRESS`.

## Neptune context HCD ABI (matched pair)

This driver and the Neptune stack (`rondoval/neptune-usb-stack`, an incompatible fork of the
Poseidon USB stack; local checkout `neptune`) evolve together. That repo's
`docs/neptune-context-hcd-abi.md` governs the ABI (`NSCMD_*` lifecycle ops,
`UHCF_CONTEXT` = BIT(5), `UHIOERR_NO_BANDWIDTH` = 14), alongside `implementation-plan.md`. The ABI is Neptune's own,
not Poseidon's; this driver implements neither Poseidon's V3 interface nor
the legacy per-transfer commands.

- The context ABI is the **only** client ABI; legacy `CMD_REQUEST_*` and classic
  RT-ISO commands reply `IOERR_NOCMD`.
- Internal request currency is `struct xhci_xfer` (`include/xhci/xhci-xfer.h`;
  `MinNode` first, completion via `xf->complete`). Transfers arrive as **direct
  calls** (`xhci-direct.c`: `NSCMD_USB_ATTACH` handshake, packed generation
  tokens from the create/configure ops); only lifecycle IOStdReq ops and bus
  commands travel as messages.
- Value-level contracts: `ERR_*` values and their dead-device weighting
  (TIMEOUT +3 / NAK_TIMEOUT +2 / CRC +1), `CMD_FLUSH` reply-everything,
  device-side CLEAR_FEATURE(ENDPOINT_HALT) is neptune.library's alone - the
  driver neither issues nor dedups one (host-side recovery only). Error codes
  report what happened, independent of endpoint type (UHIOERR_STALL,
  UHIOERR_BABBLE, XACTERROR, SPLITERROR); the stack decides what each means
  for that endpoint.

## Code handling

- `unit_task.c` owns ongoing controller work, watchdog handling, command-ring
  submission and `pending_commands` mutation; do not issue xHCI recovery
  commands from arbitrary caller context when that path exists.
- Internal helper messages to UnitTask come from ONE pool — `ctrl->metaPool`,
  with the rest of the transfer machinery. Pool access from caller context only
  under `ctrl->xfer_lock`.
- `AbortIO()` is a wish-decline no-op; nothing message-framed is abortable.
  Direct transfers abort through `xhci_direct_abort` under `ctrl->xfer_lock`.
  Never touch command or transfer rings from caller context outside that lock.
- `src/xhci/xhci-root-hub.c` is the stack-facing contract for root ports;
  preserve behaviour unless the task is about hub semantics.
- Prefer targeted fixes inside `src/xhci/` over reshaping the public device
  layer.
- Preserve the GPL-family SPDX headers (audited against Linux/U-Boot
  provenance); do not broaden the licence without new provenance evidence.

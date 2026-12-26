# emu68-xhci-driver

> **Releases:** this component ships as part of the
> [emu68-driver-stack](https://github.com/rondoval/emu68-driver-stack) — the downloadable
> `.lha` and bundled documentation are published there. This repository is source-only
> and versioned via git tags.

**xhci.device** is an AmigaOS USB 2.0 / USB 3.0 host controller driver for the xHCI
controllers of the Raspberry Pi 4B, CM4 and Pi 5, for use with PiStorm32-lite and
[Emu68](https://github.com/michalsc/Emu68). The xHCI code is derived from
[Das U-Boot](https://source.denx.de/u-boot/u-boot).

> **This driver needs Neptune.** `xhci.device` **6.x** talks to
> [**Neptune**](https://github.com/rondoval/neptune-usb-stack) **6.x** — an incompatible fork of the
> Poseidon USB stack, whose 6.0–6.2 releases were published as "Poseidon for AmigaOS" — and
> nothing else: it implements only Neptune's own context HCD interface, which is not part
> of Poseidon's API, and answers the legacy per-transfer commands with `IOERR_NOCMD`. It
> will **not** work with Poseidon: neither Chris Hodges' classic **4.x** nor the AROS
> **5.x** line. Those stacks want the driver's **5.x** line, which speaks the classic
> V1/V2 `IOUsbHWReq` interface and is maintained on the
> [`main` branch](https://github.com/rondoval/emu68-xhci-driver/tree/main). Neptune keeps
> that interface too, so it can drive the 5.x line as well — but SuperSpeed devices then
> run through the USB 2.0 emulation, with no bulk streams. On Neptune this line is the
> faster choice.

> **Upgrading from an older release?** See the *Upgrade notes* at the top of
> [RELEASE-NOTES.md](RELEASE-NOTES.md) — unit renumbering and the `pcie.library`
> requirement.

## What you get

- **Real USB 3.0, not emulated** — SuperSpeed devices reach the stack as what they are,
  with their own descriptors and a real SuperSpeed root hub. The 5.x line had to disguise
  them as USB 2.0 devices and translate; Neptune handles USB 3.0 itself, so that
  layer is gone.
- **Bulk streams** — the fast UAS path for mass storage: each queued command gets its own
  transfer ring, so a modern USB 3.0 drive is not held to one command at a time.
- **All four transfer types** — control, bulk, interrupt and real-time isochronous, in
  both directions, at low, full, high and SuperSpeed.
- **All of the Pi's USB-A ports** — on a Pi 4B the four behind the PCIe VL805, and the
  onboard OTG port; on a Pi 5 the four of its two built-in controllers. Each controller is
  its own unit with its own driver task.
- **Hub chains** — external USB 2.0 hubs including multi-TT, and USB 3.0 SuperSpeed hubs.
- **Working devices** — keyboards, mice and other HID, thumb drives and other mass
  storage, and USB audio cards.
- **Link power management** — USB 3.0 U1/U2, USB 2.0 hardware LPM (L1) and Latency
  Tolerance Messaging, plus suspend/resume with device-initiated wake.
- **Low-overhead transfers** — MSI interrupts, and transfers issued straight from the
  calling task rather than through a message port.
- **ROM-able** — the driver contains no writable data sections.

## Requirements

- AmigaOS 3.1 or later (Kickstart V39 minimum).
- **Neptune 6.x** (6.0–6.2 released as "Poseidon for AmigaOS") — see the note above;
  Poseidon itself (4.x, 5.x) will not work.
- [PiStorm32-lite](https://github.com/PiStorm/pistorm32-lite) with a Raspberry Pi 4B, CM4 or Pi 5.
- On a Pi 4B or CM4: Emu68 1.1.0-beta.1 or later. It carries `gic400.library`, which the Pi's own
  controller needs where there is no `interrupt.library`, and maps the PCIe BAR window into the
  lower 4 GB.
- On a Pi 5: an Emu68 for the Pi 5 with `devicetree.resource` 2.0 and `interrupt.library` 2.0
  (`Version devicetree.resource`, `Version interrupt.library`). The Pi 5 betas up to 0.2.7 have
  neither.
- `gic400.library` — [emu68-gic400-library](https://github.com/rondoval/emu68-gic400-library), part of Emu68.
- `pcie.library` 3.0 with the Pi's host-bridge module — [emu68-pcie-library](https://github.com/rondoval/emu68-pcie-library) —
  **required for the units on PCIe (the VL805 and any USB card)**. The USB ports of a Pi 5 do
  not need it.
- `otg_mode=1` in `config.txt` if you want to use the OTG port of a Pi 4B or CM4.

## Unit numbering

| Board | Unit | Ports |
|---|---|---|
| Pi 4B | 0 | the OTG port (the USB-C connector) |
| | 1 | the four USB-A ports (the VL805) |
| CM4 | 0 | the OTG port |
| | 1+ | USB cards on PCIe, if there are any |
| Pi 5 | 0 and 1 | the four USB-A ports: each unit has one USB 3.0 and one USB 2.0 port |
| | 2+ | USB cards on the external PCIe connector, if there are any (untested) |

Add both units on a Pi 5, or half of its ports stay dead.

## Known limitations

- **Data corruption is possible in edge cases** — back up before heavy use.
- **USB 3.0 link power management does nothing on the Pi 4B's own ports** — the VL805
  never enters U1/U2 by fixed firmware policy, exactly as under Linux. It works on the
  downstream links of external SuperSpeed hubs.

---

## For developers

### Layout

`xhci.device/src/` is the AmigaOS device and unit layer — device entry points, unit
lifecycle and hardware bring-up, the per-unit task and its watchdog, and the interrupt
service routine, the Pi 5's controllers (`rp1.c`) and the settings of their USB cores (`dwc3.c`),
both from the device tree. `xhci.device/src/xhci/` is the xHCI core: controller init, ring
mechanics and TD submission, device/slot/endpoint contexts, the context-ABI ingress and
direct transfer path, event and command processing, root-hub emulation, link power
management and the endpoint state machine. Headers live in `xhci.device/include/`.

### Building

Built through the **emu68-driver-stack** superproject, which supplies the Bebbo
cross-toolchain and the companion CMake packages (`emu68-common`, `emu68-pcie-library`,
`emu68-gic400-library`, `emu68-interrupt-library`). From a superproject checkout:

```sh
./scripts/docker-build.sh --target emu68-xhci-driver-context   # no local toolchain needed
```

The build runs inside the toolchain container, so do not invoke `cmake` on the host. The
installed binary lands in `DEVS/USBHardware/xhci.device` under the install prefix.

Debug backend: `EMU68_CONFIGURE_ARGS="-DEMU68_DEBUG_BACKEND=serial" ./scripts/docker-build.sh`
(`pistorm` default | `serial` | `off`), selected stack-wide via `emu68-common`. `serial`
links `debug.lib` and is not ROM-able.

## License

GPL-family, per file — see the SPDX headers and [LICENSE](LICENSE). The xHCI core is
derived from Das U-Boot.

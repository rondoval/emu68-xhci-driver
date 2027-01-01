# PCI xHCI firmware ownership

PCI initialization requests OS ownership before enabling bus mastering or
resetting the controller. This implements Intel xHCI 1.2 sections 4.22.1 and 7.1:
https://www.intel.com/content/dam/www/public/us/en/documents/technical-specifications/extensible-host-controler-interface-usb-xhci.pdf
No implementation from another driver is used.

The public PCI library supplies the BAR mapping and size. The driver follows the
extended-capability chain within that mapping. If USB Legacy Support is present,
it sets the OS semaphore with a byte access, preserving the BIOS-owned byte and
reserved bits, and waits up to one second using the existing driver clock.
Timeout or device removal aborts initialization without forcing BIOS release.
After successful transfer, it masks legacy SMI sources, preserves RsvdP, clears
RsvdZ, and acknowledges observed RW1C status. Controllers without this capability
need no handoff.

The R230 Intel 8086:a12f reported USBLEGSUP=0x00012201 and
USBLEGCTLSTS=0xc0002011 before this change. Its former startup stalled after
setting Run/Stop. Physical validation is recorded by the integrating project.

Host fixture: `python3 tests/test_handoff.py`. In a ptrace sandbox use
`ASAN_OPTIONS=detect_leaks=0`; the fixtures allocate no heap memory. Address and
undefined-behavior checks remain enabled. Cross-build through the stack container
as described in AGENTS.md.

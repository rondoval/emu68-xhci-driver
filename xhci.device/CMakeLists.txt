cmake_minimum_required(VERSION 3.14.0)
project(xhci-legacy.device VERSION ${CMAKE_PROJECT_VERSION})

# Toolchain and compile options
add_link_options(
    -ffreestanding
    -nostdlib
    -nostartfiles
    -s
)

# CPU/FPU/frame-pointer flags come from the stack toolchain (cmake/toolchain.cmake,
# knobs M68K_CPU / M68K_FPU) and must not be repeated here: a hardcoded -m68040 is
# emitted after CMAKE_C_FLAGS and would silently override M68K_CPU.
add_compile_options(
    -O3
    -Wall
    -Wextra
    -Wconversion
    -Wsign-conversion
    -Wshadow
    -Wmissing-prototypes
    -Wstrict-prototypes
)

# Debug-output backend defines (EMU68_DEBUG_BACKEND, see emu68-common).
emu68_debug_definitions()

add_compile_definitions(
    PRIVATE
        DEVICE_IDSTRING="${VERSTRING}"
        DEVICE_VERSION=${PROJECT_VERSION_MAJOR}
        DEVICE_REVISION=${PROJECT_VERSION_MINOR}
        DEVICE_NAME="${PROJECT_NAME}"
        DEVICE_USE_MSI=TRUE
)

# Sources
add_executable(${PROJECT_NAME}
    src/device.c
    src/device_beginio.c
    src/device_abortio.c
    src/unit.c
    src/unit_task.c
    src/irq.c
    src/dwc3.c
    src/rp1.c
    src/unit_commands.c
    src/xhci/xhci.c
    src/xhci/xhci-ring.c
    src/xhci/xhci-context.c
    src/xhci/xhci-lpm.c
    src/xhci/xhci-hub.c
    src/xhci/xhci-events.c
    src/xhci/xhci-commands.c
    src/xhci/xhci-td.c
    src/xhci/xhci-descriptors.c
    src/xhci/xhci-root-hub.c
    src/xhci/xhci-udev.c
    src/xhci/xhci-endpoint.c
)

target_include_directories(${PROJECT_NAME}
    PRIVATE
        include
)

target_link_libraries(${PROJECT_NAME}
    PRIVATE
        Emu68Common::common
        Emu68PCIe::pcie_headers
        InterruptLibrary::interrupt_headers
        GIC400::gic400_headers
)

# ROM-able: no writable .data/.bss may sneak in (see driver-stack TODO.md). For the
# serial backend this instead links debug.lib (+ __divsi3 glue) and skips the check.
# Layout contract (entry at offset 0, RT_ENDSKIP, no writable sections) belongs to the
# linker, not to source order -- see Emu68CommonModuleLayout.cmake.
emu68_module_layout(${PROJECT_NAME})

# Exec interrupt servers answer with the Z flag, not D0 (exec.library/AddIntServer);
# a compiler epilogue that ends in MOVE rather than MOVEM silently overwrites it.
# emu68_isr_z_check() slices each server out of the LINKED module (by the section
# EMU68_INTSERVER() puts it in), so the servers are ordinary LTO'd TUs.
emu68_enable_lto(${PROJECT_NAME})
emu68_isr_z_check(${PROJECT_NAME} SERVERS xhci_int_isr)

install(
    PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}
    DESTINATION DEVS/USBHardware
)

# The logic tier's programs, run under vamos on the host (emu68-common's
# emu68_logic_program()). No debug definitions here: nothing answers at the debug port under
# vamos.
set(XHCI_DRIVER_DIR ${PROJECT_SOURCE_DIR}/xhci.device)

# LogicDma: every address the controller gets, followed by a model of the controller.
file(GLOB XHCI_CORE_SOURCES CONFIGURE_DEPENDS ${XHCI_DRIVER_DIR}/src/xhci/*.c)
emu68_logic_program(LogicDma
    SOURCES dma.c xhc.c ${XHCI_CORE_SOURCES} ${XHCI_DRIVER_DIR}/src/unit_commands.c
    INCLUDES ${CMAKE_CURRENT_SOURCE_DIR} ${XHCI_DRIVER_DIR}/include
    LIBRARIES Emu68PCIe::pcie_headers
    OPTIONS ${XHCI_TEST_WARNINGS} -include ${CMAKE_CURRENT_SOURCE_DIR}/registers.h)

# LogicOpen: how a unit finds its controller and the RAM that reaches.
emu68_logic_program(LogicOpen
    SOURCES open.c
    INCLUDES ${PROJECT_SOURCE_DIR} ${XHCI_DRIVER_DIR}/include
    LIBRARIES Emu68PCIe::pcie_headers InterruptLibrary::interrupt_headers GIC400::gic400_headers
    OPTIONS ${XHCI_TEST_WARNINGS})

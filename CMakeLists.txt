cmake_minimum_required(VERSION 3.14.0)
project(emu68-xhci-driver VERSION 6.9)

string(TIMESTAMP CURRENT_DATE "(%d.%m.%Y)")
if(EMU68_BUILD_STAMP)   # local-build marker from the stack's build.sh; empty in releases
    string(APPEND CURRENT_DATE " ${EMU68_BUILD_STAMP}")
endif()
set(VERSTRING "$VER: ${PROJECT_NAME} ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR} ${CURRENT_DATE}")

find_package(Emu68Common 3.0 REQUIRED) # 3.0: the major version; 2.8: PERF_T0_IF(), PERF_ADD_IF(); 2.7: reset_guard_remove() refuses during a reset; 2.6: reset_guard_set_defer(); 2.1: DT_OpenSymbol
find_package(Emu68PCIe 3.0 REQUIRED) # 3.0: pcie.library (bcmpcie.library before), proto/pcie.h
find_package(InterruptLibrary 2.0 REQUIRED) # headers only: interrupt.library is in Emu68's ROM
find_package(GIC400 1.3 REQUIRED) # headers only: gic400.library serves the BCM2711's controller where there is no interrupt.library

# Set default install prefix to ./install subdirectory
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${CMAKE_SOURCE_DIR}/install" CACHE PATH "Install path" FORCE)
endif()

add_subdirectory(tools)
add_subdirectory(xhci.device)
add_subdirectory(tests)

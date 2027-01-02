// SPDX-License-Identifier: GPL-2.0-only
/*
 * open.c - LogicOpen: how a unit finds its controller and the RAM that reaches
 * (UnitOpen() of unit.c, and rp1.c), on a device tree and against a fake
 * pcie.library and interrupt.library, or with gic400.library alone. And how a
 * board on PCIe is left for the next session (UnitResetPci()).
 *
 * Steps. The first ones set something up, which stays:
 *   tree=<file>          the device tree
 *   narrow               controllers that use 32 address bits (HCCPARAMS1.AC64 is 0)
 *   offset=<high>,<low>  the DMA offset of the PCIe board
 *   window=<start>,<end> the RAM the board reaches
 *   library=<tags>       the tags pcie.library knows: 2, 1 (PRM_DMAOffset alone) or 0
 *   taken=<0|1>          whether another driver has the board
 *   mapped=<0|1>         whether the board has a BAR0
 *   vendor=<id>          its PCI IDs; 0xffff when it does not answer
 *   claim|unclaim        another driver takes the controller on the board, or gives it back
 *   failing=<0|1>        whether xhci_register() fails
 *   resource=<version>   the version of devicetree.resource, 2 without it; before tree=
 *   interrupts=<0|1>     whether there is an interrupt.library
 *   gic400=<0|1>         whether there is a gic400.library, which serves where interrupt.library is missing
 * And the unit's:
 *   open=<unit>, close
 *   stuck=<0|1>          whether xhci_reset() fails; stays
 *   reset                a ColdReboot() comes, for a unit on PCIe
 *
 * Exec's list has the two blocks of Fast RAM a CM4 has, with no memory behind
 * them. Nothing is behind the controllers' registers either: the driver reads
 * them through read_register().
 */

#include <iomem.h>
#include <types.h>

static ULONG read_register(const volatile void *address);
#undef mmio_read32
#define mmio_read32(address) read_register(address)
static void write_register(ULONG value, volatile void *address);
#undef mmio_write32
#define mmio_write32(value, address) write_register(value, address)

#include <xhci.device/src/unit.c>
#include <xhci.device/src/rp1.c>

#include <exec/memory.h>
#include <exec/semaphores.h>
#include <strutil.h>

#include <emu68test/kv.h>
#include <emu68test/logic.h>

#define TEST_BAR0 0x1000u
#define REGISTER_MASK 0xfffu /* of an address: which register */
#define HCCPARAMS1 0x10u
#define CAPLENGTH 0x20u
#define RP1_BLOCK 0xF3108000u     /* the RP1's interrupt block */
#define RP1_BLOCK_BYTES 0x1000u
#define RP1_BLOCK_SET 0x800u       /* where its "set" and "clear" copies begin */
#define RP1_BLOCK_CLEAR 0xC00u
#define RP1_BLOCK_LINE_0 0x008u    /* the register of line 0 in each */
#define RP1_LINE_AS_EMU68_SETS_IT 0x9u /* enabled, and waits for an acknowledge after each interrupt */
#define PCIE_SLOTS 60u /* more functions than pcie.library has */
#define INTERRUPT_SLOTS 50u /* more functions than interrupt.library has */
#define RP1_NUMBER 1000u    /* the fake library's number of an RP1's line 0 */
#define RP1_NODE "rp1"
#define RP1_CELLS 2u /* <line type> */
#define GIC_CELLS 3u /* <type number trigger> */
#define GIC_SPI_FIRST 32u /* the GIC's number of shared interrupt 0, in either library */
#define GIC_TRIGGER_EDGE 1u /* the third cell of a line that rings on a rising edge */
#define RAM_BLOCKS 2u
#define TAG_COUNT 2u /* PRM_DMAOffset and PRM_DMAWindow */
#define ONBOARD_NAME "xhci@7e9c0000"
#define OTHER_COMMAND_BITS (PCI_COMMAND_MEMORY | PCI_COMMAND_SERR) /* the driver leaves them alone */

enum PcieLvo : LONG
{
    LVO_PCI_FIND_CLASS = -0x60,
    LVO_PCI_READ_CONFIG_WORD = -0x72,
    LVO_PCI_WRITE_CONFIG_WORD = -0x84,
    LVO_PCI_SET_MASTER = -0x90,
    LVO_GET_BOARD_ATTRS = -0xd2,
    LVO_SET_BOARD_ATTRS = -0xd8,
};

enum InterruptLvo : LONG
{
    LVO_RESOLVE_INTERRUPT = -30,
};

/* The driver, the board, the library's side of it, and what the driver did. */
static struct
{
    struct XHCIDevice device;
    struct XHCIUnit unit;
    struct pci_dev board;
    struct hw_claim claim; /* another driver's */
    BOOL narrow;           /* the controllers use 32 address bits */
    bus_addr_t offset;     /* what the library answers */
    ULONG window[2];       /* the same, PRM_DMAWindow */
    ULONG tags;            /* how many of the tags it knows */
    BOOL taken;            /* another driver owns the board */
    BOOL failing;          /* xhci_register() fails */
    BOOL interrupts;       /* there is an interrupt.library */
    BOOL gic400;           /* there is a gic400.library */
    struct Library *interruptBase;
    struct Library *gic400Base;
    ULONG owner;           /* PRM_BoardOwner as last set */
    ULONG masters;         /* pci_set_master() calls in this step */
    BOOL stuck;            /* xhci_reset() fails */
    UWORD command;         /* the board's PCI_COMMAND register */
    ULONG calls;           /* how many of the three below were made, over all steps */
    ULONG haltCall;        /* which of them was xhci_reset_quiesce(), from 1; 0 for none */
    ULONG shutdownCall;    /* and xhci_int_shutdown() */
    ULONG resetCall;       /* and xhci_reset() */
    s32 error;             /* what UnitOpen() returned */
    ULONG running;         /* controllers started and not stopped */
    ULONG registers;       /* what xhci_register() was given, its last call */
    ULONG operational;
    struct dt_dma_window given;
    LONG rp1Line;          /* the RP1's line whose register was written, -1 for none */
    ULONG rp1Bits;         /* what the register has then */
    ULONG core;            /* the USB core whose settings were made before xhci_register() */
    const char *coreNode;  /* and the node they came from, "" for none */
} test;

/**
 * read_register() - A controller's register.
 * @address: where it is.
 *
 * Return: its value.
 */
static ULONG read_register(const volatile void *address)
{
    switch ((ULONG)address & REGISTER_MASK)
    {
    case 0:
        return CAPLENGTH;
    case HCCPARAMS1:
        return test.narrow ? 0u : 1u;
    default:
        return 0;
    }
}

/**
 * write_register() - Write a register. Only the lines of the RP1's interrupt block have one behind them.
 * @value: the bits.
 * @address: where; in the "set" or "clear" copy, which change only these bits.
 */
static void write_register(ULONG value, volatile void *address)
{
    const ULONG offset = (ULONG)address - RP1_BLOCK;

    if (offset >= RP1_BLOCK_BYTES || offset < RP1_BLOCK_SET)
        return;

    const BOOL clears = offset >= RP1_BLOCK_CLEAR;
    test.rp1Line = (LONG)((offset - (clears ? RP1_BLOCK_CLEAR : RP1_BLOCK_SET) - RP1_BLOCK_LINE_0) / sizeof(ULONG));
    test.rp1Bits = clears ? test.rp1Bits & ~value : test.rp1Bits | value;
}

/* ---- The rest of the driver ---- */

/**
 * xhci_register() - Note what the driver's core is given.
 * @ctrl: the controller.
 * @hccr: its registers.
 * @hcor: its operational registers.
 * @window: the RAM it reaches.
 *
 * Return: 0, or the failure that was asked for.
 */
s32 xhci_register(struct xhci_ctrl *ctrl, struct xhci_hccr *hccr, struct xhci_hcor *hcor,
                  const struct dt_dma_window *window)
{
    (void)ctrl;
    test.registers = (ULONG)hccr;
    test.operational = (ULONG)hcor;
    test.given = *window;
    if (test.failing)
        return -EIO;
    test.running++;
    return 0;
}

/**
 * xhci_deregister() - The controller stops.
 * @ctrl: the controller.
 */
void xhci_deregister(struct xhci_ctrl *ctrl)
{
    (void)ctrl;
    test.running--;
}

/**
 * xhci_reset_quiesce() - The controller is halted.
 * @ctrl: unused.
 */
void xhci_reset_quiesce(struct xhci_ctrl *ctrl)
{
    (void)ctrl;
    test.haltCall = ++test.calls;
}

/**
 * xhci_reset() - The controller is reset.
 * @clock: unused.
 * @hcor: unused.
 *
 * Return: 0, or the failure that was asked for.
 */
s32 xhci_reset(const struct clock *clock, struct xhci_hcor *hcor)
{
    (void)clock;
    (void)hcor;
    test.resetCall = ++test.calls;
    return test.stuck ? -EBUSY : 0;
}

/**
 * xhci_open_pcie_library() - pcie.library is open.
 * @device: unused.
 *
 * Return: 0.
 */
s32 xhci_open_pcie_library(struct XHCIDevice *device)
{
    (void)device;
    return 0;
}

/**
 * xhci_open_interrupts() - Open the library that serves interrupts, as int_service_open() does.
 * @device: the driver.
 *
 * Return: 0, or -1 with neither library.
 */
s32 xhci_open_interrupts(struct XHCIDevice *device)
{
    device->interrupts.interruptBase = test.interrupts ? test.interruptBase : NULL;
    device->interrupts.gic400Base = !test.interrupts && test.gic400 ? test.gic400Base : NULL;
    return device->interrupts.interruptBase != NULL || device->interrupts.gic400Base != NULL ? 0 : -1;
}

/**
 * UnitTaskStart() - No unit task.
 * @unit: unused.
 *
 * Return: no error.
 */
s32 UnitTaskStart(struct XHCIUnit *unit)
{
    (void)unit;
    return ERR_NO_ERROR;
}

/**
 * UnitTaskStop() - No unit task.
 * @unit: unused.
 */
void UnitTaskStop(struct XHCIUnit *unit)
{
    (void)unit;
}

/**
 * xhci_int_enable() - No interrupt.
 * @unit: unused.
 *
 * Return: 0.
 */
s32 xhci_int_enable(struct XHCIUnit *unit)
{
    (void)unit;
    return 0;
}

/**
 * xhci_int_shutdown() - Note when it came.
 * @unit: unused.
 */
void xhci_int_shutdown(struct XHCIUnit *unit)
{
    (void)unit;
    test.shutdownCall = ++test.calls;
}

/**
 * dwc3_apply_settings() - Note which core is set up; after xhci_register() it is too late.
 * @DeviceTreeBase: the resource.
 * @node: the core's node.
 * @regs: its registers.
 */
void dwc3_apply_settings(APTR DeviceTreeBase, APTR node, UBYTE *regs)
{
    if (test.registers != 0)
        return;
    test.core = (ULONG)regs;
    test.coreNode = (const char *)DT_GetKeyName(node);
}

/* ---- pcie.library ---- */

/**
 * stub_find_class() - pci_find_class(): the one board.
 * @wanted: unused.
 * @previous: the board before.
 *
 * Return: the board, or NULL after it.
 */
static struct pci_dev *stub_find_class(ULONG wanted asm("d0"), const struct pci_dev *previous asm("a0"))
{
    (void)wanted;
    return previous == NULL ? &test.board : NULL;
}

/**
 * stub_set_master() - pci_set_master(): count it, and set the board's bit.
 *
 * Return: TRUE.
 */
static BOOL stub_set_master(void)
{
    test.masters++;
    test.command |= PCI_COMMAND_MASTER;
    return TRUE;
}

/**
 * stub_read_config_word() - pci_read_config_word(): the command register.
 * @reg: which register.
 * @board: unused.
 *
 * Return: its value, or all ones for another register.
 */
static UWORD stub_read_config_word(UBYTE reg asm("d0"), struct pci_dev *board asm("a0"))
{
    (void)board;
    return reg == PCI_COMMAND ? test.command : (UWORD)~0u;
}

/**
 * stub_write_config_word() - pci_write_config_word(): the command register.
 * @reg: which register.
 * @value: what it is set to.
 * @board: unused.
 */
static void stub_write_config_word(UBYTE reg asm("d0"), UWORD value asm("d1"), struct pci_dev *board asm("a0"))
{
    (void)board;
    if (reg == PCI_COMMAND)
        test.command = value;
}

/**
 * stub_get_attributes() - GetBoardAttrsA(): a tag the library does not know leaves its variable alone.
 * @board: unused.
 * @tags: the tags.
 *
 * Return: how many it knew.
 */
static ULONG stub_get_attributes(struct pci_dev *board asm("a0"), struct TagItem *tags asm("a1"))
{
    ULONG known = 0;

    (void)board;
    for (; tags->ti_Tag != TAG_DONE; tags++)
    {
        if (tags->ti_Tag == PRM_DMAOffset && test.tags > 0)
        {
            *(bus_addr_t *)tags->ti_Data = test.offset;
            known++;
        }
        if (tags->ti_Tag == PRM_DMAWindow && test.tags > 1)
        {
            memcpy((APTR)tags->ti_Data, test.window, sizeof(test.window));
            known++;
        }
    }
    return known;
}

/**
 * stub_set_attributes() - SetBoardAttrsA(): claim the board or give it back.
 * @board: unused.
 * @tags: the tags.
 *
 * Return: FALSE when another driver has it.
 */
static BOOL stub_set_attributes(struct pci_dev *board asm("a0"), struct TagItem *tags asm("a1"))
{
    (void)board;
    if (tags->ti_Tag != PRM_BoardOwner || test.taken)
        return FALSE;
    test.owner = tags->ti_Data;
    return TRUE;
}

/* ---- interrupt.library ---- */

/**
 * stub_resolve_interrupt() - ResolveInterrupt(): the lines of an RP1 and the shared interrupts of a GIC.
 * @controller: the controller's node.
 * @specifier: <line type> of an RP1, <type number trigger> of a GIC.
 * @cells: how many there are.
 * @route: receives the number and the flags.
 *
 * Return: INTERR_OK, or INTERR_NO_CONTROLLER.
 */
static LONG stub_resolve_interrupt(APTR controller asm("a0"), CONST ULONG *specifier asm("a1"), ULONG cells asm("d0"),
                                   struct InterruptRoute *route asm("a2"))
{
    struct ExecBase *SysBase = logic_exec();
    APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");

    if (cells == GIC_CELLS && specifier[0] == 0)
    {
        route->ir_Number = GIC_SPI_FIRST + specifier[1];
        route->ir_Flags = specifier[2] == GIC_TRIGGER_EDGE ? INTF_EDGE : 0;
        return INTERR_OK;
    }
    if (cells != RP1_CELLS || strcmp((const char *)DT_GetKeyName(controller), RP1_NODE) != 0)
        return INTERR_NO_CONTROLLER;
    route->ir_Number = RP1_NUMBER + specifier[0];
    route->ir_Flags = specifier[1] == 1 ? INTF_EDGE : 0; /* 1: a rising edge */
    return INTERR_OK;
}

/* ---- Steps ---- */

/**
 * step_tree() - Serve the device tree.
 * @context: unused.
 * @prefix: unused.
 * @operands: the blob's file.
 *
 * Return: FALSE for a file that is no tree.
 */
static BOOL step_tree(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return operands != NULL && logic_devicetree_file(operands) != NULL;
}

/**
 * step_narrow() - Controllers without 64-bit addresses.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_narrow(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    test.narrow = TRUE;
    return operands == NULL;
}

/**
 * step_offset() - The board's DMA offset.
 * @context: unused.
 * @prefix: unused.
 * @operands: its halves.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_offset(void *context, const char *prefix, const char *operands)
{
    ULONG halves[2];

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, halves, LOGIC_COUNT_OF(halves)))
        return FALSE;
    test.offset = (bus_addr_t)halves[0] << 32 | halves[1];
    return TRUE;
}

/**
 * step_window() - The RAM the board reaches.
 * @context: unused.
 * @prefix: unused.
 * @operands: its start and end.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_window(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return logic_numbers(operands, test.window, LOGIC_COUNT_OF(test.window));
}

/**
 * step_library() - The tags pcie.library knows.
 * @context: unused.
 * @prefix: unused.
 * @operands: how many.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_library(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return logic_numbers(operands, &test.tags, 1) && test.tags <= TAG_COUNT;
}

/**
 * read_flag() - Read 0 or 1.
 * @operands: the text.
 * @flag: set to it.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL read_flag(const char *operands, BOOL *flag)
{
    ULONG number;

    if (!logic_numbers(operands, &number, 1))
        return FALSE;
    *flag = number != 0;
    return TRUE;
}

/**
 * step_taken() - Another driver has the board, or not.
 * @context: unused.
 * @prefix: unused.
 * @operands: 0 or 1.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_taken(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return read_flag(operands, &test.taken);
}

/**
 * step_mapped() - The board has a BAR0, or not.
 * @context: unused.
 * @prefix: unused.
 * @operands: 0 or 1.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_mapped(void *context, const char *prefix, const char *operands)
{
    BOOL mapped = FALSE;

    (void)context;
    (void)prefix;
    if (!read_flag(operands, &mapped))
        return FALSE;
    test.board.base_address[0] = mapped ? TEST_BAR0 : 0u;
    return TRUE;
}

/**
 * step_vendor() - The board's PCI IDs.
 * @context: unused.
 * @prefix: unused.
 * @operands: the number for both.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_vendor(void *context, const char *prefix, const char *operands)
{
    ULONG number;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &number, 1))
        return FALSE;
    test.board.vendor = (UWORD)number;
    test.board.device = (UWORD)number;
    return TRUE;
}

/**
 * step_claim() - Another driver takes the controller on the board.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands, or it has an owner.
 */
static BOOL step_claim(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return operands == NULL && hw_claim_take(logic_exec(), &test.claim, (CONST_STRPTR)ONBOARD_NAME);
}

/**
 * step_unclaim() - It gives it back.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands.
 */
static BOOL step_unclaim(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    hw_claim_release(logic_exec(), &test.claim);
    return operands == NULL;
}

/**
 * step_failing() - The driver's core does not start, or does.
 * @context: unused.
 * @prefix: unused.
 * @operands: 0 or 1.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_failing(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return read_flag(operands, &test.failing);
}

/**
 * step_resource() - The version of devicetree.resource.
 * @context: unused.
 * @prefix: unused.
 * @operands: the version.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_resource(void *context, const char *prefix, const char *operands)
{
    ULONG version;

    (void)context;
    (void)prefix;
    if (!logic_numbers(operands, &version, 1))
        return FALSE;
    logic_devicetree_version((UWORD)version);
    return TRUE;
}

/**
 * step_interrupts() - There is an interrupt.library, or not.
 * @context: unused.
 * @prefix: unused.
 * @operands: 0 or 1.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_interrupts(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return read_flag(operands, &test.interrupts);
}

/**
 * step_gic400() - There is a gic400.library, or not.
 * @context: unused.
 * @prefix: unused.
 * @operands: 0 or 1.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_gic400(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return read_flag(operands, &test.gic400);
}

/**
 * step_open() - Open a unit.
 * @context: unused.
 * @prefix: unused.
 * @operands: its number.
 *
 * Return: FALSE for operands it does not understand, or when one is open.
 */
static BOOL step_open(void *context, const char *prefix, const char *operands)
{
    ULONG number;

    (void)context;
    (void)prefix;
    if (test.unit.xhci_ctrl != NULL || !logic_numbers(operands, &number, 1))
        return FALSE;
    test.registers = 0;
    test.operational = 0;
    test.given = (struct dt_dma_window){0};
    test.core = 0;
    test.coreNode = "";
    test.rp1Line = -1;
    test.rp1Bits = RP1_LINE_AS_EMU68_SETS_IT;
    test.unit.irq_line = (struct int_line){0};
    test.masters = 0;
    test.error = UnitOpen(&test.unit, (LONG)number, 0);
    if (test.error != ERR_NO_ERROR)
        test.unit.unit.unit_OpenCnt = 0; /* device.c throws the unit away and makes a new one */
    return TRUE;
}

/**
 * step_close() - Close it.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands, or none is open.
 */
static BOOL step_close(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    if (operands != NULL || test.unit.xhci_ctrl == NULL)
        return FALSE;
    UnitClose(&test.unit);
    return TRUE;
}

/**
 * step_stuck() - The controller does not reset, or does.
 * @context: unused.
 * @prefix: unused.
 * @operands: 0 or 1.
 *
 * Return: FALSE for operands it does not understand.
 */
static BOOL step_stuck(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    return read_flag(operands, &test.stuck);
}

/**
 * step_reset() - The 68k is about to restart.
 * @context: unused.
 * @prefix: unused.
 * @operands: none.
 *
 * Return: FALSE when there are operands, or no unit on PCIe is open.
 */
static BOOL step_reset(void *context, const char *prefix, const char *operands)
{
    (void)context;
    (void)prefix;
    if (operands != NULL || test.unit.xhci_ctrl == NULL || test.unit.controller != XHCI_PCI)
        return FALSE;
    UnitResetPci(&test.unit);
    return TRUE;
}

/**
 * print_hex() - Print a number in hexadecimal.
 * @prefix: the step's prefix.
 * @name: the key's end.
 * @value: the number.
 */
static void print_hex(const char *prefix, const char *name, ULONG value)
{
    char key[LOGIC_KEY_TEXT];

    logic_key(key, prefix, name);
    kv_hex(key, value);
}

/**
 * print_state() - Print what the driver did.
 * @context: unused.
 * @prefix: the step's prefix.
 */
static void print_state(const void *context, const char *prefix)
{
    char key[LOGIC_KEY_TEXT];

    (void)context;
    logic_key(key, prefix, ".error");
    kv_num(key, test.error);
    print_hex(prefix, ".registers", test.registers);
    print_hex(prefix, ".operational", test.operational);
    print_hex(prefix, ".offset_high", u64_hi32(test.given.offset));
    print_hex(prefix, ".offset_low", u64_lo32(test.given.offset));
    print_hex(prefix, ".start", test.given.start);
    print_hex(prefix, ".end", test.given.end);
    print_hex(prefix, ".core", test.core);
    logic_print_text(prefix, ".core_node", test.coreNode);
    logic_print_number(prefix, ".interrupt", test.unit.irq_line.number);
    logic_print_number(prefix, ".flags", test.unit.irq_line.flags);
    logic_key(key, prefix, ".rp1_line");
    kv_num(key, test.rp1Line);
    logic_print_number(prefix, ".rp1_bits", test.rp1Bits);
    logic_print_number(prefix, ".masters", test.masters);
    print_hex(prefix, ".command", test.command);
    logic_print_number(prefix, ".halt_call", test.haltCall);
    logic_print_number(prefix, ".shutdown_call", test.shutdownCall);
    logic_print_number(prefix, ".reset_call", test.resetCall);
    logic_print_number(prefix, ".running", test.running);
    logic_print_flag(prefix, ".owned", test.owner == (ULONG)&test.device.device.dd_Library.lib_Node);
    logic_print_text(prefix, ".claimed", test.unit.onboard_claim.hc_Name);
}

static const struct FakeFunction functions[] = {
    {LVO_PCI_FIND_CLASS, (APTR)stub_find_class},
    {LVO_PCI_READ_CONFIG_WORD, (APTR)stub_read_config_word},
    {LVO_PCI_WRITE_CONFIG_WORD, (APTR)stub_write_config_word},
    {LVO_PCI_SET_MASTER, (APTR)stub_set_master},
    {LVO_GET_BOARD_ATTRS, (APTR)stub_get_attributes},
    {LVO_SET_BOARD_ATTRS, (APTR)stub_set_attributes},
};

static const struct FakeFunction interruptFunctions[] = {
    {LVO_RESOLVE_INTERRUPT, (APTR)stub_resolve_interrupt},
};

static const struct LogicStep steps[] = {
    {"resource", step_resource},
    {"tree", step_tree},
    {"narrow", step_narrow},
    {"offset", step_offset},
    {"window", step_window},
    {"library", step_library},
    {"taken", step_taken},
    {"mapped", step_mapped},
    {"vendor", step_vendor},
    {"claim", step_claim},
    {"unclaim", step_unclaim},
    {"failing", step_failing},
    {"interrupts", step_interrupts},
    {"gic400", step_gic400},
    {"open", step_open},
    {"close", step_close},
    {"stuck", step_stuck},
    {"reset", step_reset},
};

/**
 * add_ram() - Give Exec's list a CM4's two blocks of Fast RAM, and nothing else.
 */
static void add_ram(void)
{
    static struct MemHeader blocks[RAM_BLOCKS] = {
        {.mh_Attributes = MEMF_FAST | MEMF_PUBLIC, .mh_Lower = (APTR)0x01000000, .mh_Upper = (APTR)0x31A00000},
        {.mh_Attributes = MEMF_FAST | MEMF_PUBLIC, .mh_Lower = (APTR)0x40000000, .mh_Upper = (APTR)0x78800000},
    };
    struct ExecBase *SysBase = logic_exec();

    _NewMinList((struct MinList *)&SysBase->MemList);
    for (ULONG i = 0; i < RAM_BLOCKS; i++)
        AddTail(&SysBase->MemList, &blocks[i].mh_Node);
}

/* gic400.library: a base alone, as opening a unit calls none of its functions */
static struct Library gic400Library;

/**
 * main() - Run the steps of the command line.
 * @argc: its words.
 * @argv: the program's name, then the steps.
 *
 * Return: the harness's code.
 */
int main(int argc, char **argv)
{
    static const struct LogicProgram program = {"open", steps, LOGIC_COUNT_OF(steps), print_state};

    add_ram();
    test.tags = TAG_COUNT;
    test.window[1] = ~0u;
    test.coreNode = "";
    test.rp1Line = -1;
    test.board.vendor = 1;
    test.board.device = 1;
    test.board.base_address[0] = TEST_BAR0;
    test.command = OTHER_COMMAND_BITS;
    test.device.sysBase = logic_exec();
    test.device.pcieBase = fake_library_create("pcie.library", PCIE_SLOTS, sizeof(struct Library), NULL, functions,
                                               LOGIC_COUNT_OF(functions));
    test.interrupts = TRUE;
    test.gic400 = TRUE;
    test.gic400Base = &gic400Library;
    test.interruptBase = fake_library_create(INTERRUPTNAME, INTERRUPT_SLOTS, sizeof(struct Library), NULL,
                                             interruptFunctions, LOGIC_COUNT_OF(interruptFunctions));
    test.unit.device = &test.device;
    test.unit.sysBase = logic_exec();
    return logic_main(&program, NULL, argc, argv);
}

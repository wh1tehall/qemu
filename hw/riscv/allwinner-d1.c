/*
 * Allwinner D1 (sun20i) System on Chip and board emulation
 *
 * Copyright (C) 2026 Michał Czapliński <czaplinski.mi@gmail.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * Provides the "allwinner-d1" machine. Three ways to boot:
 *
 * - SD card image only (-drive if=sd,file=board.img), as the board does:
 *   the emulated boot ROM loads the eGON boot file (U-Boot SPL) from the
 *   card into SRAM and runs it. The SPL initialises the DRAM controller,
 *   loads OpenSBI, U-Boot and its DTB from the card, and the image's own
 *   boot chain takes over.
 * - SD card image with a TOC1 package (OpenSBI + U-Boot + DTB) and no
 *   U-Boot SPL, or with "-M allwinner-d1,boot-mode=toc1": the package is
 *   loaded as Allwinner's boot0 would, skipping the first stage.
 * - Direct boot (-kernel/-bios, -dtb): the hardware description comes from
 *   the board device tree passed with -dtb (any of the upstream
 *   sun20i-d1-* DTBs: Nezha, Lichee RV, MangoPi MQ Pro, ClockworkPi, ...).
 *
 * For TOC1 and direct boot QEMU fills in the /memory node; for direct boot
 * also the kernel command line and the initrd location.
 *
 * Emulated: C906 hart, PLIC, CLINT, CCU, DRAM controller, GPIO, 6x UART,
 * 4x I2C, timer, 3x watchdog, 3x SD/MMC, 2x EHCI/OHCI, EMAC. Other
 * peripherals are backed by plain register storage or show up as
 * unimplemented devices.
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/boards.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "hw/misc/unimp.h"
#include "hw/sd/sd.h"
#include "hw/char/serial-mm.h"
#include "hw/usb/hcd-ehci.h"
#include "hw/intc/riscv_aclint.h"
#include "hw/intc/sifive_plic.h"
#include "hw/riscv/boot.h"
#include "hw/riscv/allwinner-d1.h"
#include "target/riscv/cpu.h"
#include "net/net.h"
#include "system/blockdev.h"
#include "system/block-backend-io.h"
#include "system/device_tree.h"
#include "system/system.h"
#include <libfdt.h>

/* Memory map */
static const hwaddr allwinner_d1_memmap[] = {
    [AW_D1_DEV_BROM]       = 0x00000000,
    [AW_D1_DEV_SRAM_A1]    = 0x00020000,
    [AW_D1_DEV_SRAM_DSP]   = 0x00400000,
    [AW_D1_DEV_PERIPH]     = 0x01000000,
    [AW_D1_DEV_DSP_WDT]    = 0x01700400,
    [AW_D1_DEV_SRAM_C]     = 0x01d00000,
    [AW_D1_DEV_PIO]        = 0x02000000,
    [AW_D1_DEV_CCU]        = 0x02001000,
    [AW_D1_DEV_THS]        = 0x02009400,
    [AW_D1_DEV_TIMER]      = 0x02050000,
    [AW_D1_DEV_WDT]        = 0x020500a0,
    [AW_D1_DEV_UART0]      = 0x02500000,
    [AW_D1_DEV_UART1]      = 0x02500400,
    [AW_D1_DEV_UART2]      = 0x02500800,
    [AW_D1_DEV_UART3]      = 0x02500c00,
    [AW_D1_DEV_UART4]      = 0x02501000,
    [AW_D1_DEV_UART5]      = 0x02501400,
    [AW_D1_DEV_TWI0]       = 0x02502000,
    [AW_D1_DEV_TWI1]       = 0x02502400,
    [AW_D1_DEV_TWI2]       = 0x02502800,
    [AW_D1_DEV_TWI3]       = 0x02502c00,
    [AW_D1_DEV_SYSCON]     = 0x03000000,
    [AW_D1_DEV_DRAMC]      = 0x03102000,
    [AW_D1_DEV_CE]         = 0x03040000,
    [AW_D1_DEV_MMC0]       = 0x04020000,
    [AW_D1_DEV_MMC1]       = 0x04021000,
    [AW_D1_DEV_MMC2]       = 0x04022000,
    [AW_D1_DEV_EHCI0]      = 0x04101000,
    [AW_D1_DEV_OHCI0]      = 0x04101400,
    [AW_D1_DEV_EHCI1]      = 0x04200000,
    [AW_D1_DEV_OHCI1]      = 0x04200400,
    [AW_D1_DEV_EMAC]       = 0x04500000,
    [AW_D1_DEV_RISCV_WDT]  = 0x06011000,
    [AW_D1_DEV_R_CCU]      = 0x07010000,
    [AW_D1_DEV_RTC]        = 0x07090000,
    [AW_D1_DEV_PLIC]       = 0x10000000,
    [AW_D1_DEV_CLINT]      = 0x14000000,
    [AW_D1_DEV_DRAM]       = 0x40000000,
};

/* Region sizes */
#define AW_D1_BROM_SIZE      (64 * KiB)
/* SRAM A1 (32 KiB) plus the 128 KiB that follows it, up to 0x47fff */
#define AW_D1_SRAM_A1_SIZE   (160 * KiB)
#define AW_D1_SRAM_DSP_SIZE  (128 * KiB)
#define AW_D1_SRAM_C_SIZE    (256 * KiB)
#define AW_D1_PERIPH_SIZE    (0x0f000000)
#define AW_D1_SYSCON_SIZE    (0x1000)
#define AW_D1_R_CCU_SIZE     (0x400)
#define AW_D1_PLIC_SIZE      (0x4000000)

/* PLIC interrupt source numbers */
enum {
    AW_D1_IRQ_UART0      = 18,
    AW_D1_IRQ_TWI0       = 25,
    AW_D1_IRQ_EHCI0      = 46,
    AW_D1_IRQ_OHCI0      = 47,
    AW_D1_IRQ_EHCI1      = 49,
    AW_D1_IRQ_OHCI1      = 50,
    AW_D1_IRQ_MMC0       = 56,
    AW_D1_IRQ_EMAC       = 62,
    AW_D1_IRQ_CE         = 68,
    AW_D1_IRQ_TIMER0     = 75,
    AW_D1_IRQ_TIMER1     = 76,
    AW_D1_IRQ_WDT        = 79,
    AW_D1_IRQ_DSP_WDT    = 138,
    AW_D1_IRQ_RISCV_WDT  = 147,
    AW_D1_IRQ_RTC        = 160,
};

/* T-Head C900 PLIC layout */
#define AW_D1_PLIC_NUM_SOURCES       177
#define AW_D1_PLIC_NUM_PRIORITIES    31
#define AW_D1_PLIC_PRIORITY_BASE     0x04
#define AW_D1_PLIC_PENDING_BASE      0x1000
#define AW_D1_PLIC_ENABLE_BASE       0x2000
#define AW_D1_PLIC_ENABLE_STRIDE     0x80
#define AW_D1_PLIC_CONTEXT_BASE      0x200000
#define AW_D1_PLIC_CONTEXT_STRIDE    0x1000

/* CLINT timebase is the 24 MHz crystal */
#define AW_D1_TIMEBASE_FREQ          24000000

static qemu_irq allwinner_d1_irq(AwD1State *s, int n)
{
    return qdev_get_gpio_in(s->plic, n);
}

static void allwinner_d1_init(Object *obj)
{
    AwD1State *s = AW_D1(obj);
    int i;

    s->memmap = allwinner_d1_memmap;

    object_initialize_child(obj, "cpus", &s->cpus, TYPE_RISCV_HART_ARRAY);
    object_initialize_child(obj, "pio", &s->pio, TYPE_AW_D1_PIO);
    object_initialize_child(obj, "ccu", &s->ccu, TYPE_AW_D1_CCU);
    object_initialize_child(obj, "ths", &s->ths, TYPE_AW_D1_THS);
    object_initialize_child(obj, "timer", &s->timer, TYPE_AW_A10_PIT);
    for (i = 0; i < AW_D1_NUM_WDTS; i++) {
        g_autofree char *name = g_strdup_printf("wdt%d", i);
        object_initialize_child(obj, name, &s->wdt[i], TYPE_AW_WDT_SUN6I);
    }
    for (i = 0; i < AW_D1_NUM_I2CS; i++) {
        g_autofree char *name = g_strdup_printf("twi%d", i);
        object_initialize_child(obj, name, &s->i2c[i], TYPE_AW_I2C_SUN6I);
    }
    for (i = 0; i < AW_D1_NUM_MMCS; i++) {
        g_autofree char *name = g_strdup_printf("mmc%d", i);
        object_initialize_child(obj, name, &s->mmc[i],
                                TYPE_AW_SDHOST_SUN20I_D1);
    }
    object_initialize_child(obj, "emac", &s->emac, TYPE_AW_SUN8I_EMAC);
    object_initialize_child(obj, "rtc", &s->rtc, TYPE_AW_D1_RTC);
    object_initialize_child(obj, "ce", &s->ce, TYPE_AW_D1_CE);
    object_initialize_child(obj, "dramc", &s->dramc, TYPE_AW_D1_DRAMC);

    object_property_add_alias(obj, "cpu-type", OBJECT(&s->cpus), "cpu-type");
    object_property_add_alias(obj, "ram", OBJECT(&s->dramc), "ram");
    object_property_add_alias(obj, "emac-phy-addr", OBJECT(&s->emac),
                              "phy-addr");
}

static void allwinner_d1_realize(DeviceState *dev, Error **errp)
{
    AwD1State *s = AW_D1(dev);
    MemoryRegion *sysmem = get_system_memory();
    g_autofree char *plic_hart_config = NULL;
    int i;

    /* CPU */
    qdev_prop_set_uint32(DEVICE(&s->cpus), "num-harts", 1);
    qdev_prop_set_uint32(DEVICE(&s->cpus), "hartid-base", 0);
    qdev_prop_set_uint64(DEVICE(&s->cpus), "resetvec",
                         s->memmap[AW_D1_DEV_BROM]);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->cpus), errp)) {
        return;
    }

    /* Boot ROM, holds the QEMU reset vector */
    memory_region_init_rom(&s->brom, OBJECT(dev), "allwinner-d1.brom",
                           AW_D1_BROM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, s->memmap[AW_D1_DEV_BROM], &s->brom);

    /* SRAM */
    memory_region_init_ram(&s->sram_a1, OBJECT(dev), "allwinner-d1.sram-a1",
                           AW_D1_SRAM_A1_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, s->memmap[AW_D1_DEV_SRAM_A1],
                                &s->sram_a1);
    memory_region_init_ram(&s->sram_dsp, OBJECT(dev), "allwinner-d1.sram-dsp",
                           AW_D1_SRAM_DSP_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, s->memmap[AW_D1_DEV_SRAM_DSP],
                                &s->sram_dsp);
    memory_region_init_ram(&s->sram_c, OBJECT(dev), "allwinner-d1.sram-c",
                           AW_D1_SRAM_C_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, s->memmap[AW_D1_DEV_SRAM_C],
                                &s->sram_c);

    /*
     * Everything in the peripheral window that is not modelled below logs
     * accesses as unimplemented (read as zero, writes ignored).
     */
    create_unimplemented_device("allwinner-d1.periph",
                                s->memmap[AW_D1_DEV_PERIPH],
                                AW_D1_PERIPH_SIZE);

    /*
     * Blocks whose Linux drivers only need registers to read back what
     * was written: system control and the PRCM clock unit.
     */
    memory_region_init_ram(&s->syscon, OBJECT(dev), "allwinner-d1.syscon",
                           AW_D1_SYSCON_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, s->memmap[AW_D1_DEV_SYSCON],
                                &s->syscon);
    memory_region_init_ram(&s->r_ccu, OBJECT(dev), "allwinner-d1.r-ccu",
                           AW_D1_R_CCU_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, s->memmap[AW_D1_DEV_R_CCU],
                                &s->r_ccu);

    /* DRAM controller, and the DRAM address window behind it */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->dramc), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->dramc), 0, s->memmap[AW_D1_DEV_DRAMC]);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->dramc), 1, s->memmap[AW_D1_DEV_DRAM]);

    /* Interrupt controller (T-Head C900 PLIC, context 0 = M, 1 = S) */
    plic_hart_config = riscv_plic_hart_config_string(1);
    s->plic = sifive_plic_create(s->memmap[AW_D1_DEV_PLIC],
                                 plic_hart_config, 1, 0,
                                 AW_D1_PLIC_NUM_SOURCES,
                                 AW_D1_PLIC_NUM_PRIORITIES,
                                 AW_D1_PLIC_PRIORITY_BASE,
                                 AW_D1_PLIC_PENDING_BASE,
                                 AW_D1_PLIC_ENABLE_BASE,
                                 AW_D1_PLIC_ENABLE_STRIDE,
                                 AW_D1_PLIC_CONTEXT_BASE,
                                 AW_D1_PLIC_CONTEXT_STRIDE,
                                 AW_D1_PLIC_SIZE);

    /*
     * CLINT: MSIP at +0x0, MTIMECMP at +0x4000. The C906 has no memory
     * mapped MTIME; software reads the time CSR, which the mtimer provides.
     */
    riscv_aclint_swi_create(s->memmap[AW_D1_DEV_CLINT], 0, 1, false);
    riscv_aclint_mtimer_create(s->memmap[AW_D1_DEV_CLINT] +
                               RISCV_ACLINT_SWI_SIZE,
                               RISCV_ACLINT_DEFAULT_MTIMER_SIZE, 0, 1,
                               RISCV_ACLINT_DEFAULT_MTIMECMP,
                               RISCV_ACLINT_DEFAULT_MTIME,
                               AW_D1_TIMEBASE_FREQ, true);

    /* GPIO / pin controller */
    sysbus_realize(SYS_BUS_DEVICE(&s->pio), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->pio), 0, s->memmap[AW_D1_DEV_PIO]);

    /* Clock Control Unit */
    sysbus_realize(SYS_BUS_DEVICE(&s->ccu), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->ccu), 0, s->memmap[AW_D1_DEV_CCU]);

    /* Thermal sensor */
    sysbus_realize(SYS_BUS_DEVICE(&s->ths), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->ths), 0, s->memmap[AW_D1_DEV_THS]);

    /* Timer (sun8i-a23 compatible), clocked by LOSC or the 24 MHz OSC */
    qdev_prop_set_uint32(DEVICE(&s->timer), "clk0-freq", 32768);
    qdev_prop_set_uint32(DEVICE(&s->timer), "clk1-freq", 24000000);
    sysbus_realize(SYS_BUS_DEVICE(&s->timer), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->timer), 0, s->memmap[AW_D1_DEV_TIMER]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->timer), 0,
                       allwinner_d1_irq(s, AW_D1_IRQ_TIMER0));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->timer), 1,
                       allwinner_d1_irq(s, AW_D1_IRQ_TIMER1));

    /*
     * Watchdogs. The main one lives inside the timer block's register
     * window, so it is mapped with a higher priority.
     */
    for (i = 0; i < AW_D1_NUM_WDTS; i++) {
        sysbus_realize(SYS_BUS_DEVICE(&s->wdt[i]), &error_fatal);
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->wdt[0]), 0,
                            s->memmap[AW_D1_DEV_WDT], 1);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->wdt[1]), 0,
                    s->memmap[AW_D1_DEV_RISCV_WDT]);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->wdt[2]), 0,
                    s->memmap[AW_D1_DEV_DSP_WDT]);

    /* Real Time Clock */
    sysbus_realize(SYS_BUS_DEVICE(&s->rtc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->rtc), 0, s->memmap[AW_D1_DEV_RTC]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->rtc), 0,
                       allwinner_d1_irq(s, AW_D1_IRQ_RTC));

    /* UARTs (Synopsys DesignWare APB UART, 32-bit registers) */
    for (i = 0; i < AW_D1_NUM_UARTS; i++) {
        serial_mm_init(sysmem, s->memmap[AW_D1_DEV_UART0 + i], 2,
                       allwinner_d1_irq(s, AW_D1_IRQ_UART0 + i),
                       115200, serial_hd(i), DEVICE_LITTLE_ENDIAN);
    }

    /* I2C */
    for (i = 0; i < AW_D1_NUM_I2CS; i++) {
        sysbus_realize(SYS_BUS_DEVICE(&s->i2c[i]), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->i2c[i]), 0,
                        s->memmap[AW_D1_DEV_TWI0 + i]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2c[i]), 0,
                           allwinner_d1_irq(s, AW_D1_IRQ_TWI0 + i));
    }

    /* SD/MMC */
    for (i = 0; i < AW_D1_NUM_MMCS; i++) {
        object_property_set_link(OBJECT(&s->mmc[i]), "dma-memory",
                                 OBJECT(sysmem), &error_fatal);
        sysbus_realize(SYS_BUS_DEVICE(&s->mmc[i]), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->mmc[i]), 0,
                        s->memmap[AW_D1_DEV_MMC0 + i]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->mmc[i]), 0,
                           allwinner_d1_irq(s, AW_D1_IRQ_MMC0 + i));
    }

    /* USB host controllers (USB0 is OTG; host mode only is modelled) */
    sysbus_create_simple(TYPE_AW_H3_EHCI, s->memmap[AW_D1_DEV_EHCI0],
                         allwinner_d1_irq(s, AW_D1_IRQ_EHCI0));
    sysbus_create_simple("sysbus-ohci", s->memmap[AW_D1_DEV_OHCI0],
                         allwinner_d1_irq(s, AW_D1_IRQ_OHCI0));
    sysbus_create_simple(TYPE_AW_H3_EHCI, s->memmap[AW_D1_DEV_EHCI1],
                         allwinner_d1_irq(s, AW_D1_IRQ_EHCI1));
    sysbus_create_simple("sysbus-ohci", s->memmap[AW_D1_DEV_OHCI1],
                         allwinner_d1_irq(s, AW_D1_IRQ_OHCI1));

    /* Crypto Engine */
    object_property_set_link(OBJECT(&s->ce), "dma-memory", OBJECT(sysmem),
                             &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(&s->ce), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->ce), 0, s->memmap[AW_D1_DEV_CE]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->ce), 0,
                       allwinner_d1_irq(s, AW_D1_IRQ_CE));

    /* EMAC */
    qemu_configure_nic_device(DEVICE(&s->emac), true, NULL);
    object_property_set_link(OBJECT(&s->emac), "dma-memory",
                             OBJECT(sysmem), &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(&s->emac), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->emac), 0, s->memmap[AW_D1_DEV_EMAC]);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->emac), 0,
                       allwinner_d1_irq(s, AW_D1_IRQ_EMAC));
}

static void allwinner_d1_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = allwinner_d1_realize;
    /* Reason: uses serial_hd() in the realize function */
    dc->user_creatable = false;
}

static const TypeInfo allwinner_d1_type_info = {
    .name = TYPE_AW_D1,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(AwD1State),
    .instance_init = allwinner_d1_init,
    .class_init = allwinner_d1_class_init,
};

/*
 * Board level
 */

/*
 * Drive the card-detect GPIO named by the board DT (cd-gpios on the MMC
 * node) to the level that means "card inserted" when a drive is attached.
 */
static void allwinner_d1_set_card_detect(MachineState *machine, AwD1State *s,
                                         int mmc, bool inserted)
{
    g_autofree char *path = g_strdup_printf("/soc/mmc@%" HWADDR_PRIx,
                                            s->memmap[AW_D1_DEV_MMC0 + mmc]);
    const fdt32_t *cd;
    int len, node, bank, pin;
    bool active_low;

    node = fdt_path_offset(machine->fdt, path);
    if (node < 0) {
        return;
    }
    cd = fdt_getprop(machine->fdt, node, "cd-gpios", &len);
    /* <&pio bank pin flags>, GPIO_ACTIVE_LOW is flag bit 0 */
    if (!cd || len != 4 * sizeof(fdt32_t)) {
        return;
    }
    bank = fdt32_to_cpu(cd[1]);
    pin = fdt32_to_cpu(cd[2]);
    active_low = fdt32_to_cpu(cd[3]) & 1;
    if (bank >= AW_D1_PIO_NUM_BANKS || pin >= AW_D1_PIO_BANK_PINS) {
        warn_report("%s: cd-gpios out of range", path);
        return;
    }
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->pio),
                                  bank * AW_D1_PIO_BANK_PINS + pin),
                 inserted != active_low);
}

static void allwinner_d1_attach_sd(MachineState *machine, AwD1State *s,
                                   int mmc, int unit)
{
    DriveInfo *di = drive_get(IF_SD, 0, unit);
    BlockBackend *blk = di ? blk_by_legacy_dinfo(di) : NULL;
    DeviceState *card;

    if (machine->fdt) {
        allwinner_d1_set_card_detect(machine, s, mmc, blk != NULL);
    }
    if (!blk) {
        return;
    }
    card = qdev_new(TYPE_SD_CARD);
    qdev_prop_set_drive_err(card, "drive", blk, &error_fatal);
    qdev_realize_and_unref(card, qdev_get_child_bus(DEVICE(&s->mmc[mmc]),
                                                    "sd-bus"),
                           &error_fatal);
}

/*
 * Boot ROM emulation.
 *
 * Like the D1 BROM, look for an eGON boot file at sector 16 (8 KiB) and
 * then at sector 256 (128 KiB) of the SD card, verify its checksum, load
 * it into SRAM A1 and run it there in M-mode. The BROM records in the
 * loaded header where the file came from; the U-Boot SPL uses that to find
 * U-Boot proper behind it.
 */
#define EGON_MAGIC          "eGON.BT0"
#define EGON_STAMP          0x5f0a6c39
#define EGON_HEAD_SIZE      0x60
#define EGON_SPL_SIGNATURE  "SPL"
#define EGON_BOOT_MEDIA     0x28
#define EGON_BOOT_MMC0      0x00
#define EGON_BOOT_MMC0_HIGH 0x10

/* U-Boot proper follows the SPL, starting 32 KiB in at the earliest */
#define EGON_FIT_MIN_OFFSET (32 * KiB)
#define FIT_MAX_SIZE        (16 * MiB)

static const uint32_t egon_sectors[] = { 16, 256 };

typedef struct AwD1Egon {
    uint8_t *data;
    uint32_t len;
    uint32_t sector;
} AwD1Egon;

static bool allwinner_d1_egon_valid(const uint8_t *buf, uint32_t len)
{
    uint32_t sum = 0;

    for (uint32_t i = 0; i < len; i += 4) {
        /* The checksum field itself is counted as the stamp value */
        sum += (i == 12) ? EGON_STAMP : ldl_le_p(buf + i);
    }
    return sum == ldl_le_p(buf + 12);
}

/* Find the boot file on the SD card; false if there is none */
static bool allwinner_d1_read_egon(BlockBackend *blk, AwD1Egon *egon)
{
    for (int i = 0; i < ARRAY_SIZE(egon_sectors); i++) {
        int64_t offset = (int64_t)egon_sectors[i] * 512;
        uint8_t head[EGON_HEAD_SIZE];
        g_autofree uint8_t *buf = NULL;
        uint32_t len;

        if (blk_pread(blk, offset, sizeof(head), head, 0) < 0 ||
            memcmp(head + 4, EGON_MAGIC, strlen(EGON_MAGIC))) {
            continue;
        }
        len = ldl_le_p(head + 16);
        if (len < EGON_HEAD_SIZE || len > AW_D1_SRAM_A1_SIZE || len % 4) {
            warn_report("allwinner-d1: eGON boot file at sector %u does not "
                        "fit in SRAM", egon_sectors[i]);
            continue;
        }
        buf = g_malloc(len);
        if (blk_pread(blk, offset, len, buf, 0) < 0) {
            continue;
        }
        if (!allwinner_d1_egon_valid(buf, len)) {
            warn_report("allwinner-d1: bad eGON checksum at sector %u",
                        egon_sectors[i]);
            continue;
        }
        egon->data = g_steal_pointer(&buf);
        egon->len = len;
        egon->sector = egon_sectors[i];
        return true;
    }
    return false;
}

/* A U-Boot SPL, as opposed to Allwinner's boot0 */
static bool allwinner_d1_egon_is_spl(const AwD1Egon *egon)
{
    return !memcmp(egon->data + 0x14, EGON_SPL_SIGNATURE,
                   strlen(EGON_SPL_SIGNATURE));
}

/* Load the boot file into SRAM A1, where the CPU starts it */
static void allwinner_d1_load_egon(AwD1Egon *egon)
{
    stl_le_p(egon->data + EGON_BOOT_MEDIA,
             egon->sector == 256 ? EGON_BOOT_MMC0_HIGH : EGON_BOOT_MMC0);
    rom_add_blob_fixed_as("egon", egon->data, egon->len,
                          allwinner_d1_memmap[AW_D1_DEV_SRAM_A1],
                          &address_space_memory);
}

/* The "fdt" image of the default configuration of a U-Boot FIT */
static void *allwinner_d1_fit_fdt(BlockBackend *blk, int64_t offset)
{
    struct fdt_header head;
    g_autofree void *fit = NULL;
    void *fdt;
    const void *data;
    const fdt32_t *pos, *off, *size;
    const char *name;
    int confs, images, node, len;
    uint32_t fit_size, data_off, data_len;

    if (blk_pread(blk, offset, sizeof(head), &head, 0) < 0 ||
        fdt_magic(&head) != FDT_MAGIC) {
        return NULL;
    }
    fit_size = fdt_totalsize(&head);
    if (fit_size < sizeof(head) || fit_size > FIT_MAX_SIZE) {
        return NULL;
    }
    fit = g_malloc(fit_size);
    if (blk_pread(blk, offset, fit_size, fit, 0) < 0 ||
        fdt_check_header(fit)) {
        return NULL;
    }

    confs = fdt_path_offset(fit, "/configurations");
    name = confs < 0 ? NULL : fdt_getprop(fit, confs, "default", NULL);
    node = name ? fdt_subnode_offset(fit, confs, name) : -1;
    name = node < 0 ? NULL : fdt_getprop(fit, node, "fdt", NULL);
    images = fdt_path_offset(fit, "/images");
    node = name && images >= 0 ? fdt_subnode_offset(fit, images, name) : -1;
    if (node < 0) {
        return NULL;
    }

    data = fdt_getprop(fit, node, "data", &len);
    if (data) {
        data_len = len;
        fdt = g_memdup2(data, data_len);
    } else {
        /* External data, behind the FIT structure (mkimage -E) */
        pos = fdt_getprop(fit, node, "data-position", NULL);
        off = fdt_getprop(fit, node, "data-offset", NULL);
        size = fdt_getprop(fit, node, "data-size", NULL);
        if (!size || (!pos && !off)) {
            return NULL;
        }
        data_off = pos ? fdt32_to_cpu(*pos) :
                   ROUND_UP(fit_size, 4) + fdt32_to_cpu(*off);
        data_len = fdt32_to_cpu(*size);
        if (data_len > FIT_MAX_SIZE) {
            return NULL;
        }
        fdt = g_malloc(data_len);
        if (blk_pread(blk, offset + data_off, data_len, fdt, 0) < 0) {
            g_free(fdt);
            return NULL;
        }
    }

    if (data_len < sizeof(head) || fdt_check_header(fdt) ||
        fdt_totalsize(fdt) > data_len) {
        g_free(fdt);
        return NULL;
    }
    return fdt;
}

/* The device tree appended to the SPL */
static void *allwinner_d1_egon_fdt(const AwD1Egon *egon)
{
    for (uint32_t off = EGON_HEAD_SIZE;
         off + sizeof(struct fdt_header) <= egon->len; off += 4) {
        const void *fdt = egon->data + off;

        if (fdt_magic(fdt) == FDT_MAGIC && !fdt_check_header(fdt) &&
            fdt_totalsize(fdt) <= egon->len - off) {
            return g_memdup2(fdt, fdt_totalsize(fdt));
        }
    }
    return NULL;
}

/*
 * The board device tree that comes with the boot firmware: U-Boot's,
 * from the FIT behind the SPL, or else the SPL's own. The firmware hands
 * it on itself; QEMU only reads it to wire up the board (SD card detect).
 */
static void *allwinner_d1_board_fdt(BlockBackend *blk, const AwD1Egon *egon)
{
    int64_t fit = (int64_t)egon->sector * 512 +
                  MAX(egon->len, EGON_FIT_MIN_OFFSET);
    void *fdt = allwinner_d1_fit_fdt(blk, fit);

    return fdt ? fdt : allwinner_d1_egon_fdt(egon);
}

/*
 * boot0 emulation.
 *
 * On hardware the BROM loads boot0 from the SD card; boot0 trains DRAM,
 * then loads the TOC1 package (OpenSBI, U-Boot and a DTB) from sector 32800
 * (backup at sector 24576), patches the DTB memory node and jumps to
 * OpenSBI. boot0's own DRAM training is not emulated, so QEMU performs the
 * boot0 steps directly, which lets vendor D1 SD card images boot.
 */
#define TOC1_MAGIC          0x89119800
#define TOC1_STAMP          0x5f0a6c39
#define TOC1_HEAD_SIZE      64
#define TOC1_ITEM_SIZE      368
#define TOC1_MAX_SIZE       (16 * MiB)

static const uint32_t toc1_sectors[] = { 32800, 24576 };

typedef struct AwD1Toc1Boot {
    hwaddr opensbi_addr;
    hwaddr uboot_addr;
    hwaddr dtb_addr;
    void *dtb;
} AwD1Toc1Boot;

static bool allwinner_d1_toc1_valid(const uint8_t *buf, uint32_t len)
{
    uint32_t sum = 0;

    for (uint32_t i = 0; i < len; i += 4) {
        /* The checksum field itself is counted as the stamp value */
        sum += (i == 20) ? TOC1_STAMP : ldl_le_p(buf + i);
    }
    return sum == ldl_le_p(buf + 20);
}

static uint8_t *allwinner_d1_read_toc1(BlockBackend *blk, uint32_t *len)
{
    for (int i = 0; i < ARRAY_SIZE(toc1_sectors); i++) {
        int64_t offset = (int64_t)toc1_sectors[i] * 512;
        uint8_t head[TOC1_HEAD_SIZE];
        g_autofree uint8_t *buf = NULL;

        if (blk_pread(blk, offset, sizeof(head), head, 0) < 0 ||
            ldl_le_p(head + 16) != TOC1_MAGIC) {
            continue;
        }
        *len = ldl_le_p(head + 36);
        if (*len < TOC1_HEAD_SIZE || *len > TOC1_MAX_SIZE || *len % 4) {
            continue;
        }
        buf = g_malloc(*len);
        if (blk_pread(blk, offset, *len, buf, 0) < 0) {
            continue;
        }
        if (!allwinner_d1_toc1_valid(buf, *len)) {
            warn_report("allwinner-d1: bad TOC1 checksum at sector %u",
                        toc1_sectors[i]);
            continue;
        }
        return g_steal_pointer(&buf);
    }
    return NULL;
}

/* Load the TOC1 items from the boot SD card; false if there is none */
static bool allwinner_d1_load_toc1(BlockBackend *blk, AwD1Toc1Boot *boot)
{
    g_autofree uint8_t *toc1 = NULL;
    uint32_t len, nr;

    memset(boot, 0, sizeof(*boot));
    if (!blk) {
        return false;
    }
    toc1 = allwinner_d1_read_toc1(blk, &len);
    if (!toc1) {
        return false;
    }

    nr = ldl_le_p(toc1 + 32);
    if (TOC1_HEAD_SIZE + (uint64_t)nr * TOC1_ITEM_SIZE > len) {
        warn_report("allwinner-d1: malformed TOC1 item table");
        return false;
    }
    for (uint32_t i = 0; i < nr; i++) {
        const uint8_t *item = toc1 + TOC1_HEAD_SIZE + i * TOC1_ITEM_SIZE;
        g_autofree char *name = g_strndup((const char *)item, 64);
        uint32_t data_off = ldl_le_p(item + 64);
        uint32_t data_len = ldl_le_p(item + 68);
        hwaddr run_addr = ldl_le_p(item + 80);

        if ((uint64_t)data_off + data_len > len) {
            warn_report("allwinner-d1: TOC1 item '%s' out of bounds", name);
            return false;
        }
        if (!strcmp(name, "dtb")) {
            /* Leave room for the fixups applied before boot */
            boot->dtb = g_malloc0(data_len + 64 * KiB);
            if (fdt_open_into(toc1 + data_off, boot->dtb,
                              data_len + 64 * KiB)) {
                warn_report("allwinner-d1: TOC1 dtb is not a valid FDT");
                g_clear_pointer(&boot->dtb, g_free);
                continue;
            }
            boot->dtb_addr = run_addr;
            continue;
        }
        if (!strcmp(name, "opensbi") || !strcmp(name, "monitor")) {
            boot->opensbi_addr = run_addr;
        } else if (!strcmp(name, "u-boot")) {
            boot->uboot_addr = run_addr;
        }
        rom_add_blob_fixed_as(name, toc1 + data_off, data_len, run_addr,
                              &address_space_memory);
    }

    if (!boot->opensbi_addr || !boot->uboot_addr) {
        warn_report("allwinner-d1: TOC1 lacks an opensbi or u-boot item");
        return false;
    }
    return true;
}

/* Add the /memory node and make sure /chosen exists */
static void allwinner_d1_fixup_fdt(MachineState *machine)
{
    void *fdt = machine->fdt;
    hwaddr base = allwinner_d1_memmap[AW_D1_DEV_DRAM];
    g_autofree char *name = g_strdup_printf("/memory@%" HWADDR_PRIx, base);
    uint32_t acells, scells;

    acells = qemu_fdt_getprop_cell(fdt, "/", "#address-cells",
                                   NULL, &error_fatal);
    scells = qemu_fdt_getprop_cell(fdt, "/", "#size-cells",
                                   NULL, &error_fatal);

    if (fdt_path_offset(fdt, name) < 0) {
        qemu_fdt_add_subnode(fdt, name);
    }
    qemu_fdt_setprop_string(fdt, name, "device_type", "memory");
    if (acells == 2 && scells == 2) {
        qemu_fdt_setprop_sized_cells(fdt, name, "reg", 2, base,
                                     2, machine->ram_size);
    } else if (acells == 1 && scells == 1) {
        qemu_fdt_setprop_cells(fdt, name, "reg", base, machine->ram_size);
    } else {
        error_report("unsupported #address-cells/#size-cells in DTB");
        exit(1);
    }

    if (fdt_path_offset(fdt, "/chosen") < 0) {
        qemu_fdt_add_subnode(fdt, "/chosen");
    }
    if (!fdt_getprop(fdt, fdt_path_offset(fdt, "/chosen"),
                     "stdout-path", NULL)) {
        qemu_fdt_setprop_string(fdt, "/chosen", "stdout-path",
                                "serial0:115200n8");
    }
}

typedef enum AwD1Boot {
    AW_D1_BOOT_DIRECT,
    AW_D1_BOOT_BROM,
    AW_D1_BOOT_TOC1,
} AwD1Boot;

/*
 * Pick the boot path for an SD card only boot: the boot ROM for a U-Boot
 * SPL, the boot0 shortcut for a TOC1 package without one (boot0's DRAM
 * training is not emulated), or what "boot-mode=" asks for.
 */
static AwD1Boot allwinner_d1_select_boot(AwD1MachineState *m,
                                         BlockBackend *blk, AwD1Egon *egon,
                                         AwD1Toc1Boot *toc1)
{
    bool any = !strcmp(m->boot, "auto");
    bool egon_found = false;

    if (blk && (any || !strcmp(m->boot, "brom"))) {
        egon_found = allwinner_d1_read_egon(blk, egon);
        if (egon_found && (!any || allwinner_d1_egon_is_spl(egon))) {
            return AW_D1_BOOT_BROM;
        }
    }
    if ((any || !strcmp(m->boot, "toc1")) &&
        allwinner_d1_load_toc1(blk, toc1)) {
        return AW_D1_BOOT_TOC1;
    }
    if (egon_found) {
        return AW_D1_BOOT_BROM;
    }

    error_report("allwinner-d1: no %s on the SD card; attach a bootable D1 "
                 "SD card image with -drive if=sd,... or pass -kernel/-bios",
                 !strcmp(m->boot, "toc1") ? "TOC1 package" :
                 !strcmp(m->boot, "brom") ? "eGON boot file" :
                 "boot firmware");
    exit(1);
}

static void allwinner_d1_machine_init(MachineState *machine)
{
    AwD1MachineState *m = AW_D1_MACHINE(machine);
    AwD1State *s = &m->soc;
    hwaddr dram_base = allwinner_d1_memmap[AW_D1_DEV_DRAM];
    hwaddr start_addr = dram_base;
    hwaddr firmware_end_addr, kernel_start_addr;
    uint64_t kernel_entry = 0;
    uint64_t fdt_load_addr;
    RISCVBootInfo boot_info;
    AwD1Toc1Boot toc1 = { 0 };
    g_autofree uint8_t *egon_data = NULL;
    AwD1Egon egon = { 0 };
    AwD1Boot boot = AW_D1_BOOT_DIRECT;
    DriveInfo *di = drive_get(IF_SD, 0, 0);
    BlockBackend *blk = di ? blk_by_legacy_dinfo(di) : NULL;

    if (machine->ram_size > AW_D1_DRAM_MAX_SIZE) {
        error_report("Requested RAM size is more than supported: %dMiB",
                     (int)(AW_D1_DRAM_MAX_SIZE / MiB));
        exit(1);
    }

    /*
     * Without -kernel/-bios, boot the SD card image the way the real boot
     * chain does.
     */
    if (!machine->kernel_filename && !machine->firmware) {
        boot = allwinner_d1_select_boot(m, blk, &egon, &toc1);
        egon_data = egon.data;
    }

    if (boot == AW_D1_BOOT_BROM) {
        if (machine->dtb) {
            warn_report("allwinner-d1: -dtb is ignored when the boot "
                        "firmware runs: it brings its own device tree");
        }
        machine->fdt = allwinner_d1_board_fdt(blk, &egon);
        if (!machine->fdt) {
            warn_report("allwinner-d1: no device tree found with the boot "
                        "firmware, SD card detect is not wired up");
        }
    } else if (machine->dtb) {
        /* -dtb replaces the DTB from the TOC1 package */
        machine->fdt = load_device_tree(machine->dtb, &m->fdt_size);
        if (!machine->fdt) {
            error_report("load_device_tree() failed");
            exit(1);
        }
        g_free(toc1.dtb);
    } else if (toc1.dtb) {
        machine->fdt = toc1.dtb;
    } else {
        error_report("allwinner-d1: no device tree; attach a bootable D1 SD "
                     "card image with -drive if=sd,... or pass -dtb");
        exit(1);
    }

    /* SoC, with the DRAM behind its DRAM controller */
    object_initialize_child(OBJECT(machine), "soc", s, TYPE_AW_D1);
    object_property_set_str(OBJECT(s), "cpu-type", machine->cpu_type,
                            &error_abort);
    object_property_set_link(OBJECT(s), "ram", OBJECT(machine->ram),
                             &error_abort);
    /* The upstream D1 board DTs put the Ethernet PHY at MDIO address 1 */
    object_property_set_uint(OBJECT(s), "emac-phy-addr", 1, &error_abort);
    qdev_realize(DEVICE(s), NULL, &error_fatal);

    /* SD card on MMC0, optional second card on the eMMC controller (MMC2) */
    allwinner_d1_attach_sd(machine, s, 0, 0);
    allwinner_d1_attach_sd(machine, s, 2, 1);

    if (boot == AW_D1_BOOT_BROM) {
        /* The firmware sizes the DRAM itself, like on hardware */
        if (!s->dramc.col_bits) {
            error_report("allwinner-d1: the boot firmware can only size "
                         "power of two RAM sizes from 64 MiB to %d MiB",
                         (int)(AW_D1_DRAM_MAX_SIZE / MiB));
            exit(1);
        }
        allwinner_d1_load_egon(&egon);
        riscv_setup_rom_reset_vec(machine, &s->cpus,
                                  allwinner_d1_memmap[AW_D1_DEV_SRAM_A1],
                                  allwinner_d1_memmap[AW_D1_DEV_BROM],
                                  AW_D1_BROM_SIZE, 0, 0);
        return;
    }

    allwinner_d1_fixup_fdt(machine);

    riscv_boot_info_init(&boot_info, &s->cpus);

    if (boot == AW_D1_BOOT_TOC1) {
        /* boot0 hands over to OpenSBI, which then starts U-Boot in S-mode */
        fdt_load_addr = toc1.dtb_addr ? toc1.dtb_addr :
                        riscv_compute_fdt_addr(dram_base, machine->ram_size,
                                               machine, &boot_info);
        riscv_load_fdt(fdt_load_addr, machine->fdt);
        riscv_setup_rom_reset_vec(machine, &s->cpus, toc1.opensbi_addr,
                                  allwinner_d1_memmap[AW_D1_DEV_BROM],
                                  AW_D1_BROM_SIZE, toc1.uboot_addr,
                                  fdt_load_addr);
        return;
    }

    /* M-mode firmware (OpenSBI fw_dynamic by default) at the start of DRAM */
    firmware_end_addr = riscv_find_and_load_firmware(machine,
                            riscv_default_firmware_name(&s->cpus),
                            &start_addr, NULL);

    if (machine->kernel_filename) {
        kernel_start_addr = riscv_calc_kernel_start_addr(&boot_info,
                                                         firmware_end_addr);
        riscv_load_kernel(machine, &boot_info, kernel_start_addr, true, NULL);
        kernel_entry = boot_info.image_low_addr;
    }

    fdt_load_addr = riscv_compute_fdt_addr(dram_base, machine->ram_size,
                                           machine, &boot_info);
    riscv_load_fdt(fdt_load_addr, machine->fdt);

    riscv_setup_rom_reset_vec(machine, &s->cpus, start_addr,
                              allwinner_d1_memmap[AW_D1_DEV_BROM],
                              AW_D1_BROM_SIZE, kernel_entry, fdt_load_addr);
}

static char *allwinner_d1_get_boot(Object *obj, Error **errp)
{
    return g_strdup(AW_D1_MACHINE(obj)->boot);
}

static void allwinner_d1_set_boot(Object *obj, const char *value, Error **errp)
{
    AwD1MachineState *m = AW_D1_MACHINE(obj);

    if (strcmp(value, "auto") && strcmp(value, "brom") &&
        strcmp(value, "toc1")) {
        error_setg(errp, "Invalid boot-mode value '%s'", value);
        error_append_hint(errp, "Valid values are auto, brom and toc1.\n");
        return;
    }
    g_free(m->boot);
    m->boot = g_strdup(value);
}

static void allwinner_d1_machine_instance_init(Object *obj)
{
    AW_D1_MACHINE(obj)->boot = g_strdup("auto");
}

static void allwinner_d1_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Allwinner D1 (sun20i) based boards";
    mc->init = allwinner_d1_machine_init;
    mc->max_cpus = 1;
    mc->default_cpu_type = TYPE_RISCV_CPU_THEAD_C906;
    mc->default_ram_size = 1 * GiB;
    mc->default_ram_id = "allwinner-d1.ram";
    mc->block_default_type = IF_SD;

    object_class_property_add_str(oc, "boot-mode", allwinner_d1_get_boot,
                                  allwinner_d1_set_boot);
    object_class_property_set_description(oc, "boot-mode",
        "SD card boot path: brom (run the boot file, U-Boot SPL or boot0, "
        "as the boot ROM does), toc1 (load the TOC1 package as boot0 "
        "would) or auto (brom for a U-Boot SPL, else toc1)");
}

static const TypeInfo allwinner_d1_machine_type_info = {
    .name = TYPE_AW_D1_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(AwD1MachineState),
    .instance_init = allwinner_d1_machine_instance_init,
    .class_init = allwinner_d1_machine_class_init,
};

static void allwinner_d1_register_types(void)
{
    type_register_static(&allwinner_d1_type_info);
    type_register_static(&allwinner_d1_machine_type_info);
}

type_init(allwinner_d1_register_types)

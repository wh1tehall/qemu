/*
 * Allwinner D1 (sun20i) System on Chip emulation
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
 * The Allwinner D1 is a single-core T-Head XuanTie C906 (RV64GC) SoC,
 * used on boards such as the Nezha, Sipeed Lichee RV, MangoPi MQ Pro and
 * ClockworkPi. The memory map and interrupt numbers below follow the
 * upstream Linux sun20i-d1s.dtsi / sun20i-d1.dtsi device trees.
 */

#ifndef HW_RISCV_ALLWINNER_D1_H
#define HW_RISCV_ALLWINNER_D1_H

#include "hw/boards.h"
#include "hw/riscv/riscv_hart.h"
#include "hw/sd/allwinner-sdhost.h"
#include "hw/misc/allwinner-d1-ccu.h"
#include "hw/misc/allwinner-d1-ce.h"
#include "hw/misc/allwinner-d1-dramc.h"
#include "hw/misc/allwinner-d1-ths.h"
#include "hw/gpio/allwinner-d1-pio.h"
#include "hw/timer/allwinner-a10-pit.h"
#include "hw/watchdog/allwinner-wdt.h"
#include "hw/i2c/allwinner-i2c.h"
#include "hw/net/allwinner-sun8i-emac.h"
#include "hw/rtc/allwinner-d1-rtc.h"
#include "qom/object.h"

/**
 * Allwinner D1 device list
 *
 * This enumeration can be used to refer to a particular device in the
 * D1 SoC, e.g. for the physical memory base address of each device.
 */
enum {
    AW_D1_DEV_BROM,
    AW_D1_DEV_SRAM_A1,
    AW_D1_DEV_SRAM_DSP,
    AW_D1_DEV_DSP_WDT,
    AW_D1_DEV_SRAM_C,
    AW_D1_DEV_PERIPH,
    AW_D1_DEV_PIO,
    AW_D1_DEV_CCU,
    AW_D1_DEV_THS,
    AW_D1_DEV_TIMER,
    AW_D1_DEV_WDT,
    AW_D1_DEV_UART0,
    AW_D1_DEV_UART1,
    AW_D1_DEV_UART2,
    AW_D1_DEV_UART3,
    AW_D1_DEV_UART4,
    AW_D1_DEV_UART5,
    AW_D1_DEV_TWI0,
    AW_D1_DEV_TWI1,
    AW_D1_DEV_TWI2,
    AW_D1_DEV_TWI3,
    AW_D1_DEV_SYSCON,
    AW_D1_DEV_DRAMC,
    AW_D1_DEV_CE,
    AW_D1_DEV_MMC0,
    AW_D1_DEV_MMC1,
    AW_D1_DEV_MMC2,
    AW_D1_DEV_EHCI0,
    AW_D1_DEV_OHCI0,
    AW_D1_DEV_EHCI1,
    AW_D1_DEV_OHCI1,
    AW_D1_DEV_EMAC,
    AW_D1_DEV_RISCV_WDT,
    AW_D1_DEV_R_CCU,
    AW_D1_DEV_RTC,
    AW_D1_DEV_PLIC,
    AW_D1_DEV_CLINT,
    AW_D1_DEV_DRAM,
};

/** Number of UARTs / I2C controllers / SD-MMC controllers in the SoC */
#define AW_D1_NUM_UARTS     (6)
#define AW_D1_NUM_I2CS      (4)
#define AW_D1_NUM_MMCS      (3)
#define AW_D1_NUM_WDTS      (3)

/** Maximum supported DRAM size (0x40000000 - 0xbfffffff) */
#define AW_D1_DRAM_MAX_SIZE (2 * GiB)

/**
 * Object model
 * @{
 */

#define TYPE_AW_D1 "allwinner-d1"
OBJECT_DECLARE_SIMPLE_TYPE(AwD1State, AW_D1)

#define TYPE_AW_D1_MACHINE MACHINE_TYPE_NAME("allwinner-d1")
OBJECT_DECLARE_SIMPLE_TYPE(AwD1MachineState, AW_D1_MACHINE)

/** @} */

/**
 * Allwinner D1 object model
 *
 * This structure holds all state of the integrated devices of the SoC.
 */
struct AwD1State {
    /*< private >*/
    DeviceState parent_obj;
    /*< public >*/

    RISCVHartArrayState cpus;
    const hwaddr *memmap;
    DeviceState *plic;

    AwD1PioState pio;
    AwD1ClockCtlState ccu;
    AwD1ThsState ths;
    AwA10PITState timer;
    AwWdtState wdt[AW_D1_NUM_WDTS];
    AWI2CState i2c[AW_D1_NUM_I2CS];
    AwSdHostState mmc[AW_D1_NUM_MMCS];
    AwSun8iEmacState emac;
    AwD1RtcState rtc;
    AwD1CeState ce;
    AwD1DramCtlState dramc;

    MemoryRegion brom;
    MemoryRegion sram_a1;
    MemoryRegion sram_dsp;
    MemoryRegion sram_c;
    MemoryRegion syscon;
    MemoryRegion r_ccu;
};

/**
 * Allwinner D1 board (machine) state
 */
struct AwD1MachineState {
    /*< private >*/
    MachineState parent_obj;
    /*< public >*/

    AwD1State soc;
    int fdt_size;
    char *boot;
};

#endif /* HW_RISCV_ALLWINNER_D1_H */

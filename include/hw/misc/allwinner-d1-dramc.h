/*
 * Allwinner D1 (sun20i) DRAM Controller emulation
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

#ifndef HW_MISC_ALLWINNER_D1_DRAMC_H
#define HW_MISC_ALLWINNER_D1_DRAMC_H

#include "qom/object.h"
#include "hw/sysbus.h"
#include "system/memory.h"

/**
 * @name Constants
 * @{
 */

/** Size of the register window: MCTL_COM at +0x0, MCTL_PHY at +0x1000 */
#define AW_D1_DRAMC_IOSIZE      (0x2000)

/** Total number of known registers */
#define AW_D1_DRAMC_REGS_NUM    (AW_D1_DRAMC_IOSIZE / sizeof(uint32_t))

/** Size of the DRAM address window (0x40000000 - 0xbfffffff) */
#define AW_D1_DRAMC_WINDOW_SIZE (2 * GiB)

/** Maximum number of RAM mirrors in the DRAM address window */
#define AW_D1_DRAMC_MIRRORS_MAX (32)

/** @} */

/**
 * @name Object model
 * @{
 */

#define TYPE_AW_D1_DRAMC    "allwinner-d1-dramc"
OBJECT_DECLARE_SIMPLE_TYPE(AwD1DramCtlState, AW_D1_DRAMC)

/** @} */

/**
 * Allwinner D1 DRAMC object instance state.
 */
struct AwD1DramCtlState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    /** The DRAM chips behind the controller */
    MemoryRegion *ram;

    /** Geometry of the DRAM chips (address bits), 0 if not emulated */
    uint8_t col_bits;
    uint8_t row_bits;
    uint8_t bank_bits;

    /** Maps I/O registers in physical memory */
    MemoryRegion iomem;

    /** DRAM address window: the RAM, its mirrors and the remap overlay */
    MemoryRegion window;
    MemoryRegion ram_alias[AW_D1_DRAMC_MIRRORS_MAX];
    MemoryRegion remap;

    /** Array of hardware registers */
    uint32_t regs[AW_D1_DRAMC_REGS_NUM];
};

#endif /* HW_MISC_ALLWINNER_D1_DRAMC_H */

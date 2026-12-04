/*
 * Allwinner D1 (sun20i) Crypto Engine emulation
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

#ifndef HW_MISC_ALLWINNER_D1_CE_H
#define HW_MISC_ALLWINNER_D1_CE_H

#include "qom/object.h"
#include "hw/sysbus.h"

/** Size of register I/O address space used by the CE device */
#define AW_D1_CE_IOSIZE         (0x800)

#define TYPE_AW_D1_CE    "allwinner-d1-ce"
OBJECT_DECLARE_SIMPLE_TYPE(AwD1CeState, AW_D1_CE)

/**
 * Allwinner D1 CE object instance state.
 */
struct AwD1CeState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;

    /** Address space used for task descriptor and data accesses */
    MemoryRegion *dma_mr;
    AddressSpace dma_as;

    uint32_t regs[AW_D1_CE_IOSIZE / sizeof(uint32_t)];
};

#endif /* HW_MISC_ALLWINNER_D1_CE_H */

/*
 * Allwinner D1 (sun20i) GPIO / pin controller emulation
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

#ifndef HW_GPIO_ALLWINNER_D1_PIO_H
#define HW_GPIO_ALLWINNER_D1_PIO_H

#include "qom/object.h"
#include "hw/sysbus.h"

/** Size of register I/O address space used by the PIO device */
#define AW_D1_PIO_IOSIZE        (0x800)

/** Number of 32-pin banks (PA..PG; PA is not bonded out on the D1) */
#define AW_D1_PIO_NUM_BANKS     (7)
#define AW_D1_PIO_BANK_PINS     (32)
#define AW_D1_PIO_NUM_PINS      (AW_D1_PIO_NUM_BANKS * AW_D1_PIO_BANK_PINS)

#define TYPE_AW_D1_PIO    "allwinner-d1-pio"
OBJECT_DECLARE_SIMPLE_TYPE(AwD1PioState, AW_D1_PIO)

/**
 * Allwinner D1 PIO object instance state.
 *
 * GPIO input line n (bank * 32 + pin) sets the level the guest reads back
 * from a pin configured as input; output pins read back the data latch.
 */
struct AwD1PioState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;

    uint32_t regs[AW_D1_PIO_IOSIZE / sizeof(uint32_t)];
    uint32_t input[AW_D1_PIO_NUM_BANKS];
};

#endif /* HW_GPIO_ALLWINNER_D1_PIO_H */

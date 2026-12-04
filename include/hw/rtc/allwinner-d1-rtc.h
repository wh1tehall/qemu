/*
 * Allwinner D1 (sun20i) Real Time Clock emulation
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

#ifndef HW_RTC_ALLWINNER_D1_RTC_H
#define HW_RTC_ALLWINNER_D1_RTC_H

#include "qom/object.h"
#include "hw/sysbus.h"
#include "qemu/timer.h"

/** Size of register I/O address space used by the RTC device */
#define AW_D1_RTC_IOSIZE        (0x400)

#define TYPE_AW_D1_RTC    "allwinner-d1-rtc"
OBJECT_DECLARE_SIMPLE_TYPE(AwD1RtcState, AW_D1_RTC)

/**
 * Allwinner D1 RTC object instance state.
 *
 * The calendar is kept as an offset from the QEMU RTC clock, so it keeps
 * running while the guest executes.
 */
struct AwD1RtcState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *alarm;

    /** Guest time in seconds minus the RTC clock in seconds */
    int64_t offset;

    uint32_t regs[AW_D1_RTC_IOSIZE / sizeof(uint32_t)];
};

#endif /* HW_RTC_ALLWINNER_D1_RTC_H */

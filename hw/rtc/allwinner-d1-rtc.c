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

/*
 * Unlike the older sun6i RTC, the D1 (and R329) date register holds a
 * linear day number; Linux and the BSP count it from the UNIX epoch.
 * The calendar runs continuously. The register block also contains the
 * 32 kHz oscillator and clock output controls used by the Linux RTC clock
 * driver; these are plain storage. Alarm 0 uses the same day + time
 * encoding as the calendar.
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/timer.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/rtc.h"
#include "system/system.h"
#include "hw/rtc/allwinner-d1-rtc.h"

/* RTC register offsets */
enum {
    REG_LOSC_CTRL               = 0x0000,
    REG_LOSC_AUTO_SWT_STA       = 0x0004,
    REG_DATE                    = 0x0010,
    REG_TIME                    = 0x0014,
    REG_ALARM0_DAY              = 0x0020,
    REG_ALARM0_TIME             = 0x0024,
    REG_ALARM0_ENABLE           = 0x0028,
    REG_ALARM0_IRQ_EN           = 0x002c,
    REG_ALARM0_IRQ_STA          = 0x0030,
};

/* RTC register flags */
enum {
    REG_LOSC_CTRL_YMD_ACC       = (1 << 7),
    REG_LOSC_CTRL_HMS_ACC       = (1 << 8),
    REG_LOSC_AUTO_SWT_EXT       = (1 << 0),
    REG_ALARM0_BIT              = (1 << 0),
};

#define SECS_PER_DAY            (24 * 60 * 60)

#define REG_INDEX(offset)    (offset / sizeof(uint32_t))

static int64_t allwinner_d1_rtc_clock(void)
{
    return qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;
}

static int64_t allwinner_d1_rtc_get_time(AwD1RtcState *s)
{
    return allwinner_d1_rtc_clock() + s->offset;
}

static void allwinner_d1_rtc_set_time(AwD1RtcState *s, int64_t time)
{
    s->offset = time - allwinner_d1_rtc_clock();
}

static int64_t allwinner_d1_rtc_hms_to_secs(uint32_t val)
{
    return ((val >> 16) & 0x1f) * 3600 + ((val >> 8) & 0x3f) * 60 +
           (val & 0x3f);
}

static void allwinner_d1_rtc_update_irq(AwD1RtcState *s)
{
    qemu_set_irq(s->irq, s->regs[REG_INDEX(REG_ALARM0_IRQ_STA)] &
                         s->regs[REG_INDEX(REG_ALARM0_IRQ_EN)] &
                         REG_ALARM0_BIT);
}

/* Fire alarm 0 if it is due, otherwise (re)arm the timer for it */
static void allwinner_d1_rtc_check_alarm(AwD1RtcState *s)
{
    int64_t target;

    if (!(s->regs[REG_INDEX(REG_ALARM0_ENABLE)] & REG_ALARM0_BIT)) {
        timer_del(s->alarm);
        return;
    }

    target = (s->regs[REG_INDEX(REG_ALARM0_DAY)] & 0xffff) * SECS_PER_DAY +
             allwinner_d1_rtc_hms_to_secs(s->regs[REG_INDEX(REG_ALARM0_TIME)]);
    if (allwinner_d1_rtc_get_time(s) >= target) {
        timer_del(s->alarm);
        s->regs[REG_INDEX(REG_ALARM0_IRQ_STA)] |= REG_ALARM0_BIT;
        allwinner_d1_rtc_update_irq(s);
    } else {
        timer_mod(s->alarm, (target - s->offset) * NANOSECONDS_PER_SECOND);
    }
}

static void allwinner_d1_rtc_alarm_cb(void *opaque)
{
    allwinner_d1_rtc_check_alarm(AW_D1_RTC(opaque));
}

static uint64_t allwinner_d1_rtc_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    AwD1RtcState *s = AW_D1_RTC(opaque);
    int64_t now = allwinner_d1_rtc_get_time(s);
    int64_t sod = now % SECS_PER_DAY;

    switch (offset) {
    case REG_LOSC_AUTO_SWT_STA:
        /* The external 32.768 kHz crystal is running and selected */
        return REG_LOSC_AUTO_SWT_EXT;
    case REG_DATE:
        return (now / SECS_PER_DAY) & 0xffff;
    case REG_TIME:
        return ((sod / 3600) << 16) | (((sod / 60) % 60) << 8) | (sod % 60);
    default:
        return s->regs[REG_INDEX(offset)];
    }
}

static void allwinner_d1_rtc_write(void *opaque, hwaddr offset,
                                   uint64_t val, unsigned size)
{
    AwD1RtcState *s = AW_D1_RTC(opaque);
    int64_t now = allwinner_d1_rtc_get_time(s);
    int64_t day = now / SECS_PER_DAY;
    int64_t sod = now % SECS_PER_DAY;

    switch (offset) {
    case REG_LOSC_CTRL:
        /* Calendar register updates complete instantly */
        val &= ~(REG_LOSC_CTRL_YMD_ACC | REG_LOSC_CTRL_HMS_ACC);
        break;
    case REG_LOSC_AUTO_SWT_STA:
        return;
    case REG_DATE:
        allwinner_d1_rtc_set_time(s, (val & 0xffff) * SECS_PER_DAY + sod);
        allwinner_d1_rtc_check_alarm(s);
        return;
    case REG_TIME:
        sod = allwinner_d1_rtc_hms_to_secs(val);
        allwinner_d1_rtc_set_time(s, day * SECS_PER_DAY + sod);
        allwinner_d1_rtc_check_alarm(s);
        return;
    case REG_ALARM0_IRQ_STA:
        /* Write 1 to clear */
        s->regs[REG_INDEX(offset)] &= ~val;
        allwinner_d1_rtc_update_irq(s);
        return;
    default:
        break;
    }

    s->regs[REG_INDEX(offset)] = val;

    switch (offset) {
    case REG_ALARM0_DAY:
    case REG_ALARM0_TIME:
    case REG_ALARM0_ENABLE:
        allwinner_d1_rtc_check_alarm(s);
        break;
    case REG_ALARM0_IRQ_EN:
        allwinner_d1_rtc_update_irq(s);
        break;
    default:
        break;
    }
}

static const MemoryRegionOps allwinner_d1_rtc_ops = {
    .read = allwinner_d1_rtc_read,
    .write = allwinner_d1_rtc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .impl.min_access_size = 4,
};

static void allwinner_d1_rtc_reset(DeviceState *dev)
{
    AwD1RtcState *s = AW_D1_RTC(dev);
    struct tm now;

    memset(s->regs, 0, sizeof(s->regs));
    timer_del(s->alarm);
    qemu_irq_lower(s->irq);

    /* Start from the host (or -rtc base) date and time */
    qemu_get_timedate(&now, 0);
    allwinner_d1_rtc_set_time(s, mktimegm(&now));
}

static void allwinner_d1_rtc_init(Object *obj)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    AwD1RtcState *s = AW_D1_RTC(obj);

    memory_region_init_io(&s->iomem, obj, &allwinner_d1_rtc_ops, s,
                          TYPE_AW_D1_RTC, AW_D1_RTC_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->alarm = timer_new_ns(rtc_clock, allwinner_d1_rtc_alarm_cb, s);
}

static const VMStateDescription allwinner_d1_rtc_vmstate = {
    .name = "allwinner-d1-rtc",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(offset, AwD1RtcState),
        VMSTATE_TIMER_PTR(alarm, AwD1RtcState),
        VMSTATE_UINT32_ARRAY(regs, AwD1RtcState,
                             AW_D1_RTC_IOSIZE / sizeof(uint32_t)),
        VMSTATE_END_OF_LIST()
    }
};

static void allwinner_d1_rtc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, allwinner_d1_rtc_reset);
    dc->vmsd = &allwinner_d1_rtc_vmstate;
}

static const TypeInfo allwinner_d1_rtc_info = {
    .name          = TYPE_AW_D1_RTC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_init = allwinner_d1_rtc_init,
    .instance_size = sizeof(AwD1RtcState),
    .class_init    = allwinner_d1_rtc_class_init,
};

static void allwinner_d1_rtc_register(void)
{
    type_register_static(&allwinner_d1_rtc_info);
}

type_init(allwinner_d1_rtc_register)

/*
 * Allwinner D1 (sun20i) Thermal Sensor emulation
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
 * The control, filter and interrupt registers are plain storage. The data
 * register holds a reading that converts back to the configured
 * temperature. The data ready interrupt is not modelled; Linux polls.
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "hw/misc/allwinner-d1-ths.h"

/* THS register offsets */
enum {
    REG_THS_DATA                = 0x00c0,
};

/* Conversion used by the D1 BSP and Linux: T(mC) = OFFSET - reg * SCALE / 10 */
#define THS_OFFSET              188552
#define THS_SCALE               673

#define REG_INDEX(offset)    (offset / sizeof(uint32_t))

static uint64_t allwinner_d1_ths_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    AwD1ThsState *s = AW_D1_THS(opaque);

    switch (offset) {
    case REG_THS_DATA:
        return ((THS_OFFSET - s->temperature) * 10 / THS_SCALE) & 0xfff;
    default:
        return s->regs[REG_INDEX(offset)];
    }
}

static void allwinner_d1_ths_write(void *opaque, hwaddr offset,
                                   uint64_t val, unsigned size)
{
    AwD1ThsState *s = AW_D1_THS(opaque);

    if (offset == REG_THS_DATA) {
        return;
    }
    s->regs[REG_INDEX(offset)] = val;
}

static const MemoryRegionOps allwinner_d1_ths_ops = {
    .read = allwinner_d1_ths_read,
    .write = allwinner_d1_ths_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .impl.min_access_size = 4,
};

static void allwinner_d1_ths_reset(DeviceState *dev)
{
    AwD1ThsState *s = AW_D1_THS(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void allwinner_d1_ths_init(Object *obj)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    AwD1ThsState *s = AW_D1_THS(obj);

    memory_region_init_io(&s->iomem, obj, &allwinner_d1_ths_ops, s,
                          TYPE_AW_D1_THS, AW_D1_THS_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
}

static const VMStateDescription allwinner_d1_ths_vmstate = {
    .name = "allwinner-d1-ths",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, AwD1ThsState,
                             AW_D1_THS_IOSIZE / sizeof(uint32_t)),
        VMSTATE_END_OF_LIST()
    }
};

static const Property allwinner_d1_ths_properties[] = {
    DEFINE_PROP_INT32("temperature", AwD1ThsState, temperature, 45000),
};

static void allwinner_d1_ths_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, allwinner_d1_ths_reset);
    dc->vmsd = &allwinner_d1_ths_vmstate;
    device_class_set_props(dc, allwinner_d1_ths_properties);
}

static const TypeInfo allwinner_d1_ths_info = {
    .name          = TYPE_AW_D1_THS,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_init = allwinner_d1_ths_init,
    .instance_size = sizeof(AwD1ThsState),
    .class_init    = allwinner_d1_ths_class_init,
};

static void allwinner_d1_ths_register(void)
{
    type_register_static(&allwinner_d1_ths_info);
}

type_init(allwinner_d1_ths_register)

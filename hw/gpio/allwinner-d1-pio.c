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

/*
 * Pin muxing, drive and pull registers are plain storage. The data
 * register returns external input levels for pins muxed as GPIO input.
 * Pin interrupts are not modelled.
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/gpio/allwinner-d1-pio.h"

/* Per bank register layout */
#define BANK_STRIDE         0x30
#define REG_CFG0            0x00    /* CFG0..CFG3, 4 bits per pin */
#define REG_DAT             0x10
#define REG_DRV0            0x14    /* DRV0..DRV3 */
#define REG_PULL0           0x24    /* PULL0..PULL1 */

#define CFG_FUNC_INPUT      0x0
#define CFG_FUNC_EINT       0xe     /* input with interrupt sensing */
#define CFG_FUNC_DISABLED   0xf

#define REG_INDEX(offset)    (offset / sizeof(uint32_t))

static uint32_t allwinner_d1_pio_input_mask(AwD1PioState *s, int bank)
{
    uint32_t mask = 0;

    for (int pin = 0; pin < AW_D1_PIO_BANK_PINS; pin++) {
        hwaddr cfg = bank * BANK_STRIDE + REG_CFG0 + (pin / 8) * 4;
        uint32_t func = (s->regs[REG_INDEX(cfg)] >> ((pin % 8) * 4)) & 0xf;

        if (func == CFG_FUNC_INPUT || func == CFG_FUNC_EINT) {
            mask |= 1u << pin;
        }
    }
    return mask;
}

static uint64_t allwinner_d1_pio_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    AwD1PioState *s = AW_D1_PIO(opaque);
    uint32_t val = s->regs[REG_INDEX(offset)];
    int bank = offset / BANK_STRIDE;

    if (bank < AW_D1_PIO_NUM_BANKS && offset % BANK_STRIDE == REG_DAT) {
        uint32_t in_mask = allwinner_d1_pio_input_mask(s, bank);

        val = (val & ~in_mask) | (s->input[bank] & in_mask);
    }
    return val;
}

static void allwinner_d1_pio_write(void *opaque, hwaddr offset,
                                   uint64_t val, unsigned size)
{
    AwD1PioState *s = AW_D1_PIO(opaque);

    s->regs[REG_INDEX(offset)] = val;
}

static const MemoryRegionOps allwinner_d1_pio_ops = {
    .read = allwinner_d1_pio_read,
    .write = allwinner_d1_pio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .impl.min_access_size = 4,
};

static void allwinner_d1_pio_set_input(void *opaque, int n, int level)
{
    AwD1PioState *s = AW_D1_PIO(opaque);
    int bank = n / AW_D1_PIO_BANK_PINS;
    uint32_t bit = 1u << (n % AW_D1_PIO_BANK_PINS);

    if (level) {
        s->input[bank] |= bit;
    } else {
        s->input[bank] &= ~bit;
    }
}

static void allwinner_d1_pio_reset(DeviceState *dev)
{
    AwD1PioState *s = AW_D1_PIO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    for (int bank = 0; bank < AW_D1_PIO_NUM_BANKS; bank++) {
        for (int i = 0; i < 4; i++) {
            hwaddr cfg = bank * BANK_STRIDE + REG_CFG0 + i * 4;
            s->regs[REG_INDEX(cfg)] = 0x11111111u * CFG_FUNC_DISABLED;
        }
        s->regs[REG_INDEX(bank * BANK_STRIDE + REG_DRV0)] = 0x11111111;
        s->regs[REG_INDEX(bank * BANK_STRIDE + REG_DRV0 + 4)] = 0x11111111;
        s->regs[REG_INDEX(bank * BANK_STRIDE + REG_DRV0 + 8)] = 0x11111111;
        s->regs[REG_INDEX(bank * BANK_STRIDE + REG_DRV0 + 12)] = 0x11111111;
    }
}

static void allwinner_d1_pio_init(Object *obj)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    AwD1PioState *s = AW_D1_PIO(obj);

    memory_region_init_io(&s->iomem, obj, &allwinner_d1_pio_ops, s,
                          TYPE_AW_D1_PIO, AW_D1_PIO_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    qdev_init_gpio_in(DEVICE(obj), allwinner_d1_pio_set_input,
                      AW_D1_PIO_NUM_PINS);
}

static const VMStateDescription allwinner_d1_pio_vmstate = {
    .name = "allwinner-d1-pio",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, AwD1PioState,
                             AW_D1_PIO_IOSIZE / sizeof(uint32_t)),
        VMSTATE_UINT32_ARRAY(input, AwD1PioState, AW_D1_PIO_NUM_BANKS),
        VMSTATE_END_OF_LIST()
    }
};

static void allwinner_d1_pio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, allwinner_d1_pio_reset);
    dc->vmsd = &allwinner_d1_pio_vmstate;
}

static const TypeInfo allwinner_d1_pio_info = {
    .name          = TYPE_AW_D1_PIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_init = allwinner_d1_pio_init,
    .instance_size = sizeof(AwD1PioState),
    .class_init    = allwinner_d1_pio_class_init,
};

static void allwinner_d1_pio_register(void)
{
    type_register_static(&allwinner_d1_pio_info);
}

type_init(allwinner_d1_pio_register)

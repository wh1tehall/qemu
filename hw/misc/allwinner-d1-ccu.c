/*
 * Allwinner D1 (sun20i) Clock Control Unit emulation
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

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/misc/allwinner-d1-ccu.h"

/* CCU register offsets */
enum {
    REG_PLL_CPU_CTRL            = 0x0000,
    REG_PLL_DDR_CTRL            = 0x0010,
    REG_PLL_PERI_CTRL           = 0x0020,
    REG_PLL_VIDEO0_CTRL         = 0x0040,
    REG_PLL_VIDEO1_CTRL         = 0x0048,
    REG_PLL_VE_CTRL             = 0x0058,
    REG_PLL_AUDIO0_CTRL         = 0x0078,
    REG_PLL_AUDIO1_CTRL         = 0x0080,
    REG_PSI_CLK                 = 0x0510,
    REG_APB0_CLK                = 0x0520,
    REG_APB1_CLK                = 0x0524,
    REG_MBUS_CLK                = 0x0540,
    REG_DRAM_CLK                = 0x0800,
    REG_RISCV_CLK               = 0x0d00,
    REG_LAST                    = 0x0f10,
};

/* CCU register flags */
enum {
    REG_PLL_ENABLE              = (1u << 31),
    REG_PLL_LOCK                = (1 << 28),
    REG_DRAM_CLK_UPD            = (1 << 27),
};

#define REG_INDEX(offset)    (offset / sizeof(uint32_t))

static uint64_t allwinner_d1_ccu_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    const AwD1ClockCtlState *s = AW_D1_CCU(opaque);
    const uint32_t idx = REG_INDEX(offset);

    switch (offset) {
    case REG_LAST + 4 ... AW_D1_CCU_IOSIZE:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: out-of-bounds offset 0x%04x\n",
                      __func__, (uint32_t)offset);
        return 0;
    }

    return s->regs[idx];
}

static void allwinner_d1_ccu_write(void *opaque, hwaddr offset,
                                   uint64_t val, unsigned size)
{
    AwD1ClockCtlState *s = AW_D1_CCU(opaque);

    switch (offset) {
    case REG_PLL_CPU_CTRL:
    case REG_PLL_DDR_CTRL:
    case REG_PLL_PERI_CTRL:
    case REG_PLL_VIDEO0_CTRL:
    case REG_PLL_VIDEO1_CTRL:
    case REG_PLL_VE_CTRL:
    case REG_PLL_AUDIO0_CTRL:
    case REG_PLL_AUDIO1_CTRL:
        /* PLLs lock instantly */
        if (val & REG_PLL_ENABLE) {
            val |= REG_PLL_LOCK;
        } else {
            val &= ~REG_PLL_LOCK;
        }
        break;
    case REG_DRAM_CLK:
        /* Configuration update completes instantly */
        val &= ~REG_DRAM_CLK_UPD;
        break;
    case REG_LAST + 4 ... AW_D1_CCU_IOSIZE:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: out-of-bounds offset 0x%04x\n",
                      __func__, (uint32_t)offset);
        return;
    default:
        break;
    }

    s->regs[REG_INDEX(offset)] = (uint32_t) val;
}

static const MemoryRegionOps allwinner_d1_ccu_ops = {
    .read = allwinner_d1_ccu_read,
    .write = allwinner_d1_ccu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .impl.min_access_size = 4,
};

static void allwinner_d1_ccu_reset(DeviceState *dev)
{
    AwD1ClockCtlState *s = AW_D1_CCU(dev);

    memset(s->regs, 0, sizeof(s->regs));

    /*
     * Set values as left behind by the boot0 / SPL stage, so the guest
     * finds the CPU, DDR and peripheral PLLs enabled and locked:
     * PLL_CPU = 1008 MHz, PLL_DDR = 792 MHz, PLL_PERI(1X) = 600 MHz.
     */
    s->regs[REG_INDEX(REG_PLL_CPU_CTRL)]        = 0xf8002900;
    s->regs[REG_INDEX(REG_PLL_DDR_CTRL)]        = 0xf8004100;
    s->regs[REG_INDEX(REG_PLL_PERI_CTRL)]       = 0xf8216300;
    s->regs[REG_INDEX(REG_PLL_VIDEO0_CTRL)]     = 0x48002301;
    s->regs[REG_INDEX(REG_PLL_VIDEO1_CTRL)]     = 0x48002301;
    s->regs[REG_INDEX(REG_PLL_VE_CTRL)]         = 0x48002301;
    s->regs[REG_INDEX(REG_PLL_AUDIO0_CTRL)]     = 0x48147601;
    s->regs[REG_INDEX(REG_PLL_AUDIO1_CTRL)]     = 0x48142a00;
    s->regs[REG_INDEX(REG_PSI_CLK)]             = 0x03000002;
    s->regs[REG_INDEX(REG_APB0_CLK)]            = 0x03000102;
    s->regs[REG_INDEX(REG_APB1_CLK)]            = 0x00000000;
    s->regs[REG_INDEX(REG_MBUS_CLK)]            = 0x40000000;
    s->regs[REG_INDEX(REG_DRAM_CLK)]            = 0x80000000;
    s->regs[REG_INDEX(REG_RISCV_CLK)]           = 0x05000100;
}

static void allwinner_d1_ccu_init(Object *obj)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    AwD1ClockCtlState *s = AW_D1_CCU(obj);

    /* Memory mapping */
    memory_region_init_io(&s->iomem, OBJECT(s), &allwinner_d1_ccu_ops, s,
                          TYPE_AW_D1_CCU, AW_D1_CCU_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
}

static const VMStateDescription allwinner_d1_ccu_vmstate = {
    .name = "allwinner-d1-ccu",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, AwD1ClockCtlState, AW_D1_CCU_REGS_NUM),
        VMSTATE_END_OF_LIST()
    }
};

static void allwinner_d1_ccu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, allwinner_d1_ccu_reset);
    dc->vmsd = &allwinner_d1_ccu_vmstate;
}

static const TypeInfo allwinner_d1_ccu_info = {
    .name          = TYPE_AW_D1_CCU,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_init = allwinner_d1_ccu_init,
    .instance_size = sizeof(AwD1ClockCtlState),
    .class_init    = allwinner_d1_ccu_class_init,
};

static void allwinner_d1_ccu_register(void)
{
    type_register_static(&allwinner_d1_ccu_info);
}

type_init(allwinner_d1_ccu_register)

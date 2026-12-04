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

/*
 * The boot firmware (U-Boot SPL, boot0) initialises the controller, waits
 * for the PHY to finish its training, and then sizes the DRAM by cycling
 * through address line layouts and looking for mirrors, as described in
 * U-Boot's drivers/ram/sunxi/dram_sun20i_d1.c.
 *
 * Training completes instantly and reports a single rank with full DQ
 * width. For the sizing, the address window behaves like DDR3 chips of the
 * emulated RAM size: the controller splits the address into column, bank
 * (BA0-1), row and BA2 lines as programmed in MC_WORK_MODE0, and the chips
 * ignore the lines they do not have. While the programmed layout differs
 * from the chips' own, accesses go through the remap overlay; once it
 * matches, the window is the RAM itself, mirrored up to the window size,
 * as on hardware.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/misc/allwinner-d1-dramc.h"

/* Register offsets: MCTL_COM at +0x0, MCTL_PHY at +0x1000 */
enum {
    REG_MC_WORK_MODE0   = 0x0000, /* Rank 0 address layout */
    REG_PHY_PIR         = 0x1000, /* PHY Initialization Register */
    REG_PHY_PGSR0       = 0x1010, /* PHY General Status Register 0 */
    REG_PHY_STATR       = 0x1018, /* Status Register */
    REG_PHY_DX0GSR0     = 0x1348, /* Byte lane 0 General Status Register */
    REG_PHY_DX1GSR0     = 0x13c8, /* Byte lane 1 General Status Register */
};

/* Register flags */
enum {
    REG_PHY_PIR_INIT            = (1 << 0),
    REG_PHY_PGSR0_IDONE         = (1 << 0),
    REG_PHY_PGSR0_DQS_GATE_ERR  = (1 << 22),
    REG_PHY_STATR_NORMAL        = (1 << 0),
    REG_PHY_DXGSR0_RANK_MASK    = (3 << 24),
    REG_PHY_DXGSR0_RANK0_ONLY   = (2 << 24),
};

/* MC_WORK_MODE0 fields */
#define MC_WORK_MODE_BANK(v)    ((((v) >> 2) & 0x3) + 2)   /* bank bits */
#define MC_WORK_MODE_ROW(v)     ((((v) >> 4) & 0xf) + 1)   /* row bits */
#define MC_WORK_MODE_PAGE(v)    ((((v) >> 8) & 0xf) + 3)   /* column bits */
#define MC_WORK_MODE_DDR3       ((3 << 16) | (1 << 22))

#define REG_INDEX(offset)    (offset / sizeof(uint32_t))

/*
 * Translate an offset in the DRAM window to an offset in the chips: split
 * it into the lines programmed in MC_WORK_MODE0, drop those the chips do
 * not have, and join them as the chips' own layout does.
 */
static uint64_t allwinner_d1_dramc_translate(const AwD1DramCtlState *s,
                                             hwaddr offset)
{
    const uint32_t mode = s->regs[REG_INDEX(REG_MC_WORK_MODE0)];
    const unsigned col_bits = MC_WORK_MODE_PAGE(mode);
    const unsigned row_bits = MC_WORK_MODE_ROW(mode);
    const unsigned bank_bits = MC_WORK_MODE_BANK(mode);
    uint64_t col, ba01, row, ba2;

    col = extract64(offset, 0, col_bits);
    ba01 = extract64(offset, col_bits, 2);
    row = extract64(offset, col_bits + 2, row_bits);
    ba2 = bank_bits > 2 ? extract64(offset, col_bits + 2 + row_bits, 1) : 0;

    col = extract64(col, 0, s->col_bits);
    row = extract64(row, 0, s->row_bits);
    ba2 = s->bank_bits > 2 ? ba2 : 0;

    return col | ba01 << s->col_bits |
           row << (s->col_bits + 2) |
           ba2 << (s->col_bits + 2 + s->row_bits);
}

static uint64_t allwinner_d1_dramc_remap_read(void *opaque, hwaddr offset,
                                              unsigned size)
{
    AwD1DramCtlState *s = AW_D1_DRAMC(opaque);
    uint64_t addr = allwinner_d1_dramc_translate(s, offset);

    if (addr + size > memory_region_size(s->ram)) {
        return 0;
    }
    return ldn_le_p((uint8_t *)memory_region_get_ram_ptr(s->ram) + addr,
                    size);
}

static void allwinner_d1_dramc_remap_write(void *opaque, hwaddr offset,
                                           uint64_t val, unsigned size)
{
    AwD1DramCtlState *s = AW_D1_DRAMC(opaque);
    uint64_t addr = allwinner_d1_dramc_translate(s, offset);

    if (addr + size > memory_region_size(s->ram)) {
        return;
    }
    stn_le_p((uint8_t *)memory_region_get_ram_ptr(s->ram) + addr, size, val);
    memory_region_set_dirty(s->ram, addr, size);
}

static const MemoryRegionOps allwinner_d1_dramc_remap_ops = {
    .read = allwinner_d1_dramc_remap_read,
    .write = allwinner_d1_dramc_remap_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,
    },
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};

/* Remap through the overlay while the address layout is not the chips' */
static void allwinner_d1_dramc_update_remap(AwD1DramCtlState *s)
{
    const uint32_t mode = s->regs[REG_INDEX(REG_MC_WORK_MODE0)];
    bool native = !s->col_bits ||
                  (MC_WORK_MODE_PAGE(mode) == s->col_bits &&
                   MC_WORK_MODE_ROW(mode) == s->row_bits &&
                   MC_WORK_MODE_BANK(mode) == s->bank_bits);

    memory_region_set_enabled(&s->remap, !native);
}

static uint64_t allwinner_d1_dramc_read(void *opaque, hwaddr offset,
                                        unsigned size)
{
    const AwD1DramCtlState *s = AW_D1_DRAMC(opaque);
    uint32_t val = s->regs[REG_INDEX(offset)];

    switch (offset) {
    case REG_PHY_PGSR0:
        /*
         * Initialization and training are done; the DQS gate error flag
         * tells the DQS probe that rank 1 did not respond.
         */
        return val | REG_PHY_PGSR0_IDONE | REG_PHY_PGSR0_DQS_GATE_ERR;
    case REG_PHY_STATR:
        return val | REG_PHY_STATR_NORMAL;
    case REG_PHY_DX0GSR0:
    case REG_PHY_DX1GSR0:
        /* Both byte lanes trained on rank 0 only: full DQ, single rank */
        return (val & ~REG_PHY_DXGSR0_RANK_MASK) | REG_PHY_DXGSR0_RANK0_ONLY;
    default:
        return val;
    }
}

static void allwinner_d1_dramc_write(void *opaque, hwaddr offset,
                                     uint64_t val, unsigned size)
{
    AwD1DramCtlState *s = AW_D1_DRAMC(opaque);

    switch (offset) {
    case REG_PHY_PIR:
        /* Initialization completes instantly */
        val &= ~REG_PHY_PIR_INIT;
        break;
    default:
        break;
    }

    s->regs[REG_INDEX(offset)] = (uint32_t) val;

    if (offset == REG_MC_WORK_MODE0) {
        allwinner_d1_dramc_update_remap(s);
    }
}

static const MemoryRegionOps allwinner_d1_dramc_ops = {
    .read = allwinner_d1_dramc_read,
    .write = allwinner_d1_dramc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .impl.min_access_size = 4,
};

static void allwinner_d1_dramc_reset(DeviceState *dev)
{
    AwD1DramCtlState *s = AW_D1_DRAMC(dev);

    memset(s->regs, 0, sizeof(s->regs));

    /*
     * Leave the address layout of the chips programmed, as the boot
     * firmware does, so that firmware loaded directly into DRAM (TOC1 or
     * -kernel boot) finds the RAM in place.
     */
    if (s->col_bits) {
        s->regs[REG_INDEX(REG_MC_WORK_MODE0)] = MC_WORK_MODE_DDR3 |
            (s->col_bits - 3) << 8 | (s->row_bits - 1) << 4 |
            (s->bank_bits - 2) << 2;
    }
    allwinner_d1_dramc_update_remap(s);
}

static void allwinner_d1_dramc_realize(DeviceState *dev, Error **errp)
{
    AwD1DramCtlState *s = AW_D1_DRAMC(dev);
    uint64_t ram_size, offset;
    int i, bits;

    if (!s->ram) {
        error_setg(errp, "%s: 'ram' link not set", TYPE_AW_D1_DRAMC);
        return;
    }
    ram_size = memory_region_size(s->ram);

    /*
     * DDR3 chips with 8 banks and up to 64K rows. Only power of two sizes
     * from 64 MiB up can be sized by the boot firmware.
     */
    bits = ctz64(ram_size);
    if (is_power_of_2(ram_size) && ram_size >= 64 * MiB &&
        ram_size <= AW_D1_DRAMC_WINDOW_SIZE) {
        s->bank_bits = 3;
        s->row_bits = MIN(bits - s->bank_bits - 11, 16);
        s->col_bits = bits - s->bank_bits - s->row_bits;
    }

    /* The RAM, then mirrors of it up to the end of the window */
    memory_region_init(&s->window, OBJECT(s), "allwinner-d1.dram-window",
                       AW_D1_DRAMC_WINDOW_SIZE);
    for (i = 0, offset = 0;
         i < AW_D1_DRAMC_MIRRORS_MAX && offset < AW_D1_DRAMC_WINDOW_SIZE;
         i++, offset += ram_size) {
        g_autofree char *name = g_strdup_printf("allwinner-d1.dram-mirror%d",
                                                i);

        memory_region_init_alias(&s->ram_alias[i], OBJECT(s), name, s->ram, 0,
                                 MIN(ram_size,
                                     AW_D1_DRAMC_WINDOW_SIZE - offset));
        memory_region_add_subregion(&s->window, offset, &s->ram_alias[i]);
    }

    memory_region_init_io(&s->remap, OBJECT(s), &allwinner_d1_dramc_remap_ops,
                          s, "allwinner-d1.dram-remap",
                          AW_D1_DRAMC_WINDOW_SIZE);
    memory_region_add_subregion_overlap(&s->window, 0, &s->remap, 1);
    memory_region_set_enabled(&s->remap, false);

    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->window);
}

static void allwinner_d1_dramc_init(Object *obj)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    AwD1DramCtlState *s = AW_D1_DRAMC(obj);

    /* Memory mapping */
    memory_region_init_io(&s->iomem, OBJECT(s), &allwinner_d1_dramc_ops, s,
                          TYPE_AW_D1_DRAMC, AW_D1_DRAMC_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
}

static int allwinner_d1_dramc_post_load(void *opaque, int version_id)
{
    allwinner_d1_dramc_update_remap(AW_D1_DRAMC(opaque));
    return 0;
}

static const Property allwinner_d1_dramc_properties[] = {
    DEFINE_PROP_LINK("ram", AwD1DramCtlState, ram, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static const VMStateDescription allwinner_d1_dramc_vmstate = {
    .name = "allwinner-d1-dramc",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = allwinner_d1_dramc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, AwD1DramCtlState, AW_D1_DRAMC_REGS_NUM),
        VMSTATE_END_OF_LIST()
    }
};

static void allwinner_d1_dramc_class_init(ObjectClass *klass,
                                          const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = allwinner_d1_dramc_realize;
    device_class_set_legacy_reset(dc, allwinner_d1_dramc_reset);
    device_class_set_props(dc, allwinner_d1_dramc_properties);
    dc->vmsd = &allwinner_d1_dramc_vmstate;
}

static const TypeInfo allwinner_d1_dramc_info = {
    .name          = TYPE_AW_D1_DRAMC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_init = allwinner_d1_dramc_init,
    .instance_size = sizeof(AwD1DramCtlState),
    .class_init    = allwinner_d1_dramc_class_init,
};

static void allwinner_d1_dramc_register(void)
{
    type_register_static(&allwinner_d1_dramc_info);
}

type_init(allwinner_d1_dramc_register)

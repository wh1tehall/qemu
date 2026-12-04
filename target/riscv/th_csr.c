/*
 * T-Head-specific CSRs.
 *
 * Copyright (c) 2024 VRULL GmbH
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along with
 * this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "qemu/osdep.h"
#include "cpu.h"
#include "cpu_vendorid.h"

#define CSR_TH_SXSTATUS 0x5c0

/* TH_SXSTATUS bits */
#define TH_SXSTATUS_UCME        BIT(16)
#define TH_SXSTATUS_MAEE        BIT(21)
#define TH_SXSTATUS_THEADISAEE  BIT(22)

static RISCVException smode(CPURISCVState *env, int csrno)
{
    if (riscv_has_ext(env, RVS)) {
        return RISCV_EXCP_NONE;
    }

    return RISCV_EXCP_ILLEGAL_INST;
}

static bool test_thead_mvendorid(RISCVCPU *cpu)
{
    return cpu->cfg.mvendorid == THEAD_VENDOR_ID;
}

static RISCVException read_th_sxstatus(CPURISCVState *env, int csrno,
                                       target_ulong *val)
{
    *val = TH_SXSTATUS_UCME | TH_SXSTATUS_THEADISAEE;
    if (env_archcpu(env)->cfg.ext_xtheadmaee) {
        *val |= TH_SXSTATUS_MAEE;
    }
    return RISCV_EXCP_NONE;
}

/*
 * Vendor CSRs of the XuanTie C9xx cores that firmware (OpenSBI's T-Head
 * PMU and platform code, vendor U-Boot/boot0) programs. QEMU has no
 * caches, cache maintenance engine or vendor PMU interrupt, so these are
 * modelled as plain storage. Each holds (value ^ reset value), so the
 * zeroed slots after CPU reset read back as the reset value.
 */
#define TH_MXSTATUS_PM_M        (3ULL << 30)
#define TH_MXSTATUS_CLINTEE     BIT(17)
#define TH_MXSTATUS_MM          BIT(15)

static const struct {
    int csrno;
    target_ulong reset;
} th_storage_csrs[] = {
    { 0x7c0, TH_MXSTATUS_PM_M | TH_SXSTATUS_THEADISAEE | TH_SXSTATUS_MAEE |
             TH_MXSTATUS_CLINTEE | TH_SXSTATUS_UCME | TH_MXSTATUS_MM },
                 /* mxstatus */
    { 0x7c1 },   /* mhcr */
    { 0x7c2 },   /* mcor */
    { 0x7c3 },   /* mccr2 */
    { 0x7c4 },   /* mcer2 */
    { 0x7c5 },   /* mhint */
    { 0x7c6 },   /* mrmr */
    { 0x7c7 },   /* mrvbr */
    { 0x7c8 },   /* mcer */
    { 0x7c9 },   /* mcounterwen */
    { 0x7ca },   /* mcounterinten */
    { 0x7cb },   /* mcounterof */
    { 0x7cc },   /* mhint2 */
    { 0x7cd },   /* mhint3 */
    { 0x7d1 },   /* usp */
    { 0x7d2 },   /* mcins */
    { 0x7d3 },   /* mcindex */
    { 0x7d4 },   /* mcdata0 */
    { 0x7d5 },   /* mcdata1 */
    { 0x7d6 },   /* meicr */
    { 0x7d7 },   /* meicr2 */
    { 0x7d8 },   /* mbeaddr */
    { 0x7e0 },   /* mraddr */
    { 0x7e1 },   /* mexstatus */
    { 0x7e2 },   /* mnmicause */
    { 0x7e3 },   /* mnmipc */
    { 0x7f0 },   /* mhpmcr */
    { 0x7f1 },   /* mhpmsr */
    { 0x7f2 },   /* mhpmer */
    { 0x7f3 },   /* msmpr */
    { 0x7f4 },   /* mteecfg */
    { 0x5c1 },   /* shcr */
    { 0x5c2 },   /* scer2 */
    { 0x5c3 },   /* scer */
    { 0x5c4 },   /* scounterinten */
    { 0x5c5 },   /* scounterof */
    { 0x5c6 },   /* shint */
    { 0x5c7 },   /* shint2 */
    { 0x5c8 },   /* shpminhibit */
    { 0x5c9 },   /* shpmcr */
    { 0x5ca },   /* shpmsr */
    { 0x5cb },   /* shpmer */
    { 0x5d0 },   /* sbeaddr */
};

QEMU_BUILD_BUG_ON(ARRAY_SIZE(th_storage_csrs) > TH_CSR_SLOTS);

static int th_storage_slot(int csrno)
{
    for (int i = 0; i < ARRAY_SIZE(th_storage_csrs); i++) {
        if (th_storage_csrs[i].csrno == csrno) {
            return i;
        }
    }
    g_assert_not_reached();
}

static RISCVException th_any(CPURISCVState *env, int csrno)
{
    /* Privilege is checked by the generic code from the CSR number */
    return RISCV_EXCP_NONE;
}

static RISCVException read_th_storage(CPURISCVState *env, int csrno,
                                      target_ulong *val)
{
    int i = th_storage_slot(csrno);

    *val = env->th_csrs[i] ^ th_storage_csrs[i].reset;
    return RISCV_EXCP_NONE;
}

static RISCVException write_th_storage(CPURISCVState *env, int csrno,
                                       target_ulong val, uintptr_t ra)
{
    int i = th_storage_slot(csrno);

    env->th_csrs[i] = val ^ th_storage_csrs[i].reset;
    return RISCV_EXCP_NONE;
}

static RISCVException read_th_zero(CPURISCVState *env, int csrno,
                                   target_ulong *val)
{
    *val = 0;
    return RISCV_EXCP_NONE;
}

#define TH_STORAGE_CSR(no, nm)                                      \
    {                                                               \
        .csrno = no,                                                \
        .insertion_test = test_thead_mvendorid,                     \
        .csr_ops = { nm, th_any, read_th_storage, write_th_storage } \
    }

const RISCVCSR th_csr_list[] = {
    {
        .csrno = CSR_TH_SXSTATUS,
        .insertion_test = test_thead_mvendorid,
        .csr_ops = { "th.sxstatus", smode, read_th_sxstatus }
    },
    TH_STORAGE_CSR(0x7c0, "th.mxstatus"),
    TH_STORAGE_CSR(0x7c1, "th.mhcr"),
    TH_STORAGE_CSR(0x7c2, "th.mcor"),
    TH_STORAGE_CSR(0x7c3, "th.mccr2"),
    TH_STORAGE_CSR(0x7c4, "th.mcer2"),
    TH_STORAGE_CSR(0x7c5, "th.mhint"),
    TH_STORAGE_CSR(0x7c6, "th.mrmr"),
    TH_STORAGE_CSR(0x7c7, "th.mrvbr"),
    TH_STORAGE_CSR(0x7c8, "th.mcer"),
    TH_STORAGE_CSR(0x7c9, "th.mcounterwen"),
    TH_STORAGE_CSR(0x7ca, "th.mcounterinten"),
    TH_STORAGE_CSR(0x7cb, "th.mcounterof"),
    TH_STORAGE_CSR(0x7cc, "th.mhint2"),
    TH_STORAGE_CSR(0x7cd, "th.mhint3"),
    TH_STORAGE_CSR(0x7d1, "th.usp"),
    TH_STORAGE_CSR(0x7d2, "th.mcins"),
    TH_STORAGE_CSR(0x7d3, "th.mcindex"),
    TH_STORAGE_CSR(0x7d4, "th.mcdata0"),
    TH_STORAGE_CSR(0x7d5, "th.mcdata1"),
    TH_STORAGE_CSR(0x7d6, "th.meicr"),
    TH_STORAGE_CSR(0x7d7, "th.meicr2"),
    TH_STORAGE_CSR(0x7d8, "th.mbeaddr"),
    TH_STORAGE_CSR(0x7e0, "th.mraddr"),
    TH_STORAGE_CSR(0x7e1, "th.mexstatus"),
    TH_STORAGE_CSR(0x7e2, "th.mnmicause"),
    TH_STORAGE_CSR(0x7e3, "th.mnmipc"),
    TH_STORAGE_CSR(0x7f0, "th.mhpmcr"),
    TH_STORAGE_CSR(0x7f1, "th.mhpmsr"),
    TH_STORAGE_CSR(0x7f2, "th.mhpmer"),
    TH_STORAGE_CSR(0x7f3, "th.msmpr"),
    TH_STORAGE_CSR(0x7f4, "th.mteecfg"),
    TH_STORAGE_CSR(0x5c1, "th.shcr"),
    TH_STORAGE_CSR(0x5c2, "th.scer2"),
    TH_STORAGE_CSR(0x5c3, "th.scer"),
    TH_STORAGE_CSR(0x5c4, "th.scounterinten"),
    TH_STORAGE_CSR(0x5c5, "th.scounterof"),
    TH_STORAGE_CSR(0x5c6, "th.shint"),
    TH_STORAGE_CSR(0x5c7, "th.shint2"),
    TH_STORAGE_CSR(0x5c8, "th.shpminhibit"),
    TH_STORAGE_CSR(0x5c9, "th.shpmcr"),
    TH_STORAGE_CSR(0x5ca, "th.shpmsr"),
    TH_STORAGE_CSR(0x5cb, "th.shpmer"),
    TH_STORAGE_CSR(0x5d0, "th.sbeaddr"),
    {
        .csrno = 0xfc0,
        .insertion_test = test_thead_mvendorid,
        .csr_ops = { "th.mcpuid", th_any, read_th_zero }
    },
    {
        .csrno = 0xfc1,
        .insertion_test = test_thead_mvendorid,
        .csr_ops = { "th.mapbaddr", th_any, read_th_zero }
    },
    { }
};

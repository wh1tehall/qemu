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

/*
 * The CE executes task descriptors written to TDQ when TLR is kicked.
 * Tasks complete synchronously. Supported: AES/DES/3DES in ECB and CBC
 * mode, MD5/SHA-1/SHA-2 hashing and the TRNG/PRNG. Data lengths are in
 * 32-bit words and DMA addresses are plain 32-bit physical addresses.
 *
 * Hash tasks carry the message followed by the MD5/SHA padding computed
 * by the driver, which ends with the message length in bits. The message
 * is recovered from it and hashed in one go, which gives the same digest
 * as running the raw compression function over the padded input.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "crypto/cipher.h"
#include "crypto/hash.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "hw/misc/allwinner-d1-ce.h"

/* CE register offsets */
enum {
    REG_TDQ                     = 0x0000,   /* Task descriptor address */
    REG_ICR                     = 0x0008,   /* Interrupt control */
    REG_ISR                     = 0x000c,   /* Interrupt status */
    REG_TLR                     = 0x0010,   /* Task load */
    REG_ESR                     = 0x0018,   /* Error status */
};

/* CE register flags */
enum {
    REG_TLR_START               = (1 << 0),
};

/* Task descriptor fields */
#define CE_NUM_FLOWS            4
#define CE_FLOW_MASK            (CE_NUM_FLOWS - 1)
#define CE_FLOW_BITS            ((1 << CE_NUM_FLOWS) - 1)
#define CE_MAX_SG               8
#define CE_COMMON_ALG_MASK      0x7f
#define CE_COMMON_DECRYPT       (1 << 8)
#define CE_SYM_KEYSIZE_MASK     0x3
#define CE_SYM_CBC              (1 << 8)

/* Algorithms (t_common_ctl) */
enum {
    CE_ALG_AES                  = 0,
    CE_ALG_DES                  = 1,
    CE_ALG_3DES                 = 2,
    CE_ALG_MD5                  = 16,
    CE_ALG_SHA1                 = 17,
    CE_ALG_SHA224               = 18,
    CE_ALG_SHA256               = 19,
    CE_ALG_SHA384               = 20,
    CE_ALG_SHA512               = 21,
    CE_ALG_TRNG                 = 48,
    CE_ALG_PRNG                 = 49,
};

/* Error status bits, one nibble per flow */
enum {
    CE_ERR_ALGO_NOTSUP          = (1 << 0),
    CE_ERR_DATALEN              = (1 << 1),
    CE_ERR_ADDR_INVALID         = (1 << 5),
};
#define CE_ERR_FLOW_SHIFT(flow)  ((flow) * 4)
#define CE_ERR_FLOW_MASK         0xf

/* Task descriptor, as laid out in memory (little endian) */
typedef struct AwD1CeSg {
    uint32_t addr;
    uint32_t len;   /* in words */
} AwD1CeSg;

typedef struct AwD1CeTask {
    uint32_t t_id;
    uint32_t t_common_ctl;
    uint32_t t_sym_ctl;
    uint32_t t_asym_ctl;
    uint32_t t_key;
    uint32_t t_iv;
    uint32_t t_ctr;
    uint32_t t_dlen;  /* in words */
    AwD1CeSg t_src[CE_MAX_SG];
    AwD1CeSg t_dst[CE_MAX_SG];
    uint32_t next;
    uint32_t reserved[3];
} AwD1CeTask;

#define REG_INDEX(offset)    (offset / sizeof(uint32_t))

static void allwinner_d1_ce_update_irq(AwD1CeState *s)
{
    qemu_set_irq(s->irq, s->regs[REG_INDEX(REG_ISR)] &
                         s->regs[REG_INDEX(REG_ICR)] & CE_FLOW_BITS);
}

static bool allwinner_d1_ce_dma(AwD1CeState *s, uint32_t addr, void *buf,
                                size_t len, DMADirection dir)
{
    return dma_memory_rw(&s->dma_as, addr, buf, len, dir,
                         MEMTXATTRS_UNSPECIFIED) == MEMTX_OK;
}

/* Read up to @len bytes from a scatter list, returns bytes read or -1 */
static ssize_t allwinner_d1_ce_sg_read(AwD1CeState *s, const AwD1CeSg *sg,
                                       uint8_t *buf, size_t len)
{
    size_t done = 0;

    for (int i = 0; i < CE_MAX_SG && done < len; i++) {
        size_t todo = MIN((size_t)le32_to_cpu(sg[i].len) * 4, len - done);

        if (todo && !allwinner_d1_ce_dma(s, le32_to_cpu(sg[i].addr),
                                         buf + done, todo,
                                         DMA_DIRECTION_TO_DEVICE)) {
            return -1;
        }
        done += todo;
    }
    return done;
}

/* Write @len bytes to a scatter list, returns false on a bus error */
static bool allwinner_d1_ce_sg_write(AwD1CeState *s, const AwD1CeSg *sg,
                                     const uint8_t *buf, size_t len)
{
    size_t done = 0;

    for (int i = 0; i < CE_MAX_SG && done < len; i++) {
        size_t todo = MIN((size_t)le32_to_cpu(sg[i].len) * 4, len - done);

        if (todo && !allwinner_d1_ce_dma(s, le32_to_cpu(sg[i].addr),
                                         (void *)(buf + done), todo,
                                         DMA_DIRECTION_FROM_DEVICE)) {
            return false;
        }
        done += todo;
    }
    return true;
}

static uint32_t allwinner_d1_ce_rng(AwD1CeState *s, const AwD1CeTask *t,
                                    size_t len)
{
    g_autofree uint8_t *buf = g_malloc(len);

    qemu_guest_getrandom_nofail(buf, len);
    return allwinner_d1_ce_sg_write(s, t->t_dst, buf, len) ?
           0 : CE_ERR_ADDR_INVALID;
}

static uint32_t allwinner_d1_ce_cipher(AwD1CeState *s, const AwD1CeTask *t,
                                       uint32_t alg, size_t len)
{
    static const QCryptoCipherAlgo aes_algo[] = {
        QCRYPTO_CIPHER_ALGO_AES_128,
        QCRYPTO_CIPHER_ALGO_AES_192,
        QCRYPTO_CIPHER_ALGO_AES_256,
    };
    uint32_t common = le32_to_cpu(t->t_common_ctl);
    uint32_t sym = le32_to_cpu(t->t_sym_ctl);
    bool cbc = sym & CE_SYM_CBC;
    g_autoptr(QCryptoCipher) cipher = NULL;
    g_autofree uint8_t *src = NULL;
    g_autofree uint8_t *dst = NULL;
    QCryptoCipherAlgo algo;
    uint8_t key[32], iv[16];
    size_t nkey, blocksize;
    int ret;

    switch (alg) {
    case CE_ALG_AES:
        if ((sym & CE_SYM_KEYSIZE_MASK) >= ARRAY_SIZE(aes_algo)) {
            return CE_ERR_ALGO_NOTSUP;
        }
        algo = aes_algo[sym & CE_SYM_KEYSIZE_MASK];
        nkey = 16 + 8 * (sym & CE_SYM_KEYSIZE_MASK);
        blocksize = 16;
        break;
    case CE_ALG_DES:
        algo = QCRYPTO_CIPHER_ALGO_DES;
        nkey = 8;
        blocksize = 8;
        break;
    default:
        algo = QCRYPTO_CIPHER_ALGO_3DES;
        nkey = 24;
        blocksize = 8;
        break;
    }

    if (len % blocksize) {
        return CE_ERR_DATALEN;
    }
    if (!allwinner_d1_ce_dma(s, le32_to_cpu(t->t_key), key, nkey,
                             DMA_DIRECTION_TO_DEVICE) ||
        (cbc && !allwinner_d1_ce_dma(s, le32_to_cpu(t->t_iv), iv, blocksize,
                                     DMA_DIRECTION_TO_DEVICE))) {
        return CE_ERR_ADDR_INVALID;
    }

    cipher = qcrypto_cipher_new(algo, cbc ? QCRYPTO_CIPHER_MODE_CBC :
                                            QCRYPTO_CIPHER_MODE_ECB,
                                key, nkey, NULL);
    if (!cipher || (cbc && qcrypto_cipher_setiv(cipher, iv, blocksize,
                                                NULL) < 0)) {
        return CE_ERR_ALGO_NOTSUP;
    }

    src = g_malloc(len);
    dst = g_malloc(len);
    if (allwinner_d1_ce_sg_read(s, t->t_src, src, len) != len) {
        return CE_ERR_ADDR_INVALID;
    }
    if (common & CE_COMMON_DECRYPT) {
        ret = qcrypto_cipher_decrypt(cipher, src, dst, len, NULL);
    } else {
        ret = qcrypto_cipher_encrypt(cipher, src, dst, len, NULL);
    }
    if (ret < 0) {
        return CE_ERR_ALGO_NOTSUP;
    }
    return allwinner_d1_ce_sg_write(s, t->t_dst, dst, len) ?
           0 : CE_ERR_ADDR_INVALID;
}

static uint32_t allwinner_d1_ce_hash(AwD1CeState *s, const AwD1CeTask *t,
                                     uint32_t alg, size_t len)
{
    static const QCryptoHashAlgo hash_algo[] = {
        [CE_ALG_MD5 - CE_ALG_MD5]       = QCRYPTO_HASH_ALGO_MD5,
        [CE_ALG_SHA1 - CE_ALG_MD5]      = QCRYPTO_HASH_ALGO_SHA1,
        [CE_ALG_SHA224 - CE_ALG_MD5]    = QCRYPTO_HASH_ALGO_SHA224,
        [CE_ALG_SHA256 - CE_ALG_MD5]    = QCRYPTO_HASH_ALGO_SHA256,
        [CE_ALG_SHA384 - CE_ALG_MD5]    = QCRYPTO_HASH_ALGO_SHA384,
        [CE_ALG_SHA512 - CE_ALG_MD5]    = QCRYPTO_HASH_ALGO_SHA512,
    };
    g_autofree uint8_t *src = NULL;
    g_autofree uint8_t *digest = NULL;
    uint8_t out[64] = { 0 };
    size_t digest_len;
    uint64_t bits;

    if (len < 8) {
        return CE_ERR_DATALEN;
    }
    src = g_malloc(len);
    if (allwinner_d1_ce_sg_read(s, t->t_src, src, len) != len) {
        return CE_ERR_ADDR_INVALID;
    }

    /* The padded input ends with the message length in bits */
    bits = alg == CE_ALG_MD5 ? ldq_le_p(src + len - 8) :
                               ldq_be_p(src + len - 8);
    if (bits % 8 || bits / 8 > len - 8) {
        return CE_ERR_DATALEN;
    }

    if (qcrypto_hash_bytes(hash_algo[alg - CE_ALG_MD5], (const char *)src,
                           bits / 8, &digest, &digest_len, NULL) < 0) {
        return CE_ERR_ALGO_NOTSUP;
    }

    /* SHA-224/384 results are returned in a SHA-256/512 sized buffer */
    memcpy(out, digest, MIN(digest_len, sizeof(out)));
    return allwinner_d1_ce_sg_write(s, t->t_dst, out,
                                    MIN((size_t)le32_to_cpu(t->t_dst[0].len) * 4,
                                        sizeof(out))) ?
           0 : CE_ERR_ADDR_INVALID;
}

static void allwinner_d1_ce_run_task(AwD1CeState *s)
{
    AwD1CeTask t;
    uint32_t alg, err, flow;
    size_t len;

    if (!allwinner_d1_ce_dma(s, s->regs[REG_INDEX(REG_TDQ)], &t, sizeof(t),
                             DMA_DIRECTION_TO_DEVICE)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: cannot read task at 0x%08x\n",
                      __func__, s->regs[REG_INDEX(REG_TDQ)]);
        return;
    }

    flow = le32_to_cpu(t.t_id) & CE_FLOW_MASK;
    alg = le32_to_cpu(t.t_common_ctl) & CE_COMMON_ALG_MASK;
    len = (size_t)le32_to_cpu(t.t_dlen) * 4;

    switch (alg) {
    case CE_ALG_AES:
    case CE_ALG_DES:
    case CE_ALG_3DES:
        err = allwinner_d1_ce_cipher(s, &t, alg, len);
        break;
    case CE_ALG_MD5 ... CE_ALG_SHA512:
        err = allwinner_d1_ce_hash(s, &t, alg, len);
        break;
    case CE_ALG_TRNG:
    case CE_ALG_PRNG:
        err = allwinner_d1_ce_rng(s, &t, len);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: unsupported algorithm %u\n",
                      __func__, alg);
        err = CE_ERR_ALGO_NOTSUP;
        break;
    }

    s->regs[REG_INDEX(REG_ESR)] &= ~(CE_ERR_FLOW_MASK <<
                                     CE_ERR_FLOW_SHIFT(flow));
    s->regs[REG_INDEX(REG_ESR)] |= (err & CE_ERR_FLOW_MASK) <<
                                   CE_ERR_FLOW_SHIFT(flow);
    s->regs[REG_INDEX(REG_ISR)] |= 1 << flow;
    allwinner_d1_ce_update_irq(s);
}

static uint64_t allwinner_d1_ce_read(void *opaque, hwaddr offset,
                                     unsigned size)
{
    AwD1CeState *s = AW_D1_CE(opaque);

    return s->regs[REG_INDEX(offset)];
}

static void allwinner_d1_ce_write(void *opaque, hwaddr offset,
                                  uint64_t val, unsigned size)
{
    AwD1CeState *s = AW_D1_CE(opaque);

    switch (offset) {
    case REG_ISR:
        /* Write 1 to clear */
        s->regs[REG_INDEX(REG_ISR)] &= ~val;
        allwinner_d1_ce_update_irq(s);
        return;
    case REG_ESR:
        return;
    case REG_TLR:
        if (val & REG_TLR_START) {
            allwinner_d1_ce_run_task(s);
        }
        return;
    default:
        break;
    }

    s->regs[REG_INDEX(offset)] = val;

    if (offset == REG_ICR) {
        allwinner_d1_ce_update_irq(s);
    }
}

static const MemoryRegionOps allwinner_d1_ce_ops = {
    .read = allwinner_d1_ce_read,
    .write = allwinner_d1_ce_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .impl.min_access_size = 4,
};

static void allwinner_d1_ce_reset(DeviceState *dev)
{
    AwD1CeState *s = AW_D1_CE(dev);

    memset(s->regs, 0, sizeof(s->regs));
    qemu_irq_lower(s->irq);
}

static void allwinner_d1_ce_realize(DeviceState *dev, Error **errp)
{
    AwD1CeState *s = AW_D1_CE(dev);

    if (!s->dma_mr) {
        error_setg(errp, TYPE_AW_D1_CE " 'dma-memory' link not set");
        return;
    }
    address_space_init(&s->dma_as, s->dma_mr, "ce-dma");
}

static void allwinner_d1_ce_init(Object *obj)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    AwD1CeState *s = AW_D1_CE(obj);

    memory_region_init_io(&s->iomem, obj, &allwinner_d1_ce_ops, s,
                          TYPE_AW_D1_CE, AW_D1_CE_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const VMStateDescription allwinner_d1_ce_vmstate = {
    .name = "allwinner-d1-ce",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, AwD1CeState,
                             AW_D1_CE_IOSIZE / sizeof(uint32_t)),
        VMSTATE_END_OF_LIST()
    }
};

static const Property allwinner_d1_ce_properties[] = {
    DEFINE_PROP_LINK("dma-memory", AwD1CeState, dma_mr,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static void allwinner_d1_ce_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, allwinner_d1_ce_reset);
    dc->realize = allwinner_d1_ce_realize;
    dc->vmsd = &allwinner_d1_ce_vmstate;
    device_class_set_props(dc, allwinner_d1_ce_properties);
}

static const TypeInfo allwinner_d1_ce_info = {
    .name          = TYPE_AW_D1_CE,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_init = allwinner_d1_ce_init,
    .instance_size = sizeof(AwD1CeState),
    .class_init    = allwinner_d1_ce_class_init,
};

static void allwinner_d1_ce_register(void)
{
    type_register_static(&allwinner_d1_ce_info);
}

type_init(allwinner_d1_ce_register)

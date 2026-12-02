/*
 * fira_sts.cpp  --  FiRa static STS key schedule (see fira_sts.h for the source and what is still
 * assumed), DW3000 key / IV programming, and AES-CCM* payload decryption.
 */

#include "fira_sts.h"

#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "mbedtls/aes.h"
#include "mbedtls/ccm.h"
#include "mbedtls/cipher.h"
#include "mbedtls/cmac.h"

#include "dw3000_port.h"

/* CONFIG_ID_1 session values that enter the config digest (FiraParams constants,
 * FiraOpenSessionParams builder defaults; channel / code are enforced by the OOB validation). */
#define CFG_RRU_DS_TWR_DEFERRED   2u     /* FiraParams.java:144 */
#define CFG_STS_STATIC            0u     /* FiraParams.java:237 */
#define CFG_MULTI_NODE_UNICAST    0u     /* FiraParams.java:157 */
#define CFG_CHANNEL               9u
#define CFG_SLOT_US               2000u  /* 2400 RSTU */
#define CFG_FCS_CRC16             0u     /* FiraParams.java:224 */
#define CFG_RFRAME_SP3            3u     /* FiraParams.java:113 */
#define CFG_PREAMBLE_CODE         10u
#define CFG_SFD_ID_2              2u     /* FiraParams.java:278 */
#define CFG_PSDU_6M81             0u     /* FiraParams.java:199 */
#define CFG_PREAMBLE_T64          1u     /* FiraParams.java:188 */

#define CCM_MIC_LEN               8u
#define SECLEVEL_ENC_MIC64        6u

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static uint32_t le32(const uint8_t *p)
{
    return ((uint32_t)p[3] << 24) | ((uint32_t)p[2] << 16) | ((uint32_t)p[1] << 8) | (uint32_t)p[0];
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static bool cmac(const uint8_t key[16], const uint8_t *in, size_t len, uint8_t out[16])
{
    const mbedtls_cipher_info_t *info = mbedtls_cipher_info_from_type(MBEDTLS_CIPHER_AES_128_ECB);
    return info != NULL && mbedtls_cipher_cmac(info, key, 128, in, len, out) == 0;
}

/* NIST SP 800-108 counter mode, one block: BE32(1) || label(8) || context(16) || BE32(128). */
static bool kdf(const uint8_t key[16], const char *label, const uint8_t ctx[16], uint8_t out[16])
{
    uint8_t d[32];
    put_be32(d, 1u);
    memcpy(&d[4], label, 8);
    memcpy(&d[12], ctx, 16);
    put_be32(&d[28], 128u);
    return cmac(key, d, sizeof(d), out);
}

typedef struct {
    uint8_t digest[16], dpk[16], auth_iv[16], auth_key[16], payl_key[16];
    uint32_t sts_index_init;
} keys_t;

static bool derive_keys(const uint8_t cfg[17], keys_t *k)
{
    static const uint8_t zero[16] = { 0 };
    static const uint8_t session_key[16] = { 'S','t','a','t','i','c','T','S','S','t','a','t','i','c','T','S' };
    uint8_t tmp[16], ctx[16];
    bool ok = cmac(zero, cfg, 17, k->digest);
    ok = ok && kdf(session_key, "DataPrtK", k->digest, k->dpk);
    ok = ok && kdf(k->dpk, "StsIndIn", k->digest, tmp);
    k->sts_index_init = be32(&tmp[12]) & 0x7FFFFFFFu;
    memcpy(ctx, &k->digest[4], 12);
    put_be32(&ctx[12], 0u);                     /* crypto STS index: 0 for static STS */
    ok = ok && kdf(k->dpk, "DerAuthI", ctx, k->auth_iv);
    ok = ok && kdf(k->dpk, "DerAuthK", ctx, k->auth_key);
    ok = ok && kdf(k->dpk, "DerPaylK", ctx, k->payl_key);
    return ok;
}

static void build_cfg(uint32_t session_id, uint8_t cfg[17])
{
    cfg[0]  = CFG_RRU_DS_TWR_DEFERRED;
    cfg[1]  = CFG_STS_STATIC;
    cfg[2]  = CFG_MULTI_NODE_UNICAST;
    cfg[3]  = CFG_CHANNEL;
    cfg[4]  = (uint8_t)(CFG_SLOT_US >> 8);
    cfg[5]  = (uint8_t)CFG_SLOT_US;
    cfg[6]  = CFG_FCS_CRC16;
    cfg[7]  = CFG_RFRAME_SP3;
    cfg[8]  = CFG_PREAMBLE_CODE;
    cfg[9]  = CFG_SFD_ID_2;
    cfg[10] = CFG_PSDU_6M81;
    cfg[11] = CFG_PREAMBLE_T64;
    cfg[12] = 3u;                               /* constant */
    put_be32(&cfg[13], session_id);
}

esp_err_t fira_sts_derive(fira_sts_ctx_t *ctx, uint32_t session_id, const uint8_t vendor_id[2],
                          const uint8_t static_sts_iv[6], uint8_t slots_per_rr,
                          const fira_sts_variant_t *v)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->slots_per_rr = slots_per_rr;
    if (v != NULL) {
        ctx->var = *v;
    }

    uint8_t cfg[17];
    keys_t k;
    build_cfg(session_id, cfg);
    if (!derive_keys(cfg, &k)) {
        return ESP_FAIL;
    }
    memcpy(ctx->config_digest, k.digest, 16);
    memcpy(ctx->sts_key, k.auth_key, 16);
    memcpy(ctx->payload_key, k.payl_key, 16);
    ctx->v_counter = be32(&k.auth_iv[12]) & 0x7FFFFFFFu;
    ctx->sts_index_init = k.sts_index_init;

    fira_sts_set_variant(ctx, vendor_id, static_sts_iv, &ctx->var);
    ctx->ok = true;
    return ESP_OK;
}

void fira_sts_set_variant(fira_sts_ctx_t *ctx, const uint8_t vendor_id[2],
                          const uint8_t static_sts_iv[6], const fira_sts_variant_t *v)
{
    ctx->var = *v;
    /* vUpper64 hypothesis */
    const uint8_t vp = ctx->var.vup;
    const bool raw = (vp == FIRA_VUP_RAW || vp == FIRA_VUP_RAW_REV || vp == FIRA_VUP_IV_RAW ||
                      vp == FIRA_VUP_RAW_IVREV);
    uint8_t vend[2], ivb[6];
    vend[0] = raw ? vendor_id[0] : vendor_id[1];     /* UCI order = reversed (FiraEncoder) */
    vend[1] = raw ? vendor_id[1] : vendor_id[0];
    const bool ivrev = (vp == FIRA_VUP_UCI_IVREV || vp == FIRA_VUP_RAW_IVREV);
    for (int i = 0; i < 6; i++) {
        ivb[i] = ivrev ? static_sts_iv[5 - i] : static_sts_iv[i];
    }
    uint8_t u[8];
    if (vp == FIRA_VUP_IV_UCI || vp == FIRA_VUP_IV_RAW) {
        memcpy(&u[0], ivb, 6);
        memcpy(&u[6], vend, 2);
    } else {
        memcpy(&u[0], vend, 2);
        memcpy(&u[2], ivb, 6);
    }
    const bool rev = (vp == FIRA_VUP_UCI_REV || vp == FIRA_VUP_RAW_REV);
    for (int i = 0; i < 8; i++) {
        ctx->vupper64[i] = rev ? u[7 - i] : u[i];
    }
}

void fira_sts_variant_str(const fira_sts_variant_t *v, char *buf, size_t len)
{
    static const char *const vups[] = { "0708+IV", "0807+IV", "rev(0708+IV)", "rev(0807+IV)",
                                        "IV+0708", "IV+0807", "0708+revIV", "0807+revIV" };
    static const char *const keyws[] = { "normal", "reversed", "normal+bswap", "reversed+bswap" };
    static const char *const vm[] = { "vU|X|C", "vU|0|C+X", "vU|0|X", "0|vU|X", "vU|0|C", "vU|0|C^X",
                                      "vU|C^X|0", "vU|C^X|1", "vU|C|0", "vU|C|1", "vU|X|0", "vU|X|1" };
    static const char *const vs[] = { "N+rel", "N+entry", "entry", "rel" };
    snprintf(buf, len, "V=%s X=%s vU64=%s key=%s iv=%s", vm[v->vmode % FIRA_V_COUNT],
             v->vmode == FIRA_V_CONST ? "-" : vs[v->vsrc % FIRA_VAL_COUNT],
             vups[v->vup % FIRA_VUP_COUNT], keyws[v->keyw % FIRA_KEYW_COUNT],
             v->ivw == FIRA_IVW_BSWAP ? "bswap" : v->ivw == FIRA_IVW_REVERSED ? "reversed"
             : v->ivw == FIRA_IVW_WORDREV ? "wordrev" : "normal");
}

static bool check(const char *name, const uint8_t *got, const uint8_t *exp, size_t n)
{
    const bool ok = memcmp(got, exp, n) == 0;
    if (!ok) {
        printf("  FiRa selftest %s MISMATCH\n", name);
    }
    return ok;
}

bool fira_sts_selftest(void)
{
    /* FiRa 1.3.0 static STS vectors as carried in Qorvo mac/fira_crypto.c (session 0x01234567). */
    static const uint8_t cfg[17] = { 0x02, 0x00, 0x00, 0x09, 0x07, 0xD0, 0x00, 0x03, 0x0A,
                                     0x02, 0x00, 0x01, 0x03, 0x01, 0x23, 0x45, 0x67 };
    static const uint8_t digest[16] = { 0xa0, 0x43, 0x90, 0xcf, 0x8a, 0x33, 0xf6, 0xeb,
                                        0x7e, 0x2f, 0xc3, 0x78, 0x87, 0xb6, 0xb2, 0xa3 };
    static const uint8_t dpk[16] = { 0xf3, 0x21, 0x6c, 0x87, 0xd0, 0xc6, 0x93, 0x2e,
                                     0x39, 0x57, 0xb4, 0x81, 0xfa, 0xb8, 0xb2, 0x09 };
    static const uint8_t auth_iv[16] = { 0x8b, 0x54, 0x37, 0x6e, 0x7c, 0xd7, 0xa5, 0xd6,
                                         0x6b, 0xd1, 0x20, 0x00, 0x97, 0x27, 0x41, 0x19 };
    static const uint8_t auth_key[16] = { 0xdd, 0x98, 0x97, 0xf2, 0xb8, 0x5c, 0x9d, 0xc8,
                                          0xa7, 0xde, 0xc0, 0x1c, 0xca, 0x5b, 0x61, 0xdb };
    static const uint8_t payl_key[16] = { 0xa5, 0x5f, 0xab, 0x83, 0xb6, 0x20, 0xf9, 0xf6,
                                          0xa4, 0x7c, 0xdb, 0x72, 0x91, 0x7c, 0x73, 0x8a };
    uint8_t mine[17];
    build_cfg(0x01234567u, mine);
    keys_t k;
    bool ok = check("config bytes", mine, cfg, 17);
    ok = derive_keys(cfg, &k) && ok;
    ok = check("configDigest", k.digest, digest, 16) && ok;
    ok = check("dataProtectionKey", k.dpk, dpk, 16) && ok;
    ok = check("derivedAuthIv", k.auth_iv, auth_iv, 16) && ok;
    ok = check("derivedAuthKey", k.auth_key, auth_key, 16) && ok;
    ok = check("derivedPayloadKey", k.payl_key, payl_key, 16) && ok;
    if (k.sts_index_init != 0x0B9BBE78u) {
        printf("  FiRa selftest stsIndexInit 0x%08" PRIX32 " MISMATCH\n", k.sts_index_init);
        ok = false;
    }
    printf("FiRa static-STS KDF selftest (FiRa 1.3.0 vectors): %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

static dwt_sts_cp_key_t s_last_key;
static dwt_sts_cp_iv_t  s_last_iv;

void fira_sts_last_written(dwt_sts_cp_key_t *key, dwt_sts_cp_iv_t *iv)
{
    if (key) {
        *key = s_last_key;
    }
    if (iv) {
        *iv = s_last_iv;
    }
}

esp_err_t fira_sts_program_key(const fira_sts_ctx_t *ctx)
{
    const uint8_t *k = ctx->sts_key;
    dwt_sts_cp_key_t key;                   /* driver takes a non-const pointer */
    const uint8_t kw = ctx->var.keyw;
    if (kw == FIRA_KEYW_REVERSED || kw == FIRA_KEYW_REVERSED_BSWAP) {
        key.key0 = le32(&k[0]);
        key.key1 = le32(&k[4]);
        key.key2 = le32(&k[8]);
        key.key3 = le32(&k[12]);
    } else {
        key.key3 = be32(&k[0]);
        key.key2 = be32(&k[4]);
        key.key1 = be32(&k[8]);
        key.key0 = be32(&k[12]);
    }
    if (kw == FIRA_KEYW_NORMAL_BSWAP || kw == FIRA_KEYW_REVERSED_BSWAP) {
        key.key0 = __builtin_bswap32(key.key0);
        key.key1 = __builtin_bswap32(key.key1);
        key.key2 = __builtin_bswap32(key.key2);
        key.key3 = __builtin_bswap32(key.key3);
    }
    s_last_key = key;
    dwt_configurestskey(&key);
    return dw3000_port_take_spi_error();
}

uint32_t fira_sts_index(const fira_sts_ctx_t *ctx, uint16_t block_index, uint8_t slot_index)
{
    return ctx->sts_index_init + (uint32_t)block_index * (uint32_t)ctx->slots_per_rr + (uint32_t)slot_index;
}

esp_err_t fira_sts_load_iv(const fira_sts_ctx_t *ctx, uint32_t val)
{
    const uint32_t vu_hi = be32(&ctx->vupper64[0]);
    const uint32_t vu_lo = be32(&ctx->vupper64[4]);
    dwt_sts_cp_iv_t iv;
    iv.iv3 = vu_hi;
    iv.iv2 = vu_lo;
    iv.iv1 = 0u;
    iv.iv0 = ctx->v_counter;                /* iv0 is the counter the DW3000 increments */
    switch (ctx->var.vmode) {
    case FIRA_V_ADD:   iv.iv0 = ctx->v_counter + val; break;
    case FIRA_V_LOW:   iv.iv0 = val; break;
    case FIRA_V_USER:  iv.iv3 = 0u; iv.iv2 = vu_hi; iv.iv1 = vu_lo; iv.iv0 = val; break;
    case FIRA_V_CONST: break;
    case FIRA_V_XOR:   iv.iv0 = ctx->v_counter ^ val; break;
    case FIRA_V_I1_CX_0: iv.iv1 = ctx->v_counter ^ val; iv.iv0 = 0u; break;
    case FIRA_V_I1_CX_1: iv.iv1 = ctx->v_counter ^ val; iv.iv0 = 1u; break;
    case FIRA_V_I1_C_0:  iv.iv1 = ctx->v_counter;       iv.iv0 = 0u; break;
    case FIRA_V_I1_C_1:  iv.iv1 = ctx->v_counter;       iv.iv0 = 1u; break;
    case FIRA_V_I1_X_0:  iv.iv1 = val;                  iv.iv0 = 0u; break;
    case FIRA_V_I1_X_1:  iv.iv1 = val;                  iv.iv0 = 1u; break;
    case FIRA_V_MID:
    default:           iv.iv1 = val; break;
    }
    if (ctx->var.ivw == FIRA_IVW_BSWAP || ctx->var.ivw == FIRA_IVW_REVERSED) {
        iv.iv0 = __builtin_bswap32(iv.iv0);
        iv.iv1 = __builtin_bswap32(iv.iv1);
        iv.iv2 = __builtin_bswap32(iv.iv2);
        iv.iv3 = __builtin_bswap32(iv.iv3);
    }
    if (ctx->var.ivw == FIRA_IVW_REVERSED || ctx->var.ivw == FIRA_IVW_WORDREV) {
        const dwt_sts_cp_iv_t t = iv;
        iv.iv0 = t.iv3;
        iv.iv1 = t.iv2;
        iv.iv2 = t.iv1;
        iv.iv3 = t.iv0;
    }
    s_last_iv = iv;
    dwt_configurestsiv(&iv);
    dwt_configurestsloadiv();
    return dw3000_port_take_spi_error();
}

static void make_nonce(uint16_t src, uint32_t ctr, uint8_t n[13])
{
    memset(n, 0, 13);
    n[6] = (uint8_t)(src >> 8);
    n[7] = (uint8_t)src;
    /* n[8..11] = BE32(crypto STS index). Static STS: the slot index of the frame (Qorvo
     * fira_sts_encrypt_frame -> fira_sts_get_crypto_sts_index). RCM = slot 0; verified on the
     * phone's MRM in slot 4 (step 16). */
    n[8] = (uint8_t)(ctr >> 24);
    n[9] = (uint8_t)(ctr >> 16);
    n[10] = (uint8_t)(ctr >> 8);
    n[11] = (uint8_t)ctr;
    n[12] = SECLEVEL_ENC_MIC64;
}

bool fira_sts_decrypt(const fira_sts_ctx_t *ctx, uint16_t src_addr, uint32_t slot, const uint8_t *frame,
                      uint16_t hdr_len, uint16_t len, uint8_t *out)
{
    if (len < hdr_len + CCM_MIC_LEN) {
        return false;
    }
    const size_t plen = (size_t)(len - hdr_len - CCM_MIC_LEN);
    uint8_t nonce[13];
    make_nonce(src_addr, slot, nonce);
    mbedtls_ccm_context ccm;
    mbedtls_ccm_init(&ccm);
    bool ok = mbedtls_ccm_setkey(&ccm, MBEDTLS_CIPHER_ID_AES, ctx->payload_key, 128) == 0;
    ok = ok && mbedtls_ccm_star_auth_decrypt(&ccm, plen, nonce, sizeof(nonce), frame, hdr_len,
                                             frame + hdr_len, out, frame + hdr_len + plen,
                                             CCM_MIC_LEN) == 0;
    mbedtls_ccm_free(&ccm);
    return ok;
}

bool fira_sts_encrypt(const fira_sts_ctx_t *ctx, uint16_t src_addr, uint32_t slot, uint8_t *frame,
                      uint16_t hdr_len, uint16_t plen)
{
    uint8_t nonce[13];
    make_nonce(src_addr, slot, nonce);
    mbedtls_ccm_context ccm;
    mbedtls_ccm_init(&ccm);
    bool ok = mbedtls_ccm_setkey(&ccm, MBEDTLS_CIPHER_ID_AES, ctx->payload_key, 128) == 0;
    ok = ok && mbedtls_ccm_star_encrypt_and_tag(&ccm, plen, nonce, sizeof(nonce), frame, hdr_len,
                                                frame + hdr_len, frame + hdr_len,
                                                frame + hdr_len + plen, CCM_MIC_LEN) == 0;
    mbedtls_ccm_free(&ccm);
    return ok;
}

bool fira_sts_find_src(const fira_sts_ctx_t *ctx, const uint8_t *frame, uint16_t hdr_len,
                       uint16_t len, uint16_t hint, uint16_t *src_out)
{
    static uint8_t plain[128];
    if (len < hdr_len + CCM_MIC_LEN + 5u || len - hdr_len > sizeof(plain) + CCM_MIC_LEN) {
        return false;
    }
    const uint16_t hints[2] = { hint, (uint16_t)((hint << 8) | (hint >> 8)) };
    for (int i = 0; i < 2; i++) {
        if (fira_sts_decrypt(ctx, hints[i], 0u, frame, hdr_len, len, plain)) {
            *src_out = hints[i];
            return true;
        }
    }
    /* Brute force on the first CTR block: payload IE header (2 B) then OUI FF 18 5A. */
    mbedtls_aes_context aes;
    mbedtls_aes_init(&aes);
    bool found = false;
    if (mbedtls_aes_setkey_enc(&aes, ctx->payload_key, 128) == 0) {
        uint8_t a[16], ks[16];
        for (uint32_t s = 0; s <= 0xFFFFu && !found; s++) {
            a[0] = 0x01;                        /* CCM flags: L = 2 */
            make_nonce((uint16_t)s, 0u, &a[1]);
            a[14] = 0x00;
            a[15] = 0x01;                       /* counter 1 = first payload block */
            if (mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, a, ks) != 0) {
                break;
            }
            const uint8_t *c = frame + hdr_len;
            if ((uint8_t)(c[2] ^ ks[2]) == 0xFF && (uint8_t)(c[3] ^ ks[3]) == 0x18 &&
                (uint8_t)(c[4] ^ ks[4]) == 0x5A &&
                fira_sts_decrypt(ctx, (uint16_t)s, 0u, frame, hdr_len, len, plain)) {
                *src_out = (uint16_t)s;
                found = true;
            }
        }
    }
    mbedtls_aes_free(&aes);
    return found;
}

void fira_sts_print(const fira_sts_ctx_t *ctx)
{
    char vs[96];
    fira_sts_variant_str(&ctx->var, vs, sizeof(vs));
    printf("FiRa static STS: digest=");
    for (int i = 0; i < 16; i++) printf("%02X", ctx->config_digest[i]);
    printf(" stsKey=");
    for (int i = 0; i < 16; i++) printf("%02X", ctx->sts_key[i]);
    printf(" V=");
    for (int i = 0; i < 8; i++) printf("%02X", ctx->vupper64[i]);
    printf(" C=%08" PRIX32 " stsIndexInit=0x%08" PRIX32 " [%s]\n", ctx->v_counter,
           ctx->sts_index_init, vs);
}

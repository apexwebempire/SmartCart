/*
 * fira_sts.h  --  Static STS key / V and payload key for a CONFIG_ID_1 session.
 *
 * SOURCE (Phase 5 step 3): Qorvo's GPLv2 FiRa MAC, published by Google in the Pixel UWB kernel
 * modules, mac/fira_crypto.c:
 *   https://android.googlesource.com/kernel/google-modules/uwb/+/refs/heads/android-gs-raviole-5.10-android12-qpr1-d/mac/fira_crypto.c
 *   https://android.googlesource.com/kernel/google-modules/uwb/+/refs/heads/main-16k-gs-raviole-5.10/mac/fira_crypto.c
 * Re-implemented here from the description (not copied). Verified on the host against the
 * FiRa 1.3.0 test vectors carried in that file (fira_sts_selftest() repeats the check on the
 * ESP32), and against the Samsung capture: for session 0x12345678 it gives
 * sts_index_init = 0x138CB5FF, the exact index of the first Samsung round in the Phase 5 log,
 * and the derived payload key decrypts the captured controller frame (FiRa OUI in clear).
 *
 *   KDF(K, label8, ctx16) = AES-CMAC(K, BE32(1) || label8 || ctx16 || BE32(128))
 *   config_digest = AES-CMAC(0^128, rru, sts_config, multi_node, channel, BE16(slot_us), fcs,
 *                            rframe, preamble_code, sfd_id, psdu_rate, preamble_dur, 0x03,
 *                            BE32(session_id))                      [17 bytes]
 *   dpk           = KDF("StaticTSStaticTS", "DataPrtK", config_digest)
 *   sts_index_init= BE32(KDF(dpk, "StsIndIn", config_digest)[12..15]) & 0x7FFFFFFF
 *   ctx           = config_digest[4..15] || BE32(0)                 (0 for static STS)
 *   auth_iv       = KDF(dpk, "DerAuthI", ctx)
 *   STS key       = KDF(dpk, "DerAuthK", ctx)
 *   payload key   = KDF(dpk, "DerPaylK", ctx)        AES-CCM*, MIC 8, nonce below
 *   STS V         = vUpper64 || BE32(phy STS index) || BE32(auth_iv[12..15] & 0x7FFFFFFF)
 *   CCM* nonce    = 00*6 || BE16(controller short addr) || BE32(slot index) || 0x06
 *
 * SOLVED on hardware (README_PHASE5 step 15, Poll STS quality 57-62/64 with a Samsung phone):
 *   vUpper64 = STATIC_STS_IV (01..06) || VENDOR_ID in UCI order (07 08)      -> FIRA_VUP_IV_UCI
 *   middle word = BE32(slot index within the round, RCM = 0, Poll = 1, ...) -> FIRA_V_MID + FIRA_VAL_REL
 *   key/IV registers = FIRA_KEYW_NORMAL / FIRA_IVW_NORMAL (big-endian 128-bit numbers, see below).
 *   The CCM* nonce counter is the same slot index (RCM slot 0, MRM slot 4, our report slot 5).
 * The enums below are the hypotheses that were swept to find this; the list that follows is the
 * original (pre-step-15) list of open questions, kept for history:
 *   - vUpper64 byte order from Android vendorId (08 07) + staticStsIv (01..06).
 *   - Which value goes in the middle word of V: the absolute STS index of the frame (what the
 *     16k branch passes), the slot index, or 0.
 *   - How the 16-byte key maps onto the DW3000 key0..key3 registers.
 *   The DW3000 counter is iv0, so V[12..15] -> iv0, V[8..11] -> iv1, V[4..7] -> iv2, V[0..3] -> iv3.
 */

#ifndef FIRA_STS_H_
#define FIRA_STS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "dw3000_device_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/* vUpper64 hypotheses. Android bytes: vendorId 08 07, staticStsIv 01 02 03 04 05 06. */
typedef enum {
    FIRA_VUP_UCI = 0,       /* 07 08 01 02 03 04 05 06  (vendor reversed as FiraEncoder sends it) */
    FIRA_VUP_RAW,           /* 08 07 01 02 03 04 05 06  (as Jetpack's sessionKeyInfo)            */
    FIRA_VUP_UCI_REV,       /* 06 05 04 03 02 01 08 07  (UCI order, little-endian 64-bit value)  */
    FIRA_VUP_RAW_REV,       /* 06 05 04 03 02 01 07 08                                           */
    FIRA_VUP_IV_UCI,        /* 01 02 03 04 05 06 07 08  (STATIC_STS_IV || VENDOR_ID, UCI bytes)    */
    FIRA_VUP_IV_RAW,        /* 01 02 03 04 05 06 08 07                                           */
    FIRA_VUP_UCI_IVREV,     /* 07 08 06 05 04 03 02 01                                           */
    FIRA_VUP_RAW_IVREV,     /* 08 07 06 05 04 03 02 01                                           */
    FIRA_VUP_COUNT
} fira_vup_t;

/* How the per-frame value enters the 128-bit V (iv3..iv0; C = DerAuthI counter, vU = vUpper64). */
typedef enum {
    FIRA_V_MID = 0,         /* iv3:iv2 = vU, iv1 = val, iv0 = C        (Qorvo fira_crypto.c layout) */
    FIRA_V_ADD,             /* iv3:iv2 = vU, iv1 = 0,   iv0 = C + val                              */
    FIRA_V_LOW,             /* iv3:iv2 = vU, iv1 = 0,   iv0 = val                                  */
    FIRA_V_USER,            /* iv3 = 0, iv2:iv1 = vU, iv0 = val                                    */
    FIRA_V_CONST,           /* iv3:iv2 = vU, iv1 = 0,   iv0 = C        (no per-frame value)        */
    FIRA_V_XOR,             /* iv3:iv2 = vU, iv1 = 0,   iv0 = C ^ val                              */
    /* 96-bit hypothesis: iv3:iv2:iv1 = vU || X, iv0 = block counter 0 or 1 */
    FIRA_V_I1_CX_0,         /* iv1 = C ^ val, iv0 = 0 */
    FIRA_V_I1_CX_1,         /* iv1 = C ^ val, iv0 = 1 */
    FIRA_V_I1_C_0,          /* iv1 = C,       iv0 = 0 */
    FIRA_V_I1_C_1,          /* iv1 = C,       iv0 = 1 */
    FIRA_V_I1_X_0,          /* iv1 = val,     iv0 = 0 */
    FIRA_V_I1_X_1,          /* iv1 = val,     iv0 = 1 */
    FIRA_V_COUNT
} fira_vmode_t;

/* Where the per-frame value comes from (chosen by the scheduler). N = STS index in the RCM header,
 * entry = slot number written in the RCM, rel = slots after the RCM. */
typedef enum {
    FIRA_VAL_N_REL = 0,     /* N + rel   */
    FIRA_VAL_N_ENTRY,       /* N + entry */
    FIRA_VAL_ENTRY,         /* entry     */
    FIRA_VAL_REL,           /* rel       */
    FIRA_VAL_COUNT
} fira_valsrc_t;

typedef enum {
    FIRA_KEYW_NORMAL = 0,   /* key3 = BE32(K[0..3]) ... key0 = BE32(K[12..15])                    */
    FIRA_KEYW_REVERSED,     /* the 128-bit key byte-reversed: key0 = LE32(K[0..3]) ...            */
    FIRA_KEYW_NORMAL_BSWAP, /* NORMAL with each word byte-swapped: key3 = LE32(K[0..3]) ...       */
    FIRA_KEYW_REVERSED_BSWAP, /* REVERSED with each word byte-swapped: key0 = BE32(K[0..3]) ...   */
    FIRA_KEYW_COUNT
} fira_keyw_t;

/* IV word byte order. NORMAL: each 32-bit IV word holds its V bytes big-endian (V[12..15] = iv0
 * as BE32). BSWAP: every iv word passed through __builtin_bswap32 before the register write. */
typedef enum {
    FIRA_IVW_NORMAL = 0,
    FIRA_IVW_BSWAP,
    FIRA_IVW_REVERSED,      /* V bytes written raw, little-endian: iv0 = LE32(V[0..3]) ... iv3 = LE32(V[12..15]) */
    FIRA_IVW_WORDREV,       /* word order reversed only: iv0 = BE32(V[0..3]) ... iv3 = BE32(V[12..15])          */
    FIRA_IVW_COUNT
} fira_ivw_t;

typedef struct {
    uint8_t vup;            /* fira_vup_t  */
    uint8_t vmode;          /* fira_vmode_t  */
    uint8_t vsrc;           /* fira_valsrc_t */
    uint8_t keyw;           /* fira_keyw_t */
    uint8_t ivw;            /* fira_ivw_t  */
} fira_sts_variant_t;

typedef struct {
    uint8_t  config_digest[16];
    uint8_t  sts_key[16];        /* DerAuthK */
    uint8_t  payload_key[16];    /* DerPaylK */
    uint8_t  vupper64[8];
    uint32_t v_counter;          /* auth_iv[12..15] & 0x7FFFFFFF -> iv0 */
    uint32_t sts_index_init;
    uint8_t  slots_per_rr;
    fira_sts_variant_t var;
    bool     ok;
} fira_sts_ctx_t;

/* Derive everything for one session. vendor_id / static_sts_iv in Android (OOB) byte order.
 * Channel 9 / preamble code 10 / SP3 / DS-TWR deferred / unicast / CRC16 / SFD 2 / 6M81 / T64 /
 * 2 ms slots are the CONFIG_ID_1 values (FiraOpenSessionParams defaults, FiraParams constants). */
esp_err_t fira_sts_derive(fira_sts_ctx_t *ctx, uint32_t session_id, const uint8_t vendor_id[2],
                          const uint8_t static_sts_iv[6], uint8_t slots_per_rr,
                          const fira_sts_variant_t *v);
/* Change only the layout hypothesis (cheap: no crypto). Call fira_sts_program_key() after. */
void fira_sts_set_variant(fira_sts_ctx_t *ctx, const uint8_t vendor_id[2],
                          const uint8_t static_sts_iv[6], const fira_sts_variant_t *v);
void fira_sts_variant_str(const fira_sts_variant_t *v, char *buf, size_t len);

/* FiRa 1.3.0 test vectors (from Qorvo fira_crypto.c). Prints PASS/FAIL, returns true on pass. */
bool fira_sts_selftest(void);

/* dwt_configurestskey(). */
esp_err_t fira_sts_program_key(const fira_sts_ctx_t *ctx);

/* STS index for a slot of a loopback (mock) block. */
uint32_t fira_sts_index(const fira_sts_ctx_t *ctx, uint16_t block_index, uint8_t slot_index);

/* dwt_configurestsiv() + dwt_configurestsloadiv() for one frame. Call before each STS frame. */
esp_err_t fira_sts_load_iv(const fira_sts_ctx_t *ctx, uint32_t val);

/* AES-CCM* (MIC-64) decrypt of a secured FiRa frame sent in slot `slot` of the round (nonce
 * frame-counter field = slot index for static STS; the RCM is slot 0). hdr_len = bytes up to and including the
 * header termination IE (authenticated, in clear). out gets len - hdr_len - 8 bytes.
 * Returns true if the MIC checks. */
bool fira_sts_decrypt(const fira_sts_ctx_t *ctx, uint16_t src_addr, uint32_t slot, const uint8_t *frame,
                      uint16_t hdr_len, uint16_t len, uint8_t *out);

/* AES-CCM* (MIC-64) encrypt in place: frame[0..hdr_len) is authenticated, the plen bytes after it
 * are encrypted and the 8-byte MIC is appended at frame[hdr_len + plen]. src_addr = OUR short
 * address (Qorvo fira_tx_get_frame passes local->src_short_addr), slot = slot index of the frame. */
bool fira_sts_encrypt(const fira_sts_ctx_t *ctx, uint16_t src_addr, uint32_t slot, uint8_t *frame,
                      uint16_t hdr_len, uint16_t plen);

/* Find the controller short address used in the CCM* nonce: tries the given hint (both byte
 * orders), then all 65536 values (about a second), checking the FiRa OUI in the first block and
 * then the MIC. */
bool fira_sts_find_src(const fira_sts_ctx_t *ctx, const uint8_t *frame, uint16_t hdr_len,
                       uint16_t len, uint16_t hint, uint16_t *src_out);

void fira_sts_print(const fira_sts_ctx_t *ctx);

/* The words last handed to dwt_configurestskey() / dwt_configurestsiv(), to compare with a
 * register readback (STS_KEY 0x2000C.., STS_IV 0x2001C..). Either pointer may be NULL. */
void fira_sts_last_written(dwt_sts_cp_key_t *key, dwt_sts_cp_iv_t *iv);

#ifdef __cplusplus
}
#endif

#endif /* FIRA_STS_H_ */

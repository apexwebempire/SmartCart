/*
 * fira_frames.h  --  Phase 4: CONFIG_ID_1 frames (controlee / responder side + mock controller).
 *
 * GROUNDED (uploaded files):
 *   RANGING_ROUND_USAGE = DS_TWR_DEFERRED (2)      FiraOpenSessionParams.java:718, FiraParams.java:144
 *   MULTI_NODE_MODE     = required, no default    FiraOpenSessionParams.java:719 (CONFIG_ID_1 = UNICAST 0, FiraParams:157)
 *   RFRAME_CONFIG       = SP3 (3)                  FiraOpenSessionParams.java:754, FiraParams.java:113
 *   SLOT_DURATION_RSTU  = 2400                     FiraOpenSessionParams.java:725
 *   SLOTS_PER_RR        = 30                       FiraOpenSessionParams.java:727
 *   RANGING_INTERVAL    = 200 ms                   FiraOpenSessionParams.java:729
 *   HOPPING_MODE        = DISABLE (0)              FiraOpenSessionParams.java:733, FiraParams.java:290
 *   BLOCK_STRIDE_LENGTH = 0                        FiraOpenSessionParams.java:731
 *   MAC_ADDRESS_MODE    = 2-byte short (0)         FiraOpenSessionParams.java:740
 *   RANGING_ROUND_CONTROL = 0x03                   FiraEncoder.getRangingRoundControl(): 0x02 | b0 (result
 *                       report phase, default true :742) ; b7 = 0 (MEASUREMENT_REPORT_TYPE_INITIATOR_TO_RESPONDER :745)
 *                       -> the initiator (phone) sends the MRM, the responder may send a result report.
 *   MAC_FCS_TYPE        = CRC16                    FiraOpenSessionParams.java:774
 *   SCHEDULE_MODE       = not present in any uploaded file. Time-scheduled (controller sends an
 *                         RCM every block) is ASSUMED, matching unicast DS-TWR with a controller.
 *   Addresses: the Samsung capture (Phase 5) shows our Device Info bytes C4 0A on air in that
 *   same order (dst field = C4 0A). So the OOB address bytes ARE the on-air bytes; as a
 *   little-endian 802.15.4 value that is 0x0AC4. (Phase 4 assumed the reverse; the capture
 *   disproved it.)
 *
 * MEASURED (Samsung capture, Phase 5), controller frame at the start of each round:
 *   49 2B | C4 0A | 26 | 13 00 FF 18 5A 08 08 08 08 08 08 08 08 78 56 34 12 2D 09 8D 13 | 00 3F | <37 B>
 *   FC 0x2B49   : data, security ON, PAN-ID compression, SEQUENCE NUMBER SUPPRESSED, IE present,
 *                 dst short, version 2, NO source address (and therefore no PAN ID field)
 *   C4 0A       : dst = our address
 *   26          : auxiliary security header = security control only: level 6 (ENC-MIC-64),
 *                 key-id mode 0, frame counter suppressed -> no frame counter, no key id
 *   13 00 ...   : header IE, element 0x00 (vendor specific), length 19: OUI FF 18 5A (0x5A18FF),
 *                 8 bytes 08 (meaning unknown, constant), session_id LE32, STS index LE32
 *   00 3F       : header termination 1 (payload IEs follow)
 *   37 bytes    : encrypted payload (29 B) + MIC-64 (8 B). Header IEs are authenticated but sent
 *                 in clear, which is why session_id and STS index are readable; the RCM body
 *                 (slot list, block index) is NOT readable without the FiRa data-privacy key.
 *   Timing: the STS index advances by exactly 1 per 2 ms slot (timestamps agree to 1 us), so it is
 *   an absolute slot counter. The frames fit a 120-slot (240 ms) block with the round placed in
 *   one of 20 six-slot (12 ms) positions per block (197 of 199 blocks captured), i.e. round
 *   hopping with 6-slot rounds: RCM, Poll, Resp, Final, MRM, RRRM.
 *   Control frames are SP0 (only decoded in SP0); one RX error followed each one (the SP3 Poll).
 *
 * ASSUMED (FiRa MAC Technical Requirements are not uploaded; every value below is a project choice
 * kept in this one file so it can be corrected after a Samsung capture in SNIFF mode):
 *   MHR   FC = 0xAA41 (data, PAN-ID compression, IE present, dst short, version 2, src short),
 *         seq, dst PAN 0xFFFF, dst addr, src addr. No MAC security (static STS).
 *   IEs   Header Termination 1 (00 3F), then one Vendor-Specific Payload IE (group 0x2, type 1)
 *         with OUI 0x5A18FF (bytes FF 18 5A), then the FiRa message below. FCS = CRC16 (HW).
 *   msg   [0] message id: 3 = RCM, 4 = MRM, 5 = RRRM (0/1/2 = Poll/Resp/Final, sent as SP3: no payload)
 *   RCM   [1] b0-2 ranging round usage, b3 MRM present, b4 RRRM present  [2] stride  [3] n devices
 *         [4..5] block index LE  [6..7] round index LE
 *         n x { addr LE16, slot index u8, role u8 (0 = responder, 1 = initiator) }
 *         Initiator entry slot = Poll slot; responder entry slot = Response slot;
 *         Final = Response + 1, MRM = Final + 1, RRRM = MRM + 1.
 *   MRM   [1] n  [2..5] Tround1 LE32  [6..9] Treply2 LE32  [10..11] responder addr LE16 (DW ticks)
 *   RRRM  [1..2] distance_cm LE16  [3..6] Treply1 LE32  [7..10] Tround2 LE32 (DW ticks)
 *   Frame mode: control messages (RCM/MRM/RRRM) use FIRA_CTRL_STS_MODE (SP1 by default, as
 *   requested; SP0 is the other candidate), ranging frames (Poll/Resp/Final) use SP3
 *   (DWT_STS_MODE_ND). Each frame's RMARKER is at its slot start.
 */

#ifndef FIRA_FRAMES_H_
#define FIRA_FRAMES_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "dw3000_device_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- CONFIG_ID_1 timing (grounded) ---- */
#define FIRA_SLOT_DURATION_RSTU   2400u
#define FIRA_SLOTS_PER_RR         30u
#define FIRA_RSTU_DWT_TICKS       53248ull   /* 1 RSTU = 416 chips @ 499.2 MHz = 416 * 128 ticks */
#define FIRA_SLOT_DWT_TICKS       ((uint64_t)FIRA_SLOT_DURATION_RSTU * FIRA_RSTU_DWT_TICKS) /* 2 ms */
#define FIRA_SLOT_US              2000u      /* 2400 * 416 / 499.2 MHz = 2000 us exactly */
#define FIRA_RRU_DS_TWR_DEFERRED  2u

/* ---- assumed layout constants ---- */
#define FIRA_FC                   0xAA41u
#define FIRA_PAN_BROADCAST        0xFFFFu
#define FIRA_ADDR_BROADCAST       0xFFFFu
#define FIRA_OUI                  0x5A18FFul
#define FIRA_MSG_POLL             0u
#define FIRA_MSG_RESP             1u
#define FIRA_MSG_FINAL            2u
#define FIRA_MSG_RCM              3u
#define FIRA_MSG_MRM              4u
#define FIRA_MSG_RRRM             5u
#define FIRA_ROLE_RESPONDER       0u
#define FIRA_ROLE_INITIATOR       1u
#define FIRA_MAX_FRAME            127u       /* standard PHR, includes the 2-byte FCS */
#define FIRA_FCS_LEN              2u

#ifndef FIRA_CTRL_STS_MODE
#define FIRA_CTRL_STS_MODE        DWT_STS_MODE_OFF    /* SP0: what the Samsung uses (capture) */
#endif
#define FIRA_RANGING_STS_MODE     DWT_STS_MODE_ND     /* SP3 for Poll / Response / Final */

typedef enum {
    FIRA_MODE_CTRL = 0,     /* data frames: FIRA_CTRL_STS_MODE, IRQ on RXFCG */
    FIRA_MODE_RANGING,      /* SP3 no-data frames, IRQ on CIA done */
    FIRA_MODE_SNIFF_ALT,    /* sniffer: the other data-frame mode (SP1 if CTRL is SP0) */
} fira_mode_t;

/* Parsed MHR + FiRa IE header */
typedef struct {
    uint8_t        seq;
    uint16_t       dst_pan;
    uint16_t       dst_addr;
    uint16_t       src_addr;
    uint8_t        msg_id;
    const uint8_t *msg;        /* FiRa message, starting at the message id byte */
    uint16_t       msg_len;
} fira_hdr_t;

typedef struct {
    uint16_t controller_addr;
    uint8_t  rru;
    bool     mrm_present;
    bool     rrrm_present;
    uint8_t  stride;
    uint16_t block_index;
    uint16_t round_index;
    uint8_t  n_devices;
    bool     found_us;          /* our address is listed as a responder */
    uint16_t initiator_addr;
    uint8_t  poll_slot, resp_slot, final_slot, mrm_slot, rrrm_slot;
} fira_rcm_t;

typedef struct {
    uint32_t tround1;           /* initiator: resp_rx - poll_tx */
    uint32_t treply2;           /* initiator: final_tx - resp_rx */
    uint16_t responder_addr;
} fira_mrm_t;

typedef struct {
    uint16_t distance_cm;
    uint32_t treply1;           /* responder: resp_tx - poll_rx */
    uint32_t tround2;           /* responder: final_rx - resp_tx */
} fira_rrrm_t;

/* OOB address bytes are the on-air bytes (capture) -> little-endian 16-bit value. */
static inline uint16_t fira_addr_from_oob(const uint8_t b[2]) { return (uint16_t)(b[0] | (b[1] << 8)); }

/* Samsung controller frame (measured layout above). Parsed generically from the FC bits, the
 * auxiliary security header and the header-IE list, not from fixed offsets. */
typedef struct {
    uint16_t fc;
    uint16_t dst_addr;
    bool     dst_present;
    bool     secured;
    uint8_t  sec_ctrl;
    uint8_t  sec_level;
    uint8_t  vendor_data[8];   /* the 8 unknown bytes (08 x 8 in the capture) */
    uint32_t session_id;
    uint32_t sts_index;
    uint16_t encrypted_len;    /* bytes after the header IEs (payload + MIC) */
} fira_ctrl_hdr_t;

bool fira_parse_samsung_ctrl(const uint8_t *buf, uint16_t len, fira_ctrl_hdr_t *out);

/* Responder's result report (RRRM) to a FiRa (Qorvo/Samsung) controller, plaintext. SOURCED from
 * Qorvo mac/fira_frame.c fira_frame_header_put + fira_frame_result_report_payload_put:
 *   FC 0x2B49 (data, sec, PAN-ID compression, no seq, IE present, dst short, v2, no src)
 *   dst LE16 | SCF 0x26 (ENC-MIC-64, no frame counter)
 *   HIE 13 00 | 5A18FF LE24 | 08 x8 | session LE32 | phy STS index LE32 | HT1 00 3F
 *   PIE 09 90 | 5A18FF LE24 | msg id 5 | control 0x01 (TOF present) | ToF LE32 (rctu = DW ticks)
 * *hdr_len = bytes up to and including HT1 (the CCM* AAD). Returns total length WITHOUT the
 * 8-byte MIC (encrypt afterwards with fira_sts_encrypt; caller's buffer needs +8), 0 on error. */
size_t fira_build_samsung_result_report(uint8_t *buf, size_t cap, uint16_t dst, uint32_t session_id,
                                        uint32_t phy_sts_index, uint32_t tof_rctu, uint16_t *hdr_len);

/* Decrypted RCM payload (MEASURED, Phase 5 step 4; same layout as the RCM in Qorvo's
 * fira_crypto.c test vector):
 *   [0..1] payload IE header (1B 90)  [2..4] OUI FF 18 5A  [5] 0x03 (RCM)  [6] n entries
 *   [7..8] 00 00 (not decoded)        then n x LE32 entry:
 *          bits 0-7 slot index, bit 8 (0 here), bits 9-24 short address, bits 25-31 message:
 *          0 Poll, 1 Response, 2 Final, 4 MRM, 5 result report.
 * Samsung example: 03 8A800004881502 ... -> Poll slot 3 by 0x4045, Response slot 4 by 0x0AC4,
 * Final slot 7, MRM slot 9 (both 0x4045), result report slot 10 by 0x0AC4. */
#define FIRA_RCM_MSG_POLL    0u
#define FIRA_RCM_MSG_RESP    1u
#define FIRA_RCM_MSG_FINAL   2u
#define FIRA_RCM_MSG_MRM     4u
#define FIRA_RCM_MSG_RRRM    5u
bool fira_parse_rcm_plain(const uint8_t *p, uint16_t n, uint16_t my_addr, fira_rcm_t *out);

/* Switch STS packet config + interrupt profile. */
esp_err_t fira_set_mode(fira_mode_t mode);
fira_mode_t fira_get_mode(void);

/* Builders: return the frame length WITHOUT FCS (pass len + FIRA_FCS_LEN to dwt_writetxfctrl),
 * or 0 if it does not fit. */
size_t fira_build_rcm(uint8_t *buf, size_t cap, uint8_t seq, uint16_t controller_addr,
                      uint16_t block_index, uint16_t round_index,
                      uint16_t initiator_addr, uint8_t poll_slot,
                      uint16_t responder_addr, uint8_t resp_slot);
size_t fira_build_mrm(uint8_t *buf, size_t cap, uint8_t seq, uint16_t src, uint16_t dst,
                      const fira_mrm_t *m);
size_t fira_build_rrrm(uint8_t *buf, size_t cap, uint8_t seq, uint16_t src, uint16_t dst,
                       const fira_rrrm_t *r);

/* Parsers. buf/len exclude the FCS. */
bool fira_parse_header(const uint8_t *buf, uint16_t len, fira_hdr_t *out);
bool fira_parse_rcm(const fira_hdr_t *h, uint16_t my_addr, fira_rcm_t *out);
bool fira_parse_mrm(const fira_hdr_t *h, fira_mrm_t *out);
bool fira_parse_rrrm(const fira_hdr_t *h, fira_rrrm_t *out);

/* Debug: hex dump of the first bytes + what the assumed parser makes of them. */
void fira_log_raw_frame(const char *tag, const uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* FIRA_FRAMES_H_ */

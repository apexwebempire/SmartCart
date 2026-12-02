/*
 * fira_frames.cpp  --  Phase 4 frame builders / parsers. Layout notes and what is assumed: fira_frames.h.
 */

#include "fira_frames.h"

#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "dw3000_port.h"
#include "uwb_radio_init.h"

/* Interrupt profiles (SYS_ENABLE). SP3 frames carry no data, so there is no RXFCG: the driver's
 * dwt_isr() reports them through cbRxOk with DWT_CB_DATA_RX_FLAG_ND when RXFR is set, and the
 * timestamp is only valid once the CIA has finished, so the ranging profile interrupts on CIA done
 * (DWT_INT_LDED) instead of RXFCG. */
#define FIRA_IRQ_COMMON   (DWT_INT_TFRS | DWT_INT_RPHE | DWT_INT_RFSL | DWT_INT_SFDT | \
                           DWT_INT_RFTO | DWT_INT_RXPTO)
#define FIRA_IRQ_CTRL     (FIRA_IRQ_COMMON | DWT_INT_RFCG | DWT_INT_RFCE | DWT_INT_ARFE)
#define FIRA_IRQ_RANGING  (FIRA_IRQ_COMMON | DWT_INT_LDED)

#define MHR_LEN        9u   /* FC 2, seq 1, dst PAN 2, dst 2, src 2 */
#define HIE_HT1        0x3F00u   /* header IE: len 0, element id 0x7E, type 0 */
#define PIE_VENDOR(len) ((uint16_t)(0x8000u | (0x2u << 11) | ((len) & 0x7FFu)))
#define FIRA_HDR_LEN   (MHR_LEN + 2u + 2u + 3u)   /* MHR + HT1 + payload IE header + OUI */

static fira_mode_t s_mode = FIRA_MODE_CTRL;

esp_err_t fira_set_mode(fira_mode_t mode)
{
    uint8_t sts;
    uint32_t irq;
    switch (mode) {
    case FIRA_MODE_RANGING:   sts = FIRA_RANGING_STS_MODE; irq = FIRA_IRQ_RANGING; break;
    case FIRA_MODE_SNIFF_ALT:
        sts = (FIRA_CTRL_STS_MODE == DWT_STS_MODE_OFF) ? DWT_STS_MODE_1 : DWT_STS_MODE_OFF;
        irq = FIRA_IRQ_CTRL;
        break;
    case FIRA_MODE_CTRL:
    default:                  sts = FIRA_CTRL_STS_MODE;    irq = FIRA_IRQ_CTRL;    break;
    }
    esp_err_t err = uwb_radio_set_sts_mode(sts);
    if (err != ESP_OK) {
        return err;
    }
    dwt_setinterrupt(irq, 0, DWT_ENABLE_INT_ONLY);
    err = dw3000_port_take_spi_error();
    if (err == ESP_OK) {
        s_mode = mode;
    }
    return err;
}

fira_mode_t fira_get_mode(void)
{
    return s_mode;
}

/* ------------------------------------------------------------------------------------------------ */

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Writes MHR + HT1 + vendor payload IE header + OUI; returns offset of the FiRa message. */
static size_t put_header(uint8_t *buf, uint8_t seq, uint16_t dst, uint16_t src, size_t msg_len)
{
    put16(&buf[0], FIRA_FC);
    buf[2] = seq;
    put16(&buf[3], FIRA_PAN_BROADCAST);
    put16(&buf[5], dst);
    put16(&buf[7], src);
    put16(&buf[9], HIE_HT1);
    put16(&buf[11], PIE_VENDOR(3u + msg_len));
    buf[13] = (uint8_t)(FIRA_OUI);
    buf[14] = (uint8_t)(FIRA_OUI >> 8);
    buf[15] = (uint8_t)(FIRA_OUI >> 16);
    return FIRA_HDR_LEN;
}

size_t fira_build_rcm(uint8_t *buf, size_t cap, uint8_t seq, uint16_t controller_addr,
                      uint16_t block_index, uint16_t round_index,
                      uint16_t initiator_addr, uint8_t poll_slot,
                      uint16_t responder_addr, uint8_t resp_slot)
{
    const size_t msg_len = 8u + 2u * 4u;
    if (cap < FIRA_HDR_LEN + msg_len || FIRA_HDR_LEN + msg_len + FIRA_FCS_LEN > FIRA_MAX_FRAME) {
        return 0;
    }
    uint8_t *m = &buf[put_header(buf, seq, FIRA_ADDR_BROADCAST, controller_addr, msg_len)];
    m[0] = FIRA_MSG_RCM;
    m[1] = (uint8_t)(FIRA_RRU_DS_TWR_DEFERRED | (1u << 3) | (1u << 4));   /* MRM + RRRM present */
    m[2] = 0;                                                              /* stride 0 */
    m[3] = 2;
    put16(&m[4], block_index);
    put16(&m[6], round_index);
    put16(&m[8], initiator_addr);
    m[10] = poll_slot;
    m[11] = FIRA_ROLE_INITIATOR;
    put16(&m[12], responder_addr);
    m[14] = resp_slot;
    m[15] = FIRA_ROLE_RESPONDER;
    return FIRA_HDR_LEN + msg_len;
}

size_t fira_build_mrm(uint8_t *buf, size_t cap, uint8_t seq, uint16_t src, uint16_t dst,
                      const fira_mrm_t *mr)
{
    const size_t msg_len = 12u;
    if (cap < FIRA_HDR_LEN + msg_len) {
        return 0;
    }
    uint8_t *m = &buf[put_header(buf, seq, dst, src, msg_len)];
    m[0] = FIRA_MSG_MRM;
    m[1] = 1;
    put32(&m[2], mr->tround1);
    put32(&m[6], mr->treply2);
    put16(&m[10], mr->responder_addr);
    return FIRA_HDR_LEN + msg_len;
}

size_t fira_build_rrrm(uint8_t *buf, size_t cap, uint8_t seq, uint16_t src, uint16_t dst,
                       const fira_rrrm_t *r)
{
    const size_t msg_len = 11u;
    if (cap < FIRA_HDR_LEN + msg_len) {
        return 0;
    }
    uint8_t *m = &buf[put_header(buf, seq, dst, src, msg_len)];
    m[0] = FIRA_MSG_RRRM;
    put16(&m[1], r->distance_cm);
    put32(&m[3], r->treply1);
    put32(&m[7], r->tround2);
    return FIRA_HDR_LEN + msg_len;
}

/* ------------------------------------------------------------------------------------------------ */

bool fira_parse_header(const uint8_t *buf, uint16_t len, fira_hdr_t *out)
{
    if (buf == NULL || len < FIRA_HDR_LEN + 1u) {
        return false;
    }
    if (get16(&buf[0]) != FIRA_FC || get16(&buf[9]) != HIE_HT1) {
        return false;
    }
    const uint16_t pie = get16(&buf[11]);
    if ((pie & 0xF800u) != (PIE_VENDOR(0) & 0xF800u)) {
        return false;
    }
    const uint16_t ie_len = pie & 0x7FFu;
    if (ie_len < 4u || (uint32_t)13u + ie_len > len) {
        return false;
    }
    const uint32_t oui = (uint32_t)buf[13] | ((uint32_t)buf[14] << 8) | ((uint32_t)buf[15] << 16);
    if (oui != FIRA_OUI) {
        return false;
    }
    out->seq      = buf[2];
    out->dst_pan  = get16(&buf[3]);
    out->dst_addr = get16(&buf[5]);
    out->src_addr = get16(&buf[7]);
    out->msg      = &buf[FIRA_HDR_LEN];
    out->msg_len  = (uint16_t)(ie_len - 3u);
    out->msg_id   = out->msg[0] & 0x0Fu;
    return true;
}

bool fira_parse_rcm(const fira_hdr_t *h, uint16_t my_addr, fira_rcm_t *out)
{
    if (h->msg_id != FIRA_MSG_RCM || h->msg_len < 8u) {
        return false;
    }
    const uint8_t *m = h->msg;
    memset(out, 0, sizeof(*out));
    out->controller_addr = h->src_addr;
    out->rru          = m[1] & 0x07u;
    out->mrm_present  = (m[1] & (1u << 3)) != 0;
    out->rrrm_present = (m[1] & (1u << 4)) != 0;
    out->stride       = m[2];
    out->n_devices    = m[3];
    out->block_index  = get16(&m[4]);
    out->round_index  = get16(&m[6]);
    if (h->msg_len < 8u + 4u * (uint16_t)out->n_devices) {
        return false;
    }
    bool have_init = false;
    for (uint8_t i = 0; i < out->n_devices; i++) {
        const uint8_t *d = &m[8u + 4u * i];
        const uint16_t addr = get16(d);
        if (d[3] == FIRA_ROLE_INITIATOR && !have_init) {
            out->initiator_addr = addr;
            out->poll_slot = d[2];
            have_init = true;
        } else if (d[3] == FIRA_ROLE_RESPONDER && addr == my_addr) {
            out->found_us = true;
            out->resp_slot = d[2];
        }
    }
    if (!have_init || !out->found_us || out->rru != FIRA_RRU_DS_TWR_DEFERRED) {
        out->found_us = false;
        return true;           /* a valid RCM, just not a round we take part in */
    }
    out->final_slot = (uint8_t)(out->resp_slot + 1u);
    out->mrm_slot   = (uint8_t)(out->final_slot + 1u);
    out->rrrm_slot  = (uint8_t)(out->mrm_slot + 1u);
    if (out->poll_slot == 0 || out->resp_slot <= out->poll_slot ||
        out->rrrm_slot >= FIRA_SLOTS_PER_RR) {
        out->found_us = false;
    }
    return true;
}

bool fira_parse_mrm(const fira_hdr_t *h, fira_mrm_t *out)
{
    if (h->msg_id != FIRA_MSG_MRM || h->msg_len < 12u || h->msg[1] < 1u) {
        return false;
    }
    out->tround1        = get32(&h->msg[2]);
    out->treply2        = get32(&h->msg[6]);
    out->responder_addr = get16(&h->msg[10]);
    return true;
}

bool fira_parse_rrrm(const fira_hdr_t *h, fira_rrrm_t *out)
{
    if (h->msg_id != FIRA_MSG_RRRM || h->msg_len < 11u) {
        return false;
    }
    out->distance_cm = get16(&h->msg[1]);
    out->treply1     = get32(&h->msg[3]);
    out->tround2     = get32(&h->msg[7]);
    return true;
}

bool fira_parse_samsung_ctrl(const uint8_t *buf, uint16_t len, fira_ctrl_hdr_t *out)
{
    if (buf == NULL || len < 3u) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    const uint16_t fc = get16(&buf[0]);
    out->fc = fc;
    const unsigned type = fc & 7u, sec = (fc >> 3) & 1u, panc = (fc >> 6) & 1u, seqs = (fc >> 8) & 1u;
    const unsigned iep = (fc >> 9) & 1u, dmode = (fc >> 10) & 3u, ver = (fc >> 12) & 3u, smode = (fc >> 14) & 3u;
    if (type != 1u || ver != 2u || !iep) {
        return false;
    }
    size_t o = 2;
    if (!seqs) {
        o += 1;
    }
    /* Version-2 PAN ID rules for the short/none combinations seen here (802.15.4-2015 Table 7-2):
     * dst present + src absent: dst PAN present only when PAN-ID compression = 0. */
    const bool dst = (dmode != 0), src = (smode != 0);
    bool dst_pan = false, src_pan = false;
    if (dst && !src) {
        dst_pan = !panc;
    } else if (!dst && src) {
        src_pan = !panc;
    } else if (dst && src) {
        dst_pan = true;
        src_pan = !panc;
    } else {
        dst_pan = panc;
    }
    if (dst_pan) {
        o += 2;
    }
    if (dst) {
        if (dmode != 2u || o + 2u > len) {
            return false;          /* only short destination addresses handled */
        }
        out->dst_addr = get16(&buf[o]);
        out->dst_present = true;
        o += 2;
    }
    if (src_pan) {
        o += 2;
    }
    if (src) {
        o += (smode == 2u) ? 2u : 8u;
    }
    if (sec) {
        if (o + 1u > len) {
            return false;
        }
        out->secured = true;
        out->sec_ctrl = buf[o];
        out->sec_level = buf[o] & 7u;
        const unsigned kidm = (buf[o] >> 3) & 3u, fcs_supp = (buf[o] >> 5) & 1u;
        o += 1u + (fcs_supp ? 0u : 4u) + (kidm == 0 ? 0u : kidm == 1 ? 1u : kidm == 2 ? 5u : 9u);
    }
    /* header IEs until HT1 / HT2 */
    bool found = false;
    while (o + 2u <= len) {
        const uint16_t d = get16(&buf[o]);
        const uint16_t ie_len = d & 0x7Fu;
        const uint8_t id = (uint8_t)((d >> 7) & 0xFFu);
        if (d & 0x8000u) {
            return false;                       /* not a header IE: malformed */
        }
        o += 2;
        if (id == 0x7Eu || id == 0x7Fu) {
            break;                              /* HT1 / HT2 */
        }
        if (o + ie_len > len) {
            return false;
        }
        if (id == 0x00u && ie_len >= 19u) {
            const uint32_t oui = (uint32_t)buf[o] | ((uint32_t)buf[o + 1] << 8) | ((uint32_t)buf[o + 2] << 16);
            if (oui == FIRA_OUI) {
                memcpy(out->vendor_data, &buf[o + 3], 8);
                out->session_id = get32(&buf[o + 11]);
                out->sts_index  = get32(&buf[o + 15]);
                found = true;
            }
        }
        o += ie_len;
    }
    out->encrypted_len = (o < len) ? (uint16_t)(len - o) : 0;
    return found;
}

void fira_log_raw_frame(const char *tag, const uint8_t *buf, uint16_t len)
{
    printf("%s len=%u:", tag, (unsigned)len);
    const uint16_t n = (len > 48u) ? 48u : len;
    for (uint16_t i = 0; i < n; i++) {
        printf(" %02X", buf[i]);
    }
    if (len > n) {
        printf(" ...");
    }
    if (len >= 9u) {
        const uint16_t fc = get16(&buf[0]);
        printf("\n    FC=0x%04X type=%u sec=%u ie=%u dstmode=%u ver=%u srcmode=%u",
               fc, fc & 7u, (fc >> 3) & 1u, (fc >> 9) & 1u, (fc >> 10) & 3u, (fc >> 12) & 3u,
               (fc >> 14) & 3u);
    }
    fira_hdr_t h;
    fira_ctrl_hdr_t c;
    if (fira_parse_samsung_ctrl(buf, len, &c)) {
        printf(" | Samsung ctrl: dst=%04X sec=%u/lvl%u session=0x%08" PRIX32 " sts_index=0x%08" PRIX32
               " encrypted=%u B", (unsigned)c.dst_addr, (unsigned)c.secured, (unsigned)c.sec_level,
               c.session_id, c.sts_index, (unsigned)c.encrypted_len);
    } else if (fira_parse_header(buf, len, &h)) {
        printf(" | assumed-FiRa: msg=%u src=%04X dst=%04X seq=%u", (unsigned)h.msg_id,
               (unsigned)h.src_addr, (unsigned)h.dst_addr, (unsigned)h.seq);
    } else {
        printf(" | does NOT match the assumed FiRa layout");
    }
    printf("\n");
}

size_t fira_build_samsung_result_report(uint8_t *buf, size_t cap, uint16_t dst, uint32_t session_id,
                                        uint32_t phy_sts_index, uint32_t tof_rctu, uint16_t *hdr_len)
{
    const size_t hdr = 2u + 2u + 1u + 2u + 19u + 2u;     /* 28, as in the phone's MRM */
    const size_t pl = 2u + 9u;
    if (buf == NULL || hdr_len == NULL || cap < hdr + pl + 8u) {
        return 0;
    }
    uint8_t *p = buf;
    *p++ = 0x49; *p++ = 0x2B;                              /* FC 0x2B49 */
    *p++ = (uint8_t)dst; *p++ = (uint8_t)(dst >> 8);
    *p++ = 0x26;                                           /* SCF: ENC-MIC-64, no frame counter */
    *p++ = 0x13; *p++ = 0x00;                              /* HIE: vendor (id 0), length 19 */
    *p++ = 0xFF; *p++ = 0x18; *p++ = 0x5A;                 /* OUI 5A18FF LE24 */
    for (int i = 0; i < 8; i++) {
        *p++ = 0x08;                                       /* FIRA_IE_HEADER_PADDING */
    }
    for (int i = 0; i < 4; i++) {
        *p++ = (uint8_t)(session_id >> (8 * i));
    }
    for (int i = 0; i < 4; i++) {
        *p++ = (uint8_t)(phy_sts_index >> (8 * i));
    }
    *p++ = 0x00; *p++ = 0x3F;                              /* HT1 */
    *hdr_len = (uint16_t)(p - buf);
    *p++ = 0x09; *p++ = 0x90;                              /* PIE: vendor group 2, length 9 */
    *p++ = 0xFF; *p++ = 0x18; *p++ = 0x5A;
    *p++ = FIRA_RCM_MSG_RRRM;                              /* result report */
    *p++ = 0x01;                                           /* control: TOF present */
    for (int i = 0; i < 4; i++) {
        *p++ = (uint8_t)(tof_rctu >> (8 * i));
    }
    return (size_t)(p - buf);
}

bool fira_parse_rcm_plain(const uint8_t *p, uint16_t n, uint16_t my_addr, fira_rcm_t *out)
{
    if (p == NULL || out == NULL || n < 9u || p[2] != 0xFF || p[3] != 0x18 || p[4] != 0x5A ||
        p[5] != 0x03u) {
        return false;
    }
    const uint8_t cnt = p[6];
    if (n < 9u + 4u * (uint16_t)cnt) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->n_devices = cnt;
    bool poll = false, resp = false, fin = false, mrm = false;
    for (uint8_t i = 0; i < cnt; i++) {
        const uint8_t *e = &p[9u + 4u * i];
        const uint32_t v = (uint32_t)e[0] | ((uint32_t)e[1] << 8) | ((uint32_t)e[2] << 16) |
                           ((uint32_t)e[3] << 24);
        /* bit 0: device role (1 = initiator/controller side), bits 8:1: slot index, bits 24:9:
         * short address, bits 31:25: message type. Step 15: the slot is bits 8:1, not 7:0. The
         * Poll then sits in slot 1 (2 ms after the RCM, as measured), and STS V index = slot
         * index (Qorvo static STS) gives ACC_QUAL 60/64 on the phone's Poll. */
        const uint8_t  slot = (uint8_t)((v >> 1) & 0xFFu);
        const uint16_t addr = (uint16_t)((v >> 9) & 0xFFFFu);
        const uint8_t  msg  = (uint8_t)(v >> 25);
        switch (msg) {
        case FIRA_RCM_MSG_POLL:  out->poll_slot = slot;  out->initiator_addr = addr; poll = true; break;
        case FIRA_RCM_MSG_RESP:
            if (addr == my_addr) { out->resp_slot = slot; out->found_us = true; resp = true; }
            break;
        case FIRA_RCM_MSG_FINAL: out->final_slot = slot; fin = true; break;
        case FIRA_RCM_MSG_MRM:   out->mrm_slot = slot;   out->mrm_present = true; mrm = true; break;
        case FIRA_RCM_MSG_RRRM:
            if (addr == my_addr) { out->rrrm_slot = slot; out->rrrm_present = true; }
            break;
        default: break;
        }
    }
    out->controller_addr = out->initiator_addr;
    out->rru = FIRA_RRU_DS_TWR_DEFERRED;
    /* A usable DS-TWR schedule needs Poll < Response < Final in that order. */
    return poll && resp && fin && out->poll_slot < out->resp_slot && out->resp_slot < out->final_slot &&
           (!mrm || out->final_slot < out->mrm_slot);
}

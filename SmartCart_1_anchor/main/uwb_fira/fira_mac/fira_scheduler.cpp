/*
 * fira_scheduler.cpp  --  Phase 4 CONFIG_ID_1 ranging-round state machine (see fira_scheduler.h).
 *
 * Responder round (slots of 2 ms, anchored on the RCM RMARKER = t0 = start of slot 0):
 *
 *   slot 0  RCM    RX  (CTRL mode)  -> t0, block index, our slots
 *   slot 1  Poll   RX  (SP3)        -> poll_rx
 *   slot 2  Resp   TX  (SP3)        -> delayed TX at t0 + 2 slots, resp_tx
 *   slot 3  Final  RX  (SP3)        -> final_rx
 *   slot 4  MRM    RX  (CTRL)       -> Tround1, Treply2 from the initiator -> distance
 *   slot 5  RRRM   TX  (CTRL)       -> distance + our Treply1 / Tround2 (RANGING_ROUND_CONTROL b0)
 *   then    delayed RX for the next RCM at t0 + interval - RCM_EARLY
 * (actual slot numbers come from the RCM; the above is what the mock controller sends.)
 */

#include "fira_scheduler.h"

#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdarg.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"

#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_log.h"

#include "dw3000_port.h"
#include "dw3000_irq.h"
#include "dw3000_device_api.h"
#include "dw3000_regs.h"
#include "uwb_radio_init.h"
#include "fira_sts.h"
#include "fira_frames.h"
#include "ds_twr_math.h"

static const char *TAG = "fira";

#ifndef FIRA_SAMSUNG_REPORT
#define FIRA_SAMSUNG_REPORT 1       /* 0: never send the slot-5 result report (A/B test) */
#endif
/* Step 22: read the Final's STS first-path diagnostics each round (0 = off). */
#ifndef FIRA_FINAL_DIAG
#define FIRA_FINAL_DIAG 1
#endif

/* ---- deferred log ----------------------------------------------------------------------------
 * Samsung rounds hop inside the block, so the next RCM can arrive while the previous round's log
 * is still going out of the UART (115200 baud: ~11 bytes/ms, ~80 ms for a sweep round). A blocking
 * printf on core 1 then delays the RCM handler and the Poll window is missed ("POLL RX late").
 * lg() formats into a stream buffer (microseconds) and a low-priority task on core 0 prints it.
 * When the buffer is full the line is dropped and counted. */
#define FIRA_LOG_BUF_BYTES  16384u
static StreamBufferHandle_t s_log_sb;
static volatile uint32_t s_log_dropped;

static void fira_log_task(void *arg)
{
    (void)arg;
    static char chunk[256];
    uint32_t reported = 0;
    for (;;) {
        const size_t n = xStreamBufferReceive(s_log_sb, chunk, sizeof(chunk), portMAX_DELAY);
        if (n > 0) {
            fwrite(chunk, 1, n, stdout);
            fflush(stdout);
        }
        const uint32_t d = s_log_dropped;
        if (d != reported && xStreamBufferIsEmpty(s_log_sb)) {
            printf("[log: %" PRIu32 " line(s) dropped, buffer full]\n", d - reported);
            reported = d;
        }
    }
}

static esp_err_t fira_log_start(void)
{
    if (s_log_sb != NULL) {
        return ESP_OK;
    }
    s_log_sb = xStreamBufferCreate(FIRA_LOG_BUF_BYTES, 1);
    if (s_log_sb == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreatePinnedToCore(fira_log_task, "fira_log", 3072, NULL, 1, NULL, 0) != pdPASS) {
        vStreamBufferDelete(s_log_sb);
        s_log_sb = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* Only called from the UWB task (single writer), so the static line buffer is safe. */
static void lg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void lg(const char *fmt, ...)
{
    static char line[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if ((size_t)n >= sizeof(line)) {
        n = (int)sizeof(line) - 1;
    }
    if (s_log_sb == NULL) {
        fwrite(line, 1, (size_t)n, stdout);
        return;
    }
    if (xStreamBufferSpacesAvailable(s_log_sb) < (size_t)n ||
        xStreamBufferSend(s_log_sb, line, (size_t)n, 0) != (size_t)n) {
        s_log_dropped = s_log_dropped + 1u;
    }
}

/* ---- receive windows (receiver on EARLY before the expected RMARKER, off after WIN) ---- */
#define RNG_RX_EARLY_US        250u     /* SP3: preamble 64 + SFD 8 symbols ~ 73 us before RMARKER */
#define RNG_RX_WIN_US          600u
#define CTRL_RX_EARLY_US       250u
#define CTRL_RX_WIN_US         900u     /* covers preamble + STS + up to ~60 data bytes at 6.8 Mb/s */
#define RCM_RX_EARLY_US        1000u    /* clock drift over one block + controller jitter */
#define RCM_RX_WIN_US          3000u
#define RCM_MAX_MISS           5u       /* consecutive missed RCMs before re-acquiring */
#define STEP_WATCHDOG_US       16000u   /* lost-IRQ guard for one round step (Samsung steps are up to 3 slots apart) */
#define SNIFF_DWELL_US         1500000u /* sniffer: time per STS mode while nothing is heard */
#define MOCK_FIRST_BLOCK_US    100000u
#define IRQ_SERVICE_MAX_LOOPS  8

#define RX_BUF_LEN             FIRA_MAX_FRAME

typedef enum { ROLE_NONE = 0, ROLE_RESP, ROLE_MOCK, ROLE_SNIFF } sched_role_t;

typedef enum {
    ST_IDLE = 0,
    /* responder */
    R_ACQ, R_WAIT_RCM, R_DIAG, R_WAIT_POLL, R_WAIT_RESP_TX, R_WAIT_FINAL, R_WAIT_MRM, R_WAIT_RRRM_TX,
    /* mock controller */
    M_WAIT_BLOCK, M_RCM_TX, M_POLL_TX, M_WAIT_RESP, M_FINAL_TX, M_MRM_TX, M_WAIT_RRRM,
    /* sniffer */
    S_LISTEN,
} sched_state_t;

static const char *state_name(sched_state_t s)
{
    switch (s) {
    case R_ACQ:          return "RCM ACQ";
    case R_WAIT_RCM:     return "RCM RX";
    case R_DIAG:         return "DIAG LISTEN";
    case R_WAIT_POLL:    return "POLL RX";
    case R_WAIT_RESP_TX: return "RESP TX";
    case R_WAIT_FINAL:   return "FINAL RX";
    case R_WAIT_MRM:     return "MRM RX";
    case R_WAIT_RRRM_TX: return "RRRM TX";
    case M_RCM_TX:       return "RCM TX";
    case M_POLL_TX:      return "POLL TX";
    case M_WAIT_RESP:    return "RESP RX";
    case M_FINAL_TX:     return "FINAL TX";
    case M_MRM_TX:       return "MRM TX";
    case M_WAIT_RRRM:    return "RRRM RX";
    case S_LISTEN:       return "SNIFF";
    default:             return "IDLE";
    }
}

/* ---- dwt_isr() callbacks (task context) ---- */
typedef struct {
    bool     tx_done, rx_ok, rx_err, rx_to, spi_err;
    uint16_t len;
    uint8_t  flags;
    uint32_t status;
} dw_events_t;
static dw_events_t s_ev;

static void cb_tx_done(const dwt_cb_data_t *d) { s_ev.tx_done = true; s_ev.status = d->status; }
static void cb_rx_ok(const dwt_cb_data_t *d)
{
    s_ev.rx_ok = true;
    s_ev.status = d->status;
    s_ev.len = d->datalength;
    s_ev.flags = d->rx_flags;
}
static void cb_rx_to(const dwt_cb_data_t *d)  { s_ev.rx_to = true;  s_ev.status = d->status; }
static void cb_rx_err(const dwt_cb_data_t *d) { s_ev.rx_err = true; s_ev.status = d->status; }
static void cb_spi_err(const dwt_cb_data_t *d) { s_ev.spi_err = true; s_ev.status = d->status; }

/* ---- round log, printed once per round ---- */
typedef struct {
    bool     rcm, poll, resp, final_, mrm, rrrm;
    int16_t  q_rcm, q_poll, q_final, q_resp;
    const char *fail_step;
    uint32_t fail_status;
    bool     have_dist;
    uint16_t dist_cm;
    uint16_t peer_dist_cm;      /* mock: what the responder reported in its RRRM */
    double   tof_ticks;
    uint16_t dist_raw_cm;  /* before DS_TWR_CAL_SLOPE / INTERCEPT */
    /* Poll STS diagnostics (Samsung rounds): register readback taken right after the Poll
     * receiver is armed, and the raw dwt_readstsquality() result at Poll RX. */
    bool     have_regs, have_pq;
    uint32_t r_sys_cfg, r_sts_cfg0, r_sts_cfg_lo, r_dtune3;
    uint32_t r_key[4], r_iv[4];                 /* index 0 = STS_KEY0 / STS_IV0 */
    dwt_sts_cp_key_t w_key;
    dwt_sts_cp_iv_t  w_iv;
    int      pq_rc;
    int16_t  pq_raw;
    uint32_t pq_sts_sts;
    uint32_t pq_isr_status, pq_status_now, pq_status_hi, pq_sts_toa_hi, pq_ip_toa_hi;
    uint16_t pq_flags;
    /* Final RX CIA diagnostics (STS), read after the MRM RX is armed */
    bool     fd_ok;
    uint16_t fd_fp_raw, fd_accum, fd_power;
    uint32_t fd_peak_raw, fd_f1, fd_f2, fd_f3;
    /* Samsung MRM (decrypted after the round) */
    bool     mrm_ok, mrm_us;
    uint8_t  mrm_ctrl;
    uint16_t mrm_w0;
    uint32_t mrm_t_first, mrm_t_us;
    uint64_t treply1, tround2;
    bool     have_alt;
    uint16_t dist_alt_cm;
    bool     have_ppm;
    int32_t  ppm_x100;     /* phone clock vs ours, from the MRM times (+ = phone counts more ticks) */
} round_log_t;

/* ---- scheduler state ---- */
static struct {
    TaskHandle_t     task;
    fira_result_cb_t on_result;
    gptimer_handle_t timer;
    uint64_t         wd_deadline_us;
    bool             wd_armed;

    sched_role_t     role;
    sched_state_t    st;
    fira_session_t   ses;
    fira_sts_ctx_t   sts;
    uint64_t         interval_ticks;

    fira_rcm_t       rcm;
    uint64_t         t0;
    uint16_t         block;
    uint8_t          mac_seq;
    uint16_t         result_seq;
    uint8_t          rcm_miss;
    bool             samsung;         /* current round started by a Samsung controller frame */
    uint32_t         sts_base;        /* Samsung: STS index of slot 0 (from the frame header) */
    bool             quiet_acq;
    uint16_t         mrm_len;
    uint32_t         n_samsung_rounds;
    /* STS hypothesis sweep (Samsung rounds) */
    uint16_t         sweep_i;
    fira_sts_variant_t var;
    /* FiRa payload decryption (log only) */
    uint8_t          rcm_frame[128];
    uint16_t         rcm_flen, rcm_hdr;
    uint8_t          mrm_frame[128];
    uint16_t         mrm_hdr;
    bool             src_tried, src_known;
    uint16_t         ctrl_src;
    bool             idx_checked;
    bool             sched_from_rcm;  /* slots came from the decrypted RCM */
    uint8_t          rcm_off;         /* Samsung: slot number of the RCM itself in the round */
    /* timing diagnostic: open SP3 listen from the RCM to slot 12, log every event */
    struct { int32_t dt_us; int16_t q; uint8_t kind; uint32_t status; } diag[16];
    uint8_t          diag_n;
    uint64_t         diag_end_ts;
    int16_t          sweep_best_q;
    uint16_t         sweep_best_i;
    uint16_t         sweep_good;

    uint64_t         poll_rx, resp_tx, final_rx;   /* responder */
    uint64_t         poll_tx, resp_rx, final_tx;   /* mock */

    round_log_t      log;
    uint32_t         n_ok, n_fail;

    /* sniffer */
    uint8_t          sniff_mode_idx;
    uint32_t         sniff_frames_in_mode;
    uint32_t         sniff_errs;
} S;

static uint8_t s_rx[RX_BUF_LEN];
static uint8_t s_tx[RX_BUF_LEN];

/* ------------------------------------------------------------------------------------------------
 * gptimer: free-running 1 MHz counter, one alarm used as watchdog / block tick
 * ------------------------------------------------------------------------------------------------ */
static bool IRAM_ATTR on_alarm(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *ctx)
{
    (void)t;
    (void)e;
    (void)ctx;
    BaseType_t woken = pdFALSE;
    if (S.task != NULL) {
        (void)xTaskNotifyFromISR(S.task, FIRA_NOTIFY_TIMER_BIT, eSetBits, &woken);
    }
    return woken == pdTRUE;
}

static uint64_t now_us(void)
{
    uint64_t c = 0;
    if (gptimer_get_raw_count(S.timer, &c) != ESP_OK) {
        return 0;
    }
    return c;
}

static void wd_arm_at(uint64_t deadline_us)
{
    gptimer_alarm_config_t a = {};
    a.alarm_count = deadline_us;
    a.flags.auto_reload_on_alarm = false;
    esp_err_t err = gptimer_set_alarm_action(S.timer, &a);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gptimer_set_alarm_action: %s", esp_err_to_name(err));
        return;
    }
    S.wd_deadline_us = deadline_us;
    S.wd_armed = true;
}

static void wd_arm(uint32_t us)
{
    wd_arm_at(now_us() + us);
}

static void wd_disarm(void)
{
    S.wd_armed = false;
    esp_err_t err = gptimer_set_alarm_action(S.timer, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gptimer_set_alarm_action(NULL): %s", esp_err_to_name(err));
    }
}

/* ------------------------------------------------------------------------------------------------
 * DW3000 helpers (every call followed by the SPI error latch check)
 * ------------------------------------------------------------------------------------------------ */
static esp_err_t spi_ok(const char *what)
{
    esp_err_t err = dw3000_port_take_spi_error();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI error in %s: %s", what, esp_err_to_name(err));
    }
    return err;
}

/* RMARKER time of a slot counted from the RCM RMARKER (t0). */
static uint64_t slot_ts_rel(uint32_t rel)
{
    return ds_twr_ts_add(S.t0, (uint64_t)rel * FIRA_SLOT_DWT_TICKS);
}

/* RMARKER time of a slot number as the schedule names it. Samsung rounds: the RCM itself sits in
 * slot rcm_off of the round (measured: the Poll, RCM slot 3, arrives 1 slot after the RCM, so the
 * RCM is in slot 2), so slot k is k - rcm_off slots after t0. */
static uint64_t slot_ts(uint8_t slot)
{
    const uint8_t off = S.samsung ? S.rcm_off : 0u;
    return slot_ts_rel(slot >= off ? (uint32_t)(slot - off) : 0u);
}

/* ESP_OK, ESP_ERR_TIMEOUT if the start time had already passed ("late"), or an SPI error. */
static esp_err_t rx_delayed(uint64_t rmarker_ts, uint32_t early_us, uint32_t win_us)
{
    const uint64_t on = (rmarker_ts - (uint64_t)(early_us * DW_TICKS_PER_US)) & DW_TS_MASK;
    dwt_setrxtimeout(ds_twr_us_to_rx_to(win_us));
    dwt_setdelayedtrxtime(ds_twr_delayed_rx_time(on));
    const int rc = dwt_rxenable(DWT_START_RX_DELAYED | DWT_IDLE_ON_DLY_ERR);
    esp_err_t err = spi_ok("rx_delayed");
    if (err != ESP_OK) {
        return err;
    }
    return (rc == DWT_SUCCESS) ? ESP_OK : ESP_ERR_TIMEOUT;
}

static esp_err_t rx_now(uint32_t win_us)
{
    dwt_setrxtimeout(win_us ? ds_twr_us_to_rx_to(win_us) : 0);
    const int rc = dwt_rxenable(DWT_START_RX_IMMEDIATE);
    esp_err_t err = spi_ok("rx_now");
    if (err != ESP_OK) {
        return err;
    }
    return (rc == DWT_SUCCESS) ? ESP_OK : ESP_FAIL;
}

/* SP3 (no data) frame with its RMARKER at target_ts. */
static esp_err_t tx_nd_at(uint64_t target_ts, uint64_t *actual_ts)
{
    dwt_writetxfctrl(0, 0, 1);
    dwt_setdelayedtrxtime(ds_twr_delayed_tx_time(target_ts, actual_ts));
    const int rc = dwt_starttx(DWT_START_TX_DELAYED);
    esp_err_t err = spi_ok("tx_nd_at");
    if (err != ESP_OK) {
        return err;
    }
    return (rc == DWT_SUCCESS) ? ESP_OK : ESP_ERR_TIMEOUT;
}

/* Data frame (len excludes FCS). target_ts == UINT64_MAX -> immediate. */
static esp_err_t tx_data(const uint8_t *buf, size_t len, uint64_t target_ts, uint64_t *actual_ts)
{
    int rc = dwt_writetxdata((uint16_t)len, (uint8_t *)buf, 0);
    if (rc != DWT_SUCCESS) {
        ESP_LOGE(TAG, "dwt_writetxdata(%u) returned %d", (unsigned)len, rc);
        return ESP_FAIL;
    }
    dwt_writetxfctrl((uint16_t)(len + FIRA_FCS_LEN), 0, 1);
    if (target_ts == UINT64_MAX) {
        rc = dwt_starttx(DWT_START_TX_IMMEDIATE);
    } else {
        dwt_setdelayedtrxtime(ds_twr_delayed_tx_time(target_ts, actual_ts));
        rc = dwt_starttx(DWT_START_TX_DELAYED);
    }
    esp_err_t err = spi_ok("tx_data");
    if (err != ESP_OK) {
        return err;
    }
    return (rc == DWT_SUCCESS) ? ESP_OK : ESP_ERR_TIMEOUT;
}

/* STS index of a slot. Samsung rounds: the controller frame carries the absolute index of slot 0
 * and Qorvo's FiRa MAC writes round_sts_index + slot index there, so slot k uses sts_base + k.
 * Loopback rounds: sts_index_init + block_index * 30 + slot. */
static esp_err_t load_iv(uint8_t slot)
{
    uint32_t val;
    if (S.samsung) {
        const uint32_t rel = (slot >= S.rcm_off) ? (uint32_t)(slot - S.rcm_off) : 0u;
        switch (S.var.vsrc) {
        case FIRA_VAL_N_ENTRY: val = S.sts_base + slot; break;
        case FIRA_VAL_ENTRY:   val = slot; break;
        case FIRA_VAL_REL:     val = rel; break;
        case FIRA_VAL_N_REL:
        default:               val = S.sts_base + rel; break;
        }
    } else {
        val = fira_sts_index(&S.sts, S.block, slot);
    }
    return fira_sts_load_iv(&S.sts, val);
}

/* STS quality index from dwt_readstsquality(). Reported as-is when the driver says GOOD
 * (return >= 0); forced negative when it says BAD, so the log shows good/bad at a glance. */
static int16_t sts_quality(void)
{
    int16_t q = 0;
    const int rc = dwt_readstsquality(&q);
    (void)dw3000_port_take_spi_error();
    if (rc >= 0) {
        return q;
    }
    return (q > 0) ? (int16_t)-q : (q == 0 ? (int16_t)-1 : q);
}

/* Raw form of the above for the log: return value, out-param and the whole STS_STS register. */
static void sts_quality_raw(int *rc, int16_t *raw, uint32_t *sts_sts)
{
    int16_t q = 0;
    *rc = dwt_readstsquality(&q);
    *raw = q;
    *sts_sts = dwt_read32bitreg(STS_STS_ID);
    (void)dw3000_port_take_spi_error();
}

/* Read back what the DW3000 holds for the next STS frame (SYS_CFG mode bits, STS length, CIA STS
 * threshold, DTUNE3, key and IV words), plus what fira_sts last wrote, for comparison. */
static void snap_sts_regs(round_log_t *L)
{
    L->r_sys_cfg = dwt_read32bitreg(SYS_CFG_ID);
    L->r_sts_cfg0 = dwt_read32bitreg(STS_CFG0_ID);
    L->r_sts_cfg_lo = dwt_read32bitreg(STS_CONFIG_LO_ID);
    L->r_dtune3 = dwt_read32bitreg(DTUNE3_ID);
    static const uint32_t key_id[4] = { STS_KEY0_ID, STS_KEY1_ID, STS_KEY2_ID, STS_KEY3_ID };
    static const uint32_t iv_id[4] = { STS_IV0_ID, STS_IV1_ID, STS_IV2_ID, STS_IV3_ID };
    for (int i = 0; i < 4; i++) {
        L->r_key[i] = dwt_read32bitreg(key_id[i]);
        L->r_iv[i] = dwt_read32bitreg(iv_id[i]);
    }
    L->have_regs = (dw3000_port_take_spi_error() == ESP_OK);
    fira_sts_last_written(&L->w_key, &L->w_iv);
}

/* Read the received data frame into s_rx; returns payload length without FCS (0 on error). */
static uint16_t read_rx_frame(void)
{
    if (s_ev.flags & DWT_CB_DATA_RX_FLAG_ND) {
        return 0;
    }
    uint16_t len = (s_ev.len > FIRA_FCS_LEN) ? (uint16_t)(s_ev.len - FIRA_FCS_LEN) : 0;
    if (len > sizeof(s_rx)) {
        len = sizeof(s_rx);
    }
    if (len) {
        dwt_readrxdata(s_rx, len, 0);
        if (dw3000_port_take_spi_error() != ESP_OK) {
            return 0;
        }
    }
    return len;
}

static void service_irq(void)
{
    int loops = 0;
    do {
        dwt_isr();
        if (dw3000_port_take_spi_error() != ESP_OK) {
            ESP_LOGE(TAG, "SPI error in dwt_isr");
            return;
        }
    } while (port_CheckEXT_IRQ() && ++loops < IRQ_SERVICE_MAX_LOOPS);
    if (port_CheckEXT_IRQ()) {
        const uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
        ESP_LOGW(TAG, "IRQ stuck high, SYS_STATUS=0x%08" PRIX32 ", clearing", st);
        dwt_write32bitreg(SYS_STATUS_ID, st);
        (void)dw3000_port_take_spi_error();
    }
}

static void radio_off(void)
{
    dwt_forcetrxoff();
    (void)dw3000_port_take_spi_error();
}

/* ------------------------------------------------------------------------------------------------
 * Common start
 * ------------------------------------------------------------------------------------------------ */
static esp_err_t session_setup(const fira_session_t *ses, sched_role_t role)
{
    if (ses == NULL || ses->interval_ms < 60u) {
        return ESP_ERR_INVALID_ARG;
    }
    fira_scheduler_stop();

    memset(&S.log, 0, sizeof(S.log));
    S.ses = *ses;
    S.role = role;
    S.interval_ticks = (uint64_t)ses->interval_ms * DW_TICKS_PER_MS_U64;
    S.block = 0;
    S.mac_seq = 0;
    S.result_seq = 0;
    S.rcm_miss = 0;
    S.n_ok = S.n_fail = 0;
    S.samsung = false;
    S.sts_base = 0;
    S.n_samsung_rounds = 0;
    S.sweep_i = 0;
    S.sweep_good = 0;
    S.sweep_best_q = INT16_MIN;
    S.sweep_best_i = 0;
    S.src_tried = S.src_known = false;
    S.ctrl_src = 0;
    S.idx_checked = false;
    S.rcm_flen = 0;
    S.mrm_len = 0;
    /* Step 15: the layout that matched the phone (ACC_QUAL 60/64, sweep #18):
     * V = STATIC_STS_IV || VENDOR_ID (UCI order 07 08) || BE32(slot index) || BE32(C),
     * key and V written as big-endian 128-bit numbers (key3 = K[0..3], iv0 = V[12..15]). */
    memset(&S.var, 0, sizeof(S.var));
    S.var.vup = FIRA_VUP_IV_UCI;
    S.var.vmode = FIRA_V_MID;
    S.var.vsrc = FIRA_VAL_REL;
    S.var.keyw = FIRA_KEYW_NORMAL;
    S.var.ivw = FIRA_IVW_NORMAL;

    static bool selftest_done;
    if (!selftest_done) {
        selftest_done = true;
        (void)fira_sts_selftest();
    }
    esp_err_t err = fira_sts_derive(&S.sts, ses->session_id, ses->vendor_id, ses->static_sts_iv,
                                    FIRA_SLOTS_PER_RR, &S.var);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "FiRa STS key derivation failed (mbedtls)");
        return err;
    }
    fira_sts_print(&S.sts);
    err = fira_sts_program_key(&S.sts);
    if (err != ESP_OK) {
        return err;
    }
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setrxantennadelay(RX_ANT_DLY);
#if FIRA_FINAL_DIAG
    /* Full CIA diagnostic logging so dwt_readdiagnostics() fills the STS first-path fields
     * (dw3000_device_api.cpp dwt_configciadiag / dwt_readdiagnostics, double buffer off). */
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);
#endif
    err = spi_ok("antenna delays");
    if (err != ESP_OK) {
        return err;
    }
    memset(&s_ev, 0, sizeof(s_ev));
    return ESP_OK;
}

/* ------------------------------------------------------------------------------------------------
 * Responder
 * ------------------------------------------------------------------------------------------------ */
static void resp_acquire(void)
{
    wd_disarm();
    radio_off();
    S.rcm_miss = 0;
    if (fira_set_mode(FIRA_MODE_CTRL) != ESP_OK || load_iv(0) != ESP_OK || rx_now(0) != ESP_OK) {
        ESP_LOGE(TAG, "cannot enable receiver for RCM acquisition");
        S.st = ST_IDLE;
        return;
    }
    S.st = R_ACQ;
    if (!S.quiet_acq) {
        printf("FIRA responder: acquiring RCM (receiver on, %s)\n",
               FIRA_CTRL_STS_MODE == DWT_STS_MODE_1 ? "SP1" : "SP0");
    }
}

/* Arm the delayed receive for the RCM of the next block (t0 + interval). */
static void resp_schedule_next_rcm(void)
{
    S.block = (uint16_t)(S.block + 1u + S.rcm.stride);
    S.t0 = ds_twr_ts_add(S.t0, S.interval_ticks);
    if (fira_set_mode(FIRA_MODE_CTRL) != ESP_OK || load_iv(0) != ESP_OK) {
        resp_acquire();
        return;
    }
    esp_err_t err = rx_delayed(S.t0, RCM_RX_EARLY_US, RCM_RX_WIN_US);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "next RCM window already passed (%s), re-acquiring", esp_err_to_name(err));
        resp_acquire();
        return;
    }
    S.st = R_WAIT_RCM;
    wd_arm((uint32_t)S.ses.interval_ms * 1000u + RCM_RX_WIN_US + 5000u);
}

/* ---- STS layout sweep ----------------------------------------------------------------------
 * The key schedule is FiRa's (fira_sts.h). Open: how the per-frame value enters V, which value it
 * is, the vUpper64 byte order, the key word order and the per-word byte order of key and IV.
 * Index order (fastest first): key layout (4) x IV layout (4), V hypothesis (14), vUpper64 (2)
 * = 448 rounds (~2 min at 4 rounds/s). The first 16 rounds try every key x IV byte layout with the
 * sourced V = vU || N+rel || C. */
#ifndef FIRA_STS_SWEEP
#define FIRA_STS_SWEEP 0            /* step 15: layout found, sweep off */
#endif
/* Focused sweep (default since step 14): key/IV words as numbers (key=normal, iv=normal: the
 * 16-byte arrays read as big-endian 128-bit values, so V's last 4 bytes, the counter, are IV0)
 * x 4 V values from Qorvo's per-frame path x all 8 vUpper64 byte orders = 32 rounds.
 * FIRA_STS_SWEEP_FOCUSED=0 restores the 448-round layout sweep. */
#ifndef FIRA_STS_SWEEP_FOCUSED
#define FIRA_STS_SWEEP_FOCUSED 1
#endif
#define SWEEP_VS       14u
#if FIRA_STS_SWEEP_FOCUSED
#define SWEEP_N        (4u * (unsigned)FIRA_VUP_COUNT)
#else
#define SWEEP_N        ((unsigned)FIRA_KEYW_COUNT * (unsigned)FIRA_IVW_COUNT * SWEEP_VS * 2u)
#endif

static __attribute__((unused)) void sweep_decode(uint16_t i, fira_sts_variant_t *v)
{
#if FIRA_STS_SWEEP_FOCUSED
    /* Qorvo static STS: crypto_sts_index = slot_index (fira_sts.c), V = vU || BE32(idx) || BE32(C).
     * idx candidates: 0 (android12 branch / main-16k static test), the RCM slot number of the
     * frame (3 for the Poll), slots after the RCM (1), absolute STS index N+1. */
    static const uint8_t fvm[4] = { FIRA_V_MID, FIRA_V_CONST, FIRA_V_MID, FIRA_V_MID };
    static const uint8_t fvs[4] = { FIRA_VAL_ENTRY, FIRA_VAL_N_REL, FIRA_VAL_REL, FIRA_VAL_N_REL };
    v->keyw = FIRA_KEYW_NORMAL;
    v->ivw = FIRA_IVW_NORMAL;
    v->vmode = fvm[i % 4u];
    v->vsrc = fvs[i % 4u];
    v->vup = (uint8_t)((i / 4u) % (unsigned)FIRA_VUP_COUNT);
    return;
#endif
    /* First: V = vU || 0 || C, the static-STS V in Qorvo's android12 fira_crypto.c ("crypto_sts_index
     * = 0; Zero for Static STS") and the main-16k static test (crypto_sts_index = 0). */
    static const uint8_t vm[SWEEP_VS] = { FIRA_V_CONST, FIRA_V_MID, FIRA_V_I1_CX_0, FIRA_V_I1_CX_1, FIRA_V_I1_C_0,
                                          FIRA_V_I1_C_1, FIRA_V_I1_X_0, FIRA_V_I1_X_1,
                                          FIRA_V_XOR, FIRA_V_LOW, FIRA_V_MID,
                                          FIRA_V_MID, FIRA_V_ADD, FIRA_V_MID };
    static const uint8_t vs[SWEEP_VS] = { FIRA_VAL_N_REL, FIRA_VAL_N_REL, FIRA_VAL_N_REL, FIRA_VAL_N_REL,
                                          FIRA_VAL_N_REL, FIRA_VAL_N_REL, FIRA_VAL_N_REL, FIRA_VAL_N_REL,
                                          FIRA_VAL_N_REL, FIRA_VAL_N_REL, FIRA_VAL_N_ENTRY,
                                          FIRA_VAL_ENTRY, FIRA_VAL_N_REL, FIRA_VAL_REL };
    unsigned r = i;
    v->keyw = (uint8_t)(r % FIRA_KEYW_COUNT);
    r /= FIRA_KEYW_COUNT;
    v->ivw = (uint8_t)(r % FIRA_IVW_COUNT);
    r /= FIRA_IVW_COUNT;
    v->vmode = vm[r % SWEEP_VS];
    v->vsrc = vs[r % SWEEP_VS];
    r /= SWEEP_VS;
    v->vup = (uint8_t)(r % 2u);             /* FIRA_VUP_UCI, FIRA_VUP_RAW */
}

/* Called at the Samsung RCM, before the Poll: load this round's variant (no crypto, 4 SPI writes). */
static esp_err_t sweep_apply(void)
{
#if FIRA_STS_SWEEP
    sweep_decode(S.sweep_i, &S.var);
    fira_sts_set_variant(&S.sts, S.ses.vendor_id, S.ses.static_sts_iv, &S.var);
    return fira_sts_program_key(&S.sts);
#else
    return ESP_OK;
#endif
}

static void sweep_after_round(void)
{
#if FIRA_STS_SWEEP
    const int16_t q = S.log.poll ? S.log.q_poll : INT16_MIN;
    if (q > 0) {
        S.sweep_good++;
    }
    if (S.sweep_i == 0 || q > S.sweep_best_q) {
        S.sweep_best_q = q;
        S.sweep_best_i = S.sweep_i;
    }
    S.sweep_i++;
    if (S.sweep_i >= SWEEP_N) {
        fira_sts_variant_t v;
        char str[96];
        sweep_decode(S.sweep_best_i, &v);
        fira_sts_variant_str(&v, str, sizeof(str));
        lg("=== STS SWEEP done: %u variants, %u with positive Poll q. Best q=%d at #%u [%s]%s\n",
               (unsigned)SWEEP_N, (unsigned)S.sweep_good, S.sweep_best_q, (unsigned)S.sweep_best_i,
               str, S.sweep_good ? "" : " -> no layout matched");
        S.sweep_i = 0;
        S.sweep_good = 0;
    }
#endif
}

static void print_hex(const uint8_t *p, uint16_t n)
{
    for (uint16_t i = 0; i < n; i++) {
        lg("%02X", p[i]);
    }
}

/* After a Samsung round (off the critical path): find the CCM* nonce address once, then log the
 * decrypted RCM (first rounds) and MRM. */
static void samsung_decrypt_log(void)
{
    static uint8_t plain[128];
    if (!S.idx_checked && S.rcm_flen != 0) {
        S.idx_checked = true;
        lg("FiRa check: derived stsIndexInit=0x%08" PRIX32 ", first Samsung frame index=0x%08" PRIX32
               " (%s)\n", S.sts.sts_index_init, S.sts_base,
               S.sts_base == S.sts.sts_index_init ? "MATCH: key schedule agrees with the phone"
                                                  : "differs: fine if we joined late");
    }
    if (!S.src_tried && S.rcm_flen != 0) {
        S.src_tried = true;
        lg("FiRa: searching the controller address for payload decryption...\n");
        S.src_known = fira_sts_find_src(&S.sts, S.rcm_frame, S.rcm_hdr, S.rcm_flen,
                                        S.ses.peer_addr, &S.ctrl_src);
        if (S.src_known) {
            lg("FiRa: controller short address 0x%04X (MIC OK) -> payload key confirmed\n",
                   (unsigned)S.ctrl_src);
        } else {
            lg("FiRa: no address decrypts the controller frame -> payload key or nonce differs\n");
        }
    }
    if (!S.src_known) {
        return;
    }
    if (S.n_samsung_rounds <= 3 && S.rcm_flen != 0 &&
        fira_sts_decrypt(&S.sts, S.ctrl_src, 0u, S.rcm_frame, S.rcm_hdr, S.rcm_flen, plain)) {
        lg("  RCM plain: ");
        print_hex(plain, (uint16_t)(S.rcm_flen - S.rcm_hdr - 8u));
        lg("\n");
    }
    if (S.log.mrm && S.mrm_len > S.mrm_hdr + 8u) {
        const bool ok = fira_sts_decrypt(&S.sts, S.ctrl_src, S.rcm.mrm_slot, S.mrm_frame, S.mrm_hdr, S.mrm_len, plain);
        lg("  MRM %s: ", ok ? "plain" : "MIC FAIL, raw");
        if (ok) {
            print_hex(plain, (uint16_t)(S.mrm_len - S.mrm_hdr - 8u));
        } else {
            print_hex(S.mrm_frame, S.mrm_len);
        }
        lg("\n");
    }
}

static void print_samsung_round(void)
{
    const round_log_t *L = &S.log;
#if FIRA_STS_SWEEP
    char vs[96];
    fira_sts_variant_str(&S.var, vs, sizeof(vs));
    lg("[#%u/%u %s] ", (unsigned)S.sweep_i, (unsigned)SWEEP_N, vs);
#endif
    lg("SAMSUNG RND sts=0x%08" PRIX32 " slots P%u R%u F%u M%u RR%u (%s) %s%s%s%s%s%s", S.sts_base,
           (unsigned)S.rcm.poll_slot, (unsigned)S.rcm.resp_slot, (unsigned)S.rcm.final_slot,
           (unsigned)S.rcm.mrm_slot, (unsigned)S.rcm.rrrm_slot, S.sched_from_rcm ? "RCM" : "default",
           L->rcm ? "RCM RX " : "", L->poll ? "POLL RX " : "", L->resp ? "RESP TX " : "",
           L->final_ ? "FINAL RX " : "", L->mrm ? "MRM RX " : "", L->rrrm ? "REPORT TX " : "");
    lg("STS q poll=%d final=%d", L->q_poll, L->q_final);
    if (L->have_dist) {
        lg(" | dist_cm=%u (alt %s%u) tof=%ld", (unsigned)L->dist_cm, L->have_alt ? "" : "n/a ",
           (unsigned)L->dist_alt_cm, (long)L->tof_ticks);
        if ((double)DS_TWR_CAL_SLOPE != 1.0 || (double)DS_TWR_CAL_INTERCEPT_CM != 0.0) {
            lg(" raw_cm=%u", (unsigned)L->dist_raw_cm);
        }
        if (L->have_ppm) {
            lg(" clk=%+.2fppm", (double)L->ppm_x100 / 100.0);
        }
    } else if (L->mrm) {
        lg(" | MRM %s", !L->mrm_ok ? "MIC FAIL" : !L->mrm_us ? "has no entry for us" : "times inconsistent");
    }
    if (L->mrm) {
        lg(" MRM %u B", (unsigned)S.mrm_len);
    }
    if (L->fail_step) {
        lg(" | stopped at %s (SYS_STATUS=0x%08" PRIX32 ")", L->fail_step, L->fail_status);
    }
    lg(" [rounds %" PRIu32 "]\n", S.n_samsung_rounds);
#if FIRA_FINAL_DIAG
    if (L->fd_ok) {
        /* Raw STS CIA values of the Final (dwt_rxdiag_t). NOT from the uploaded sources: the scaling
         * (FP index 10.6 fixed point, peak index = bits 30:21, amplitude = bits 20:0) is the DW3000
         * user manual layout; the raw values are printed too. fp_lvl = 10*log10((F1^2+F2^2+F3^2)/N^2),
         * a relative first-path level without the channel constant: compare runs, not absolutes. */
        const double fp = (double)L->fd_fp_raw / 64.0;
        const unsigned pk = (unsigned)((L->fd_peak_raw >> 21) & 0x3FFu);
        const double n = L->fd_accum ? (double)L->fd_accum : 1.0;
        const double e = (double)L->fd_f1 * L->fd_f1 + (double)L->fd_f2 * L->fd_f2 + (double)L->fd_f3 * L->fd_f3;
        const double lvl = e > 0.0 ? 10.0 * log10(e / (n * n)) : -999.0;
        lg("  FINAL CIA: fp=%.2f peak=%u (peak-fp %.2f samples = %.0f cm) fp_lvl=%.1f dB N=%u power=%u "
           "[raw fp=0x%04X peak=0x%08" PRIX32 " F1..3=%" PRIu32 "/%" PRIu32 "/%" PRIu32 "]\n",
           fp, pk, (double)pk - fp, ((double)pk - fp) * 29.98, lvl, (unsigned)L->fd_accum,
           (unsigned)L->fd_power, (unsigned)L->fd_fp_raw, L->fd_peak_raw, L->fd_f1, L->fd_f2, L->fd_f3);
    }
#endif
    if (L->mrm_ok && L->mrm_us) {
        lg("  MRM: ctrl=0x%02X w0=0x%04X T_first=%" PRIu32 " T_0x%04X=%" PRIu32 " | ours: Treply1=%" PRIu64
           " Tround2=%" PRIu64 " (ticks)\n", L->mrm_ctrl, L->mrm_w0, L->mrm_t_first,
           (unsigned)S.ses.my_addr, L->mrm_t_us, L->treply1, L->tround2);
    }
    /* Register / status detail only while the STS is not matching (or for the first rounds). */
    const bool detail = S.n_samsung_rounds <= 3u || L->q_poll <= 0;
    if (L->have_pq && detail) {
        lg("  POLL STS raw: dwt_readstsquality rc=%d q=%d STS_STS=0x%08" PRIX32
               " (ACC_QUAL=%u, threshold=%d)\n", L->pq_rc, L->pq_raw, L->pq_sts_sts,
               (unsigned)(L->pq_sts_sts & STS_STS_ACC_QUAL_BIT_MASK), L->pq_raw - L->pq_rc);
        const uint32_t st = L->pq_isr_status;
        lg("  POLL status: ISR SYS_STATUS=0x%08" PRIX32 " (PRD=%u SFDD=%u PHD=%u PHE=%u FCE=%u RXFR=%u CIADONE=%u CIAERR=%u CPERR=%u)"
               " flags=0x%02X%s%s%s%s, now HI:LO=0x%08" PRIX32 ":%08" PRIX32 "; STS_TOA_HI=0x%08" PRIX32
               " (STS_TOAST=0x%03" PRIX32 " POA=%" PRIu32 ") IP_TOA_HI=0x%08" PRIX32
               " (IP_TOAST=0x%02" PRIX32 ")\n",
               st, (unsigned)!!(st & SYS_STATUS_RXPRD_BIT_MASK), (unsigned)!!(st & SYS_STATUS_RXSFDD_BIT_MASK),
               (unsigned)!!(st & SYS_STATUS_RXPHD_BIT_MASK), (unsigned)!!(st & SYS_STATUS_RXPHE_BIT_MASK),
               (unsigned)!!(st & SYS_STATUS_RXFCE_BIT_MASK), (unsigned)!!(st & SYS_STATUS_RXFR_BIT_MASK), (unsigned)!!(st & SYS_STATUS_CIADONE_BIT_MASK),
               (unsigned)!!(st & SYS_STATUS_CIAERR_BIT_MASK), (unsigned)!!(st & SYS_STATUS_CPERR_BIT_MASK),
               (unsigned)L->pq_flags, (L->pq_flags & DWT_CB_DATA_RX_FLAG_ND) ? " ND" : "",
               (L->pq_flags & DWT_CB_DATA_RX_FLAG_CIA) ? " CIA" : "",
               (L->pq_flags & DWT_CB_DATA_RX_FLAG_CER) ? " CER" : "",
               (L->pq_flags & DWT_CB_DATA_RX_FLAG_CPER) ? " CPER" : "", L->pq_status_hi, L->pq_status_now,
               L->pq_sts_toa_hi, (L->pq_sts_toa_hi & STS_TOA_HI_STS_TOAST_BIT_MASK) >> 23,
               (L->pq_sts_toa_hi & STS_TOA_HI_STS_POA_BIT_MASK) >> 8, L->pq_ip_toa_hi,
               (L->pq_ip_toa_hi & IP_TOA_HI_IP_TOAST_BIT_MASK) >> 24);
    }
    if (L->have_regs && detail) {
        const uint32_t c = L->r_sys_cfg;
        lg("  POLL regs: SYS_CFG=0x%08" PRIX32 " (CP_SPC=%u CP_SDC=%u PDOA=%u) STS_CFG0=0x%08" PRIX32
               " (len %u) STS_CONFIG_LO=0x%08" PRIX32 " DTUNE3=0x%08" PRIX32 "\n", c,
               (unsigned)((c >> 12) & 3u), (unsigned)((c >> 15) & 1u), (unsigned)((c >> 16) & 3u),
               L->r_sts_cfg0, (unsigned)(((L->r_sts_cfg0 & 0xFFu) + 1u) * 8u), L->r_sts_cfg_lo,
               L->r_dtune3);
        const uint32_t wk[4] = { L->w_key.key0, L->w_key.key1, L->w_key.key2, L->w_key.key3 };
        const uint32_t wi[4] = { L->w_iv.iv0, L->w_iv.iv1, L->w_iv.iv2, L->w_iv.iv3 };
        bool kok = true, iok = true;
        for (int i = 0; i < 4; i++) {
            kok = kok && (wk[i] == L->r_key[i]);
            iok = iok && (wi[i] == L->r_iv[i]);
        }
        lg("  POLL regs: KEY3..0=%08" PRIX32 " %08" PRIX32 " %08" PRIX32 " %08" PRIX32 " (%s)"
               "  IV3..0=%08" PRIX32 " %08" PRIX32 " %08" PRIX32 " %08" PRIX32 " (%s)\n",
               L->r_key[3], L->r_key[2], L->r_key[1], L->r_key[0], kok ? "= written" : "DIFFERS",
               L->r_iv[3], L->r_iv[2], L->r_iv[1], L->r_iv[0], iok ? "= written" : "DIFFERS");
        if (!kok || !iok) {
            lg("  written:   KEY3..0=%08" PRIX32 " %08" PRIX32 " %08" PRIX32 " %08" PRIX32
                   "  IV3..0=%08" PRIX32 " %08" PRIX32 " %08" PRIX32 " %08" PRIX32 "\n",
                   wk[3], wk[2], wk[1], wk[0], wi[3], wi[2], wi[1], wi[0]);
        }
    }
}

static void print_round(void)
{
    const round_log_t *L = &S.log;
    if (S.samsung) {
        print_samsung_round();
        return;
    }
    printf("RND blk=%u %s%s%s%s%s%s", (unsigned)S.rcm.block_index,
           L->rcm ? "RCM RX " : "", L->poll ? "POLL RX " : "", L->resp ? "RESP TX " : "",
           L->final_ ? "FINAL RX " : "", L->mrm ? "MRM RX " : "", L->rrrm ? "RRRM TX " : "");
    if (L->have_dist) {
        printf("dist_cm=%u tof=%" PRId32 " ticks q(rcm/poll/final)=%d/%d/%d%s%s [ok %" PRIu32 " fail %" PRIu32 "]\n",
               (unsigned)L->dist_cm, (int32_t)L->tof_ticks,
               L->q_rcm, L->q_poll, L->q_final,
               L->fail_step ? " note: " : "", L->fail_step ? L->fail_step : "", S.n_ok, S.n_fail);
    } else {
        printf("FAIL at %s (SYS_STATUS=0x%08" PRIX32 ") q(rcm/poll/final)=%d/%d/%d [ok %" PRIu32 " fail %" PRIu32 "]\n",
               L->fail_step ? L->fail_step : "?", L->fail_status, L->q_rcm, L->q_poll, L->q_final,
               S.n_ok, S.n_fail);
    }
}

/* Samsung MRM (slot 4, decrypted with nonce counter = slot index). Plain payload, e.g.
 *   11 90 | FF 18 5A | 04 | 07 | 06 00 | 72 07 9E 07 | C4 0A | 8E F8 9D 07
 *   IE hdr | OUI     | msg MRM | ctrl | w0 | T_first LE32 | addr LE16 | T_addr LE32
 * Both times are DW3000 ticks of ~2 ms (one slot): the phone's Tround1 (Poll TX -> Resp RX) and
 * Treply2 (Resp RX -> Final TX). Which field is which is NOT sourced: distance A uses
 * T_first = Tround1 and the per-responder entry = Treply2; distance B ("alt") swaps them. The right
 * one is the one that stays steady and matches a tape measure. */
static void samsung_mrm_distance(void)
{
    round_log_t *L = &S.log;
    static uint8_t plain[128];
    if (!L->mrm || !L->final_ || !S.src_known || S.mrm_len <= S.mrm_hdr + 8u) {
        return;
    }
    L->mrm_ok = fira_sts_decrypt(&S.sts, S.ctrl_src, S.rcm.mrm_slot, S.mrm_frame, S.mrm_hdr,
                                 S.mrm_len, plain);
    const uint16_t n = (uint16_t)(S.mrm_len - S.mrm_hdr - 8u);
    if (!L->mrm_ok || n < 13u || plain[2] != 0xFF || plain[3] != 0x18 || plain[4] != 0x5A ||
        plain[5] != FIRA_RCM_MSG_MRM) {
        return;
    }
    L->mrm_ctrl = plain[6];
    L->mrm_w0 = (uint16_t)(plain[7] | (plain[8] << 8));
    L->mrm_t_first = (uint32_t)plain[9] | ((uint32_t)plain[10] << 8) | ((uint32_t)plain[11] << 16) |
                     ((uint32_t)plain[12] << 24);
    for (uint16_t i = 13; i + 6u <= n; i = (uint16_t)(i + 6u)) {
        const uint16_t addr = (uint16_t)(plain[i] | (plain[i + 1] << 8));
        if (addr == S.ses.my_addr) {
            L->mrm_t_us = (uint32_t)plain[i + 2] | ((uint32_t)plain[i + 3] << 8) |
                          ((uint32_t)plain[i + 4] << 16) | ((uint32_t)plain[i + 5] << 24);
            L->mrm_us = true;
            break;
        }
    }
    if (!L->mrm_us) {
        return;
    }
    L->treply1 = ds_twr_ts_diff(S.resp_tx, S.poll_rx);
    L->tround2 = ds_twr_ts_diff(S.final_rx, S.resp_tx);
    /* Clock offset: the phone's Poll TX -> Final TX (Tround1 + Treply2) and our Poll RX -> Final RX
     * (Treply1 + Tround2) span the same interval, so their ratio is the crystal ratio. */
    {
        const double ours  = (double)L->treply1 + (double)L->tround2;
        const double phone = (double)L->mrm_t_first + (double)L->mrm_t_us;
        if (ours > 0.0) {
            const double ppm = (phone - ours) / ours * 1e6;
            if (ppm > -100.0 && ppm < 100.0) {
                L->ppm_x100 = (int32_t)(ppm * 100.0);
                L->have_ppm = true;
            }
        }
    }
    double tof = 0.0;
    if (ds_twr_tof_ticks(L->mrm_t_first, L->treply1, L->tround2, L->mrm_t_us, &tof)) {
        L->dist_raw_cm = ds_twr_tof_to_cm(tof);
        /* Linear calibration in cm, converted back to ToF ticks (1 tick = c * 15.65 ps). */
        const double cm_per_tick = DWT_TIME_UNITS * DS_TWR_SPEED_OF_LIGHT * 100.0;
        tof = (double)DS_TWR_CAL_SLOPE * tof + (double)DS_TWR_CAL_INTERCEPT_CM / cm_per_tick;
        L->tof_ticks = tof;
        L->dist_cm = ds_twr_tof_to_cm(tof);
        L->have_dist = true;
    }
    if (ds_twr_tof_ticks(L->mrm_t_us, L->treply1, L->tround2, L->mrm_t_first, &tof)) {
        L->dist_alt_cm = ds_twr_tof_to_cm(tof);
        L->have_alt = true;
    }
}

/* Every FIRA_STATS_ROUNDS Samsung rounds: where rounds stop, and the median distance. */
#ifndef FIRA_STATS_ROUNDS
#define FIRA_STATS_ROUNDS 25u
#endif
/* Auto XTAL trim: once per stats window, if the median clock offset to the phone is above
 * FIRA_XTAL_PPM_DEADBAND, move the DW3000 trim one step and keep the
 * direction only while |offset| shrinks. dwt_setxtaltrim() is one SPI write, done at round end
 * (radio idle), so no delay sits in a round. Set FIRA_AUTO_XTAL_TRIM 0 to keep the OTP trim. */
/* Default OFF (step 20): a 131-round run had 1 timeout at +7..+8 ppm, so the offset is not what
 * caused the earlier timeouts, and the OTP trim is the factory calibration. Measured on this BU03:
 * lowering the trim raises our clock, about 0.32 ppm per step near 0x1F (0x1F +8.37 -> 0x1B +7.24). */
#ifndef FIRA_AUTO_XTAL_TRIM
#define FIRA_AUTO_XTAL_TRIM 0
#endif
#ifndef FIRA_XTAL_PPM_DEADBAND
#define FIRA_XTAL_PPM_DEADBAND 2.0
#endif
/* Live trim from the XTAL register: dwt_getxtaltrim() returns only the init value
 * (dw3000_device_api.h:1920, "not updated on dwt_setxtaltrim calls"). */
static uint8_t xtal_trim_now(void)
{
    return (uint8_t)(dwt_read8bitoffsetreg(XTAL_ID, 0) & XTAL_XTAL_TRIM_BIT_MASK);
}

static void xtal_trim_step(int32_t med_ppm_x100)
{
#if FIRA_AUTO_XTAL_TRIM
    static int8_t dir;            /* 0 = not chosen yet */
    static int32_t last_abs = -1;
    const int32_t a = med_ppm_x100 < 0 ? -med_ppm_x100 : med_ppm_x100;
    const uint8_t cur = xtal_trim_now();
    if (a <= (int32_t)(FIRA_XTAL_PPM_DEADBAND * 100.0)) {
        lg("=== XTAL trim 0x%02X kept (offset %+.2f ppm inside +/-%.1f)\n", (unsigned)cur,
           (double)med_ppm_x100 / 100.0, (double)FIRA_XTAL_PPM_DEADBAND);
        last_abs = a;
        return;
    }
    if (dir == 0) {
        /* Measured on this BU03: a lower trim lowers the offset (raises our clock). */
        dir = -1;
    } else if (last_abs >= 0 && a > last_abs) {
        dir = (int8_t)-dir;       /* last step made it worse: go back the other way */
    }
    int nxt = (int)cur + dir;
    if (nxt < 0 || nxt > 0x3F) {
        lg("=== XTAL trim 0x%02X at its limit, offset %+.2f ppm\n", (unsigned)cur, (double)med_ppm_x100 / 100.0);
        return;
    }
    dwt_setxtaltrim((uint8_t)nxt);
    const uint8_t rb = xtal_trim_now();
    lg("=== XTAL trim 0x%02X -> 0x%02X (readback 0x%02X%s), offset was %+.2f ppm\n", (unsigned)cur,
       (unsigned)nxt, (unsigned)rb, rb == (uint8_t)nxt ? "" : " MISMATCH", (double)med_ppm_x100 / 100.0);
    last_abs = a;
#else
    (void)med_ppm_x100;
#endif
}

static void samsung_stats(void)
{
    static uint16_t n, n_dist, n_no_poll, n_no_final, n_no_mrm, n_rep, n_ppm;
    static uint16_t d[FIRA_STATS_ROUNDS];
    static int32_t pp[FIRA_STATS_ROUNDS];
    const round_log_t *L = &S.log;
    n++;
    if (L->have_ppm) {
        pp[n_ppm++] = L->ppm_x100;
    }
    if (L->have_dist) {
        d[n_dist++] = L->dist_cm;
    } else if (!L->poll) {
        n_no_poll++;
    } else if (!L->final_) {
        n_no_final++;
    } else if (!L->mrm) {
        n_no_mrm++;
    }
    if (L->rrrm) {
        n_rep++;
    }
    if (n < FIRA_STATS_ROUNDS) {
        return;
    }
    for (uint16_t i = 1; i < n_dist; i++) {           /* insertion sort, <= 25 values */
        const uint16_t v = d[i];
        uint16_t j = i;
        while (j > 0 && d[j - 1] > v) {
            d[j] = d[j - 1];
            j--;
        }
        d[j] = v;
    }
    lg("=== last %u rounds: distance %u (median %u cm, min %u, max %u) | no Poll %u, no Final %u, "
       "no MRM %u | reports sent %u (FIRA_SAMSUNG_REPORT=%d, ANT_DLY %u/%u, cal %.4f*x%+.1f)\n", (unsigned)n,
       (unsigned)n_dist, n_dist ? (unsigned)d[n_dist / 2] : 0u, n_dist ? (unsigned)d[0] : 0u,
       n_dist ? (unsigned)d[n_dist - 1] : 0u, (unsigned)n_no_poll, (unsigned)n_no_final,
       (unsigned)n_no_mrm, (unsigned)n_rep, (int)FIRA_SAMSUNG_REPORT, (unsigned)TX_ANT_DLY,
       (unsigned)RX_ANT_DLY, (double)DS_TWR_CAL_SLOPE, (double)DS_TWR_CAL_INTERCEPT_CM);
    if (n_ppm) {
        for (uint16_t i = 1; i < n_ppm; i++) {
            const int32_t v = pp[i];
            uint16_t j = i;
            while (j > 0 && pp[j - 1] > v) {
                pp[j] = pp[j - 1];
                j--;
            }
            pp[j] = v;
        }
        lg("=== clock offset phone vs BU03: median %+.2f ppm (min %+.2f, max %+.2f, %u rounds), XTAL trim 0x%02X\n",
           (double)pp[n_ppm / 2] / 100.0, (double)pp[0] / 100.0, (double)pp[n_ppm - 1] / 100.0,
           (unsigned)n_ppm, (unsigned)xtal_trim_now());
        if (n_ppm >= 5u) {
            xtal_trim_step(pp[n_ppm / 2]);
        }
    }
    n = n_dist = n_no_poll = n_no_final = n_no_mrm = n_rep = n_ppm = 0;
}

static void resp_round_end(bool ok)
{
    if (ok) {
        S.n_ok++;
    } else {
        S.n_fail++;
        radio_off();
    }
    if (S.samsung) {
        /* Round hopping: the next round sits in an unknown 12 ms position of the next block, so
         * listen continuously instead of opening a narrow window at t0 + interval. */
        S.n_samsung_rounds++;
        S.quiet_acq = true;
        resp_acquire();
        S.quiet_acq = false;
        print_round();
        samsung_decrypt_log();
        sweep_after_round();
        samsung_stats();
        if (S.log.have_dist && S.on_result != NULL) {
            fira_result_t r = {};
            r.session_id  = S.ses.session_id;
            r.block_index = S.rcm.block_index;
            r.seq         = ++S.result_seq;
            r.distance_cm = S.log.dist_cm;
            r.sts_q_poll  = S.log.q_poll;
            r.sts_q_final = S.log.q_final;
            S.on_result(&r);
        }
        return;
    }
    resp_schedule_next_rcm();          /* arm the next RCM first: printing takes milliseconds */
    print_round();
    if (ok && S.on_result != NULL) {
        fira_result_t r = {};
        r.session_id  = S.ses.session_id;
        r.block_index = S.rcm.block_index;
        r.seq         = ++S.result_seq;
        r.distance_cm = S.log.dist_cm;
        r.sts_q_poll  = S.log.q_poll;
        r.sts_q_final = S.log.q_final;
        S.on_result(&r);
    }
}

static void resp_fail(const char *step)
{
    S.log.fail_step = step;
    S.log.fail_status = s_ev.status;
    resp_round_end(false);
}

static void resp_on_rx_fail(bool timeout);

/* Samsung rounds get wider SP3 windows until the slot alignment of its frames is measured. */
static uint32_t rng_early(void) { return S.samsung ? 400u : RNG_RX_EARLY_US; }
static uint32_t rng_win(void)   { return S.samsung ? 1000u : RNG_RX_WIN_US; }

/* ---- Timing diagnostic (Samsung rounds) ---------------------------------------------------
 * The first FIRA_DIAG_ROUNDS rounds, then every FIRA_DIAG_EVERY-th round: instead of the narrow
 * Poll window, keep an SP3 receiver open from just after the RCM until slot 12 and log the time
 * of every event relative to the RCM RMARKER, in us and in 2 ms slots, with its STS quality
 * (IV loaded for the RCM's Poll slot). This shows where the Poll really is. */
#ifndef FIRA_DIAG_ROUNDS
#define FIRA_DIAG_ROUNDS  2u
#endif
#ifndef FIRA_DIAG_EVERY
#define FIRA_DIAG_EVERY   0u      /* Poll timing is settled (+2 ms); 0 = no periodic diag */
#endif
#define DIAG_END_SLOTS    12u

static bool diag_round(void)
{
    const uint32_t n = S.n_samsung_rounds;     /* rounds completed so far */
#if FIRA_DIAG_EVERY
    return n < FIRA_DIAG_ROUNDS || (n % FIRA_DIAG_EVERY) == 0u;
#else
    return n < FIRA_DIAG_ROUNDS;
#endif
}

static void diag_finish(void);

static void diag_rearm(uint64_t now_ts)
{
    const uint64_t left = ds_twr_ts_diff(S.diag_end_ts, now_ts);
    const uint32_t left_us = (uint32_t)((double)left / DW_TICKS_PER_US);
    if (left > (uint64_t)DIAG_END_SLOTS * FIRA_SLOT_DWT_TICKS || left_us < 300u ||
        S.diag_n >= sizeof(S.diag) / sizeof(S.diag[0]) || load_iv(S.rcm.poll_slot) != ESP_OK ||
        rx_now(left_us) != ESP_OK) {
        diag_finish();
    }
}

static void diag_add(uint8_t kind, uint64_t ts, int16_t q)
{
    if (S.diag_n < sizeof(S.diag) / sizeof(S.diag[0])) {
        const int64_t d = (int64_t)ds_twr_ts_diff(ts, S.t0);
        S.diag[S.diag_n].dt_us = (int32_t)((double)d / DW_TICKS_PER_US);
        S.diag[S.diag_n].q = q;
        S.diag[S.diag_n].kind = kind;
        S.diag[S.diag_n].status = s_ev.status;
        S.diag_n++;
    }
}

static uint64_t sys_now_ts(void)
{
    const uint64_t t = (uint64_t)dwt_readsystimestamphi32() << 8;
    (void)dw3000_port_take_spi_error();
    return t & DW_TS_MASK;
}

static void diag_start(void)
{
    S.diag_n = 0;
    S.diag_end_ts = slot_ts_rel(DIAG_END_SLOTS);
    if (fira_set_mode(FIRA_MODE_RANGING) != ESP_OK) {
        resp_fail("DIAG setup");
        return;
    }
    S.st = R_DIAG;
    wd_arm((DIAG_END_SLOTS + 2u) * FIRA_SLOT_US);
    diag_rearm(sys_now_ts());
}

static void diag_on_event(bool ok, bool timeout)
{
    if (timeout) {
        diag_finish();
        return;
    }
    if (ok) {
        const uint64_t ts = ds_twr_read_rx_ts();
        diag_add((s_ev.flags & DWT_CB_DATA_RX_FLAG_ND) ? 'P' : 'D', ts, sts_quality());
        diag_rearm(ts);
    } else {
        const uint64_t now = sys_now_ts();
        diag_add('E', now, 0);
        diag_rearm(now);
    }
}

static void diag_finish(void)
{
    wd_disarm();
    radio_off();
    S.n_samsung_rounds++;
    S.quiet_acq = true;
    resp_acquire();
    S.quiet_acq = false;
    lg("DIAG RND sts=0x%08" PRIX32 " RCM says P%u R%u F%u M%u; SP3 listen to slot %u, %u event(s):",
           S.sts_base, (unsigned)S.rcm.poll_slot, (unsigned)S.rcm.resp_slot,
           (unsigned)S.rcm.final_slot, (unsigned)S.rcm.mrm_slot, (unsigned)DIAG_END_SLOTS,
           (unsigned)S.diag_n);
    for (uint8_t i = 0; i < S.diag_n; i++) {
        const int32_t us = S.diag[i].dt_us;
        lg(" [%c %ld us = slot %ld.%02ld", S.diag[i].kind, (long)us, (long)(us / 2000),
               (long)((us % 2000) / 20));
        if (S.diag[i].kind == 'E') {
            lg(" st=%08" PRIX32 "]", S.diag[i].status);
        } else {
            lg(" q=%d]", S.diag[i].q);
        }
    }
    lg("\n");
}

static void resp_on_rcm(void)
{
    const uint64_t rx_ts = ds_twr_read_rx_ts();
    const int16_t q = sts_quality();
    const uint16_t len = read_rx_frame();
    fira_hdr_t h;
    fira_rcm_t rcm;

    /* Samsung controller frame (measured layout, fira_frames.h). */
    fira_ctrl_hdr_t sc;
    if (len != 0 && fira_parse_samsung_ctrl(s_rx, len, &sc)) {
        if (!sc.dst_present || sc.dst_addr != S.ses.my_addr || sc.session_id != S.ses.session_id) {
            printf("Samsung frame ignored: dst=%04X (us %04X) session=0x%08" PRIX32 " (ours 0x%08" PRIX32 ")\n",
                   (unsigned)sc.dst_addr, (unsigned)S.ses.my_addr, sc.session_id, S.ses.session_id);
            (void)rx_now(0);
            S.st = R_ACQ;
            return;
        }
        S.samsung  = true;
        S.sts_base = sc.sts_index;
        if (len <= sizeof(S.rcm_frame) && sc.encrypted_len <= len) {
            memcpy(S.rcm_frame, s_rx, len);
            S.rcm_flen = len;
            S.rcm_hdr = (uint16_t)(len - sc.encrypted_len);
        }
        /* Slot schedule from the decrypted RCM (6 ms before the Poll: one CCM* of ~30 bytes).
         * Nonce address: the one found earlier, else the controller address from the OOB. */
        static uint8_t plain[128];
        const uint16_t src = S.src_known ? S.ctrl_src : S.ses.peer_addr;
        S.sched_from_rcm = S.rcm_flen != 0 &&
                           fira_sts_decrypt(&S.sts, src, 0u, S.rcm_frame, S.rcm_hdr, S.rcm_flen, plain) &&
                           fira_parse_rcm_plain(plain, (uint16_t)(S.rcm_flen - S.rcm_hdr - 8u),
                                                S.ses.my_addr, &rcm);
        if (S.sched_from_rcm && !S.src_known) {
            S.src_known = S.src_tried = true;
            S.ctrl_src = src;
        }
        if (!S.sched_from_rcm) {
            /* Fallback: the Samsung schedule (step 15 decode): Poll 1, Response 2, Final 3,
             * MRM 4, result report 5. */
            memset(&rcm, 0, sizeof(rcm));
            rcm.found_us   = true;
            rcm.rru        = FIRA_RRU_DS_TWR_DEFERRED;
            rcm.mrm_present = true;
            rcm.poll_slot  = 1;
            rcm.resp_slot  = 2;
            rcm.final_slot = 3;
            rcm.mrm_slot   = 4;
            rcm.rrrm_slot  = 5;
        }
        /* rrrm_present / rrrm_slot come from the RCM entry with msg 5 and our address. */
#ifndef FIRA_RCM_SLOT_MEASURED
#define FIRA_RCM_SLOT_MEASURED 0    /* step 15: slots decode correctly, the RCM is slot 0 */
#endif
        /* MEASURED (step 5 timing diagnostic, every round): the Poll arrives exactly 2.000 ms
         * (1 slot) after the RCM, while the RCM lists it in slot 3. So the RCM sits in slot
         * poll_slot - 1 and every listed slot is (slot - rcm_off) slots after the RCM. */
        S.rcm_off = (FIRA_RCM_SLOT_MEASURED && rcm.poll_slot >= 1u) ? (uint8_t)(rcm.poll_slot - 1u) : 0u;
        if (sweep_apply() != ESP_OK) {
            ESP_LOGE(TAG, "STS sweep: key programming failed");
        }
    } else if (len == 0 || !fira_parse_header(s_rx, len, &h) || !fira_parse_rcm(&h, S.ses.my_addr, &rcm)) {
#if PHASE4_LOOPBACK_TEST
        fira_log_raw_frame("non-RCM frame", s_rx, len);
#endif
        if (S.st == R_ACQ) {
            (void)rx_now(0);
        } else {
            radio_off();
            resp_on_rx_fail(false);
        }
        return;
    }
    else {
        S.samsung = false;
    }
    if (!S.samsung && (!rcm.found_us || rcm.controller_addr != S.ses.peer_addr)) {
        printf("RCM blk=%u from %04X ignored (%s)\n", (unsigned)rcm.block_index,
               (unsigned)rcm.controller_addr,
               rcm.found_us ? "other controller" : "we are not a responder in it");
        if (S.st == R_ACQ) {
            (void)rx_now(0);
        } else {
            radio_off();
            resp_on_rx_fail(false);
        }
        return;
    }

    memset(&S.log, 0, sizeof(S.log));
    S.log.rcm = true;
    S.log.q_rcm = q;
    S.rcm = rcm;
    S.t0 = rx_ts;
    S.block = rcm.block_index;
    S.rcm_miss = 0;

    if (S.samsung && diag_round()) {
        diag_start();
        return;
    }
    if (fira_set_mode(FIRA_MODE_RANGING) != ESP_OK || load_iv(rcm.poll_slot) != ESP_OK) {
        resp_fail("POLL RX setup");
        return;
    }
    esp_err_t err = rx_delayed(slot_ts(rcm.poll_slot), rng_early(), rng_win());
    if (err == ESP_ERR_TIMEOUT && S.samsung) {
        /* The RCM handler can finish after the delayed RX arm point (Poll RMARKER - 400 us),
         * while the phone's Poll is still arriving at about +2 ms from the RCM. Do not abandon
         * a usable round: open a short immediate window that covers the expected Poll instead. */
        const uint32_t fallback_window_us = rng_early() + rng_win();
        err = rx_now(fallback_window_us);
        if (err == ESP_OK) {
            lg("POLL delayed RX arm was late; immediate RX fallback active for %u us\n",
               (unsigned)fallback_window_us);
        }
    }
    if (err != ESP_OK) {
        resp_fail(err == ESP_ERR_TIMEOUT ? "POLL RX late" : "POLL RX setup");
        return;
    }
    if (S.samsung) {
        snap_sts_regs(&S.log);      /* receiver is armed; the Poll is near the +2 ms mark */
    }
    S.st = R_WAIT_POLL;
    wd_arm(STEP_WATCHDOG_US);
}

static void resp_on_rx_ok(void)
{
    switch (S.st) {
    case R_ACQ:
    case R_WAIT_RCM:
        if (s_ev.flags & DWT_CB_DATA_RX_FLAG_ND) {
            (void)rx_now(S.st == R_ACQ ? 0 : RCM_RX_WIN_US);
            return;
        }
        resp_on_rcm();
        return;

    case R_DIAG:
        diag_on_event(true, false);
        return;

    case R_WAIT_POLL: {
        S.poll_rx = ds_twr_read_rx_ts();
        S.log.q_poll = sts_quality();
        S.log.poll = true;
        if (S.samsung) {
            sts_quality_raw(&S.log.pq_rc, &S.log.pq_raw, &S.log.pq_sts_sts);
            S.log.pq_isr_status = s_ev.status;          /* SYS_STATUS as dwt_isr() saw it */
            S.log.pq_flags = s_ev.flags;
            S.log.pq_status_now = dwt_read32bitreg(SYS_STATUS_ID);
            S.log.pq_status_hi = dwt_read32bitreg(SYS_STATUS_HI_ID);
            S.log.pq_sts_toa_hi = dwt_read32bitreg(STS_TOA_HI_ID);
            S.log.pq_ip_toa_hi = dwt_read32bitreg(IP_TOA_HI_ID);
            (void)dw3000_port_take_spi_error();
            S.log.have_pq = true;
        }
        if (load_iv(S.rcm.resp_slot) != ESP_OK) {
            resp_fail("RESP TX setup");
            return;
        }
        esp_err_t err = tx_nd_at(slot_ts(S.rcm.resp_slot), NULL);
        if (err != ESP_OK) {
            resp_fail(err == ESP_ERR_TIMEOUT ? "RESP TX late" : "RESP TX setup");
            return;
        }
        S.st = R_WAIT_RESP_TX;
        wd_arm(STEP_WATCHDOG_US);
        return;
    }

    case R_WAIT_FINAL: {
        S.final_rx = ds_twr_read_rx_ts();
        S.log.q_final = sts_quality();
        S.log.final_ = true;
        if (fira_set_mode(FIRA_MODE_CTRL) != ESP_OK || load_iv(S.rcm.mrm_slot) != ESP_OK) {
            resp_fail("MRM RX setup");
            return;
        }
        esp_err_t err = rx_delayed(slot_ts(S.rcm.mrm_slot), CTRL_RX_EARLY_US, CTRL_RX_WIN_US);
        if (err != ESP_OK) {
            resp_fail(err == ESP_ERR_TIMEOUT ? "MRM RX late" : "MRM RX setup");
            return;
        }
        S.st = R_WAIT_MRM;
        wd_arm(STEP_WATCHDOG_US);
#if FIRA_FINAL_DIAG
        /* The Final's CIA results stay in the diagnostic registers until the next frame (the MRM,
         * 2 ms later); this 216-byte SPI read takes ~0.1 ms, after the MRM RX is already armed. */
        {
            static dwt_rxdiag_t dg;
            dwt_readdiagnostics(&dg);
            if (dw3000_port_take_spi_error() == ESP_OK) {
                S.log.fd_ok = true;
                S.log.fd_fp_raw = dg.stsFpIndex;
                S.log.fd_accum = dg.stsAccumCount;
                S.log.fd_power = dg.stsPower;
                S.log.fd_peak_raw = dg.stsPeak;
                S.log.fd_f1 = dg.stsF1;
                S.log.fd_f2 = dg.stsF2;
                S.log.fd_f3 = dg.stsF3;
            }
        }
#endif
        return;
    }

    case R_WAIT_MRM: {
        const uint16_t len = read_rx_frame();
        if (S.samsung) {
            /* The MRM body is encrypted (security level 6): keep it, decrypted after the round. */
            fira_ctrl_hdr_t mh;
            S.log.mrm = true;
            S.mrm_len = 0;
            if (len <= sizeof(S.mrm_frame) && fira_parse_samsung_ctrl(s_rx, len, &mh) &&
                mh.encrypted_len <= len) {
                memcpy(S.mrm_frame, s_rx, len);
                S.mrm_len = len;
                S.mrm_hdr = (uint16_t)(len - mh.encrypted_len);
            }
            samsung_mrm_distance();
            if (!FIRA_SAMSUNG_REPORT || !S.log.have_dist || !S.rcm.rrrm_present ||
                S.rcm.rrrm_slot <= S.rcm.mrm_slot) {
                resp_round_end(S.log.have_dist);
                return;
            }
            /* Result report in the RCM's slot for us (5): ToF in rctu (= DW ticks), encrypted
             * with nonce = our address + slot index. Header STS index = the phone's absolute
             * index for that slot (RCM index + slot). Sent in the control mode (SP0). */
            uint16_t rh = 0;
            const double tofr = S.log.tof_ticks;
            const uint32_t tof_rctu = (tofr > 0.0) ? (uint32_t)(tofr + 0.5) : 0u;
            const size_t rn = fira_build_samsung_result_report(
                s_tx, sizeof(s_tx), S.ctrl_src, S.ses.session_id,
                S.sts_base + S.rcm.rrrm_slot, tof_rctu, &rh);
            esp_err_t err = (rn == 0 || !fira_sts_encrypt(&S.sts, S.ses.my_addr, S.rcm.rrrm_slot,
                                                          s_tx, rh, (uint16_t)(rn - rh)))
                                ? ESP_FAIL : ESP_OK;
            if (err == ESP_OK) {
                err = tx_data(s_tx, rn + 8u, slot_ts(S.rcm.rrrm_slot), NULL);
            }
            if (err != ESP_OK) {
                S.log.fail_step = (err == ESP_ERR_TIMEOUT) ? "RRRM TX late" : "RRRM TX setup";
                resp_round_end(true);
                return;
            }
            S.st = R_WAIT_RRRM_TX;
            wd_arm(STEP_WATCHDOG_US);
            return;
        }
        fira_hdr_t h;
        fira_mrm_t m;
        if (len == 0 || !fira_parse_header(s_rx, len, &h) || !fira_parse_mrm(&h, &m)) {
#if PHASE4_LOOPBACK_TEST
            fira_log_raw_frame("bad MRM", s_rx, len);
#endif
            resp_fail("MRM parse");
            return;
        }
        S.log.mrm = true;
        const uint64_t treply1 = ds_twr_ts_diff(S.resp_tx, S.poll_rx);
        const uint64_t tround2 = ds_twr_ts_diff(S.final_rx, S.resp_tx);
        double tof = 0.0;
        if (!ds_twr_tof_ticks(m.tround1, treply1, tround2, m.treply2, &tof)) {
            resp_fail("DS-TWR math (inconsistent timestamps)");
            return;
        }
        S.log.tof_ticks = tof;
        S.log.dist_cm = ds_twr_tof_to_cm(tof);
        S.log.have_dist = true;

        if (!S.rcm.rrrm_present) {
            resp_round_end(true);
            return;
        }
        fira_rrrm_t r = {};
        r.distance_cm = S.log.dist_cm;
        r.treply1 = (uint32_t)treply1;
        r.tround2 = (uint32_t)tround2;
        const size_t n = fira_build_rrrm(s_tx, sizeof(s_tx), S.mac_seq++, S.ses.my_addr,
                                         S.rcm.controller_addr, &r);
        esp_err_t err = (n == 0) ? ESP_FAIL : load_iv(S.rcm.rrrm_slot);
        if (err == ESP_OK) {
            err = tx_data(s_tx, n, slot_ts(S.rcm.rrrm_slot), NULL);
        }
        if (err != ESP_OK) {
            /* distance is valid even if the report could not be sent */
            S.log.fail_step = (err == ESP_ERR_TIMEOUT) ? "RRRM TX late" : "RRRM TX setup";
            resp_round_end(true);
            return;
        }
        S.st = R_WAIT_RRRM_TX;
        wd_arm(STEP_WATCHDOG_US);
        return;
    }

    default:
        ESP_LOGW(TAG, "unexpected RX in state %s", state_name(S.st));
        return;
    }
}

static void resp_on_tx_done(void)
{
    switch (S.st) {
    case R_WAIT_RESP_TX: {
        S.resp_tx = ds_twr_read_tx_ts();
        S.log.resp = true;
        if (load_iv(S.rcm.final_slot) != ESP_OK) {
            resp_fail("FINAL RX setup");
            return;
        }
        esp_err_t err = rx_delayed(slot_ts(S.rcm.final_slot), rng_early(), rng_win());
        if (err != ESP_OK) {
            resp_fail(err == ESP_ERR_TIMEOUT ? "FINAL RX late" : "FINAL RX setup");
            return;
        }
        S.st = R_WAIT_FINAL;
        wd_arm(STEP_WATCHDOG_US);
        return;
    }
    case R_WAIT_RRRM_TX:
        S.log.rrrm = true;
        resp_round_end(true);
        return;
    default:
        ESP_LOGW(TAG, "unexpected TX done in state %s", state_name(S.st));
        return;
    }
}

static void resp_on_rx_fail(bool timeout)
{
    switch (S.st) {
    case R_ACQ:
        (void)rx_now(0);
        return;
    case R_WAIT_RCM:
        S.rcm_miss++;
        if (S.rcm_miss >= RCM_MAX_MISS) {
            printf("RCM missed %u times, re-acquiring\n", (unsigned)S.rcm_miss);
            resp_acquire();
        } else {
            printf("RCM RX %s blk=%u (miss %u)\n", timeout ? "timeout" : "error",
                   (unsigned)S.block, (unsigned)S.rcm_miss);
            resp_schedule_next_rcm();
        }
        return;
    case R_DIAG:       diag_on_event(false, timeout);                               return;
    case R_WAIT_POLL:  resp_fail(timeout ? "POLL RX timeout"  : "POLL RX error");  return;
    case R_WAIT_FINAL: resp_fail(timeout ? "FINAL RX timeout" : "FINAL RX error"); return;
    case R_WAIT_MRM:   resp_fail(timeout ? "MRM RX timeout"   : "MRM RX error");   return;
    default:
        return;
    }
}

esp_err_t fira_scheduler_start_responder(const fira_session_t *ses)
{
    esp_err_t err = session_setup(ses, ROLE_RESP);
    if (err != ESP_OK) {
        return err;
    }
    printf("FIRA responder start: session 0x%08" PRIX32 " us=%04X controller=%04X interval=%u ms, "
           "slot %u us, %u slots/round, ANT_DLY tx/rx=%u/%u\n",
           S.ses.session_id, (unsigned)S.ses.my_addr, (unsigned)S.ses.peer_addr,
           (unsigned)S.ses.interval_ms, (unsigned)FIRA_SLOT_US, (unsigned)FIRA_SLOTS_PER_RR,
           (unsigned)TX_ANT_DLY, (unsigned)RX_ANT_DLY);
    resp_acquire();
    return (S.st == R_ACQ) ? ESP_OK : ESP_FAIL;
}

/* ------------------------------------------------------------------------------------------------
 * Mock controller (second BU03 playing the phone)
 * ------------------------------------------------------------------------------------------------ */
#if PHASE4_LOOPBACK_TEST

#define MOCK_POLL_SLOT  1u
#define MOCK_RESP_SLOT  2u
#define MOCK_FINAL_SLOT 3u
#define MOCK_MRM_SLOT   4u
#define MOCK_RRRM_SLOT  5u

static void mock_print_round(void)
{
    const round_log_t *L = &S.log;
    printf("MOCK blk=%u %s%s%s%s%s%s", (unsigned)S.block,
           L->rcm ? "RCM TX " : "", L->poll ? "POLL TX " : "", L->resp ? "RESP RX " : "",
           L->final_ ? "FINAL TX " : "", L->mrm ? "MRM TX " : "", L->rrrm ? "RRRM RX " : "");
    if (L->have_dist) {
        printf("dist_cm=%u (responder says %u) q(resp)=%d [ok %" PRIu32 " fail %" PRIu32 "]\n",
               (unsigned)L->dist_cm, (unsigned)L->peer_dist_cm, L->q_resp, S.n_ok, S.n_fail);
    } else {
        printf("FAIL at %s (SYS_STATUS=0x%08" PRIX32 ") [ok %" PRIu32 " fail %" PRIu32 "]\n",
               L->fail_step ? L->fail_step : "?", L->fail_status, S.n_ok, S.n_fail);
    }
}

static void mock_round_end(bool ok)
{
    if (ok) {
        S.n_ok++;
    } else {
        S.n_fail++;
        radio_off();
    }
    S.st = M_WAIT_BLOCK;
    mock_print_round();
    S.block++;
}

static void mock_fail(const char *step)
{
    S.log.fail_step = step;
    S.log.fail_status = s_ev.status;
    mock_round_end(false);
}

static void mock_start_block(void)
{
    if (S.st != M_WAIT_BLOCK) {
        mock_fail("round overran the block");
    }
    memset(&S.log, 0, sizeof(S.log));
    const size_t n = fira_build_rcm(s_tx, sizeof(s_tx), S.mac_seq++, S.ses.my_addr, S.block, 0,
                                    S.ses.my_addr, MOCK_POLL_SLOT, S.ses.peer_addr, MOCK_RESP_SLOT);
    esp_err_t err = (n == 0) ? ESP_FAIL : fira_set_mode(FIRA_MODE_CTRL);
    if (err == ESP_OK) {
        err = load_iv(0);
    }
    if (err == ESP_OK) {
        err = tx_data(s_tx, n, UINT64_MAX, NULL);
    }
    if (err != ESP_OK) {
        mock_fail("RCM TX setup");
        return;
    }
    S.st = M_RCM_TX;
}

static void mock_on_tx_done(void)
{
    esp_err_t err;
    switch (S.st) {
    case M_RCM_TX:
        S.t0 = ds_twr_read_tx_ts();
        S.log.rcm = true;
        err = fira_set_mode(FIRA_MODE_RANGING);
        if (err == ESP_OK) {
            err = load_iv(MOCK_POLL_SLOT);
        }
        if (err == ESP_OK) {
            err = tx_nd_at(slot_ts(MOCK_POLL_SLOT), &S.poll_tx);
        }
        if (err != ESP_OK) {
            mock_fail(err == ESP_ERR_TIMEOUT ? "POLL TX late" : "POLL TX setup");
            return;
        }
        S.st = M_POLL_TX;
        return;
    case M_POLL_TX:
        S.poll_tx = ds_twr_read_tx_ts();          /* actual value (equals the predicted one) */
        S.log.poll = true;
        err = load_iv(MOCK_RESP_SLOT);
        if (err == ESP_OK) {
            err = rx_delayed(slot_ts(MOCK_RESP_SLOT), RNG_RX_EARLY_US, RNG_RX_WIN_US);
        }
        if (err != ESP_OK) {
            mock_fail(err == ESP_ERR_TIMEOUT ? "RESP RX late" : "RESP RX setup");
            return;
        }
        S.st = M_WAIT_RESP;
        return;
    case M_FINAL_TX: {
        S.log.final_ = true;
        fira_mrm_t m = {};
        m.tround1 = (uint32_t)ds_twr_ts_diff(S.resp_rx, S.poll_tx);
        m.treply2 = (uint32_t)ds_twr_ts_diff(S.final_tx, S.resp_rx);
        m.responder_addr = S.ses.peer_addr;
        const size_t n = fira_build_mrm(s_tx, sizeof(s_tx), S.mac_seq++, S.ses.my_addr,
                                        S.ses.peer_addr, &m);
        err = (n == 0) ? ESP_FAIL : fira_set_mode(FIRA_MODE_CTRL);
        if (err == ESP_OK) {
            err = load_iv(MOCK_MRM_SLOT);
        }
        if (err == ESP_OK) {
            err = tx_data(s_tx, n, slot_ts(MOCK_MRM_SLOT), NULL);
        }
        if (err != ESP_OK) {
            mock_fail(err == ESP_ERR_TIMEOUT ? "MRM TX late" : "MRM TX setup");
            return;
        }
        S.st = M_MRM_TX;
        return;
    }
    case M_MRM_TX:
        S.log.mrm = true;
        err = load_iv(MOCK_RRRM_SLOT);
        if (err == ESP_OK) {
            err = rx_delayed(slot_ts(MOCK_RRRM_SLOT), CTRL_RX_EARLY_US, CTRL_RX_WIN_US);
        }
        if (err != ESP_OK) {
            mock_fail(err == ESP_ERR_TIMEOUT ? "RRRM RX late" : "RRRM RX setup");
            return;
        }
        S.st = M_WAIT_RRRM;
        return;
    default:
        return;
    }
}

static void mock_on_rx_ok(void)
{
    if (S.st == M_WAIT_RESP) {
        S.resp_rx = ds_twr_read_rx_ts();
        S.log.q_resp = sts_quality();
        S.log.resp = true;
        esp_err_t err = load_iv(MOCK_FINAL_SLOT);
        if (err == ESP_OK) {
            err = tx_nd_at(slot_ts(MOCK_FINAL_SLOT), &S.final_tx);
        }
        if (err != ESP_OK) {
            mock_fail(err == ESP_ERR_TIMEOUT ? "FINAL TX late" : "FINAL TX setup");
            return;
        }
        S.st = M_FINAL_TX;
        return;
    }
    if (S.st == M_WAIT_RRRM) {
        const uint16_t len = read_rx_frame();
        fira_hdr_t h;
        fira_rrrm_t r;
        if (len == 0 || !fira_parse_header(s_rx, len, &h) || !fira_parse_rrrm(&h, &r)) {
            fira_log_raw_frame("bad RRRM", s_rx, len);
            mock_fail("RRRM parse");
            return;
        }
        S.log.rrrm = true;
        double tof = 0.0;
        const uint64_t tround1 = ds_twr_ts_diff(S.resp_rx, S.poll_tx);
        const uint64_t treply2 = ds_twr_ts_diff(S.final_tx, S.resp_rx);
        if (!ds_twr_tof_ticks(tround1, r.treply1, r.tround2, treply2, &tof)) {
            mock_fail("DS-TWR math (inconsistent timestamps)");
            return;
        }
        S.log.tof_ticks = tof;
        S.log.dist_cm = ds_twr_tof_to_cm(tof);
        S.log.peer_dist_cm = r.distance_cm;
        S.log.have_dist = true;
        mock_round_end(true);
        return;
    }
}

esp_err_t fira_scheduler_start_mock_controller(const fira_session_t *ses)
{
    esp_err_t err = session_setup(ses, ROLE_MOCK);
    if (err != ESP_OK) {
        return err;
    }
    printf("FIRA MOCK CONTROLLER start: session 0x%08" PRIX32 " us=%04X responder=%04X interval=%u ms\n",
           S.ses.session_id, (unsigned)S.ses.my_addr, (unsigned)S.ses.peer_addr,
           (unsigned)S.ses.interval_ms);
    S.st = M_WAIT_BLOCK;
    wd_arm_at(now_us() + MOCK_FIRST_BLOCK_US);
    return ESP_OK;
}

/* ------------------------------------------------------------------------------------------------
 * Sniffer
 * ------------------------------------------------------------------------------------------------ */
static const fira_mode_t k_sniff_modes[] = { FIRA_MODE_CTRL, FIRA_MODE_SNIFF_ALT, FIRA_MODE_RANGING };
#if FIRA_CTRL_STS_MODE == DWT_STS_MODE_OFF
static const char *const k_sniff_names[] = { "SP0", "SP1", "SP3" };
#else
static const char *const k_sniff_names[] = { "SP1", "SP0", "SP3" };
#endif

static void sniff_enter_mode(uint8_t idx)
{
    radio_off();
    S.sniff_mode_idx = idx;
    S.sniff_frames_in_mode = 0;
    if (fira_set_mode(k_sniff_modes[idx]) != ESP_OK || load_iv(0) != ESP_OK || rx_now(0) != ESP_OK) {
        ESP_LOGE(TAG, "sniffer: cannot enable receiver");
        S.st = ST_IDLE;
        return;
    }
    S.st = S_LISTEN;
    printf("SNIFF: listening in %s\n", k_sniff_names[idx]);
}

static void sniff_on_rx_ok(void)
{
    const uint64_t ts = ds_twr_read_rx_ts();
    const int16_t q = sts_quality();
    const uint8_t flags = s_ev.flags;
    const uint16_t len = read_rx_frame();
    (void)rx_now(0);                              /* re-arm before printing */
    S.sniff_frames_in_mode++;
    if (flags & DWT_CB_DATA_RX_FLAG_ND) {
        printf("SNIFF %s no-data frame ts=0x%010" PRIX64 " STS q=%d\n",
               k_sniff_names[S.sniff_mode_idx], ts, q);
        return;
    }
    char tag[64];
    snprintf(tag, sizeof(tag), "SNIFF %s ts=0x%010" PRIX64 " STS q=%d flags=0x%02X",
             k_sniff_names[S.sniff_mode_idx], ts, q, flags);
    fira_log_raw_frame(tag, s_rx, len);
}

static void sniff_on_timer(void)
{
    if (S.sniff_frames_in_mode == 0) {
        sniff_enter_mode((uint8_t)((S.sniff_mode_idx + 1u) % 3u));
    } else {
        printf("SNIFF %s: %" PRIu32 " frames, %" PRIu32 " RX errors in the last %u ms\n",
               k_sniff_names[S.sniff_mode_idx], S.sniff_frames_in_mode, S.sniff_errs,
               (unsigned)(SNIFF_DWELL_US / 1000u));
        S.sniff_frames_in_mode = 0;   /* stays in this mode while frames keep coming */
    }
    S.sniff_errs = 0;
    wd_arm(SNIFF_DWELL_US);
}

esp_err_t fira_scheduler_start_sniffer(const fira_session_t *ses)
{
    esp_err_t err = session_setup(ses, ROLE_SNIFF);
    if (err != ESP_OK) {
        return err;
    }
    S.sniff_errs = 0;
    printf("FIRA SNIFFER start: rotating SP0 / SP1 / SP3 every %u ms until frames are heard\n",
           (unsigned)(SNIFF_DWELL_US / 1000u));
    sniff_enter_mode(0);
    wd_arm(SNIFF_DWELL_US);
    return (S.st == S_LISTEN) ? ESP_OK : ESP_FAIL;
}

#endif /* PHASE4_LOOPBACK_TEST */

/* ------------------------------------------------------------------------------------------------
 * Dispatch
 * ------------------------------------------------------------------------------------------------ */
static void on_timer(void)
{
    if (!S.wd_armed || now_us() < S.wd_deadline_us) {
        return;                           /* stale alarm from a deadline that was re-armed */
    }
    S.wd_armed = false;
    switch (S.role) {
    case ROLE_RESP:
        if (S.st != ST_IDLE && S.st != R_ACQ) {
            ESP_LOGW(TAG, "watchdog in %s: no DW3000 event, forcing TRX off", state_name(S.st));
            radio_off();
            s_ev.status = 0;
            if (S.st == R_WAIT_RESP_TX || S.st == R_WAIT_RRRM_TX) {
                resp_fail("TX done never signalled");
            } else {
                resp_on_rx_fail(true);
            }
        }
        return;
#if PHASE4_LOOPBACK_TEST
    case ROLE_MOCK:
        wd_arm_at(S.wd_deadline_us + (uint64_t)S.ses.interval_ms * 1000u);   /* next block */
        mock_start_block();
        return;
    case ROLE_SNIFF:
        sniff_on_timer();
        return;
#endif
    default:
        return;
    }
}

void fira_scheduler_handle(uint32_t bits)
{
    if (bits & DW3000_NOTIFY_IRQ_BIT) {
        service_irq();
        dw_events_t ev = s_ev;
        memset(&s_ev, 0, sizeof(s_ev));
        s_ev.status = ev.status;
        s_ev.len = ev.len;
        s_ev.flags = ev.flags;

        if (ev.spi_err) {
            ESP_LOGE(TAG, "DW3000 SPI error event, SYS_STATUS=0x%08" PRIX32, ev.status);
        }
        if (S.role != ROLE_NONE && S.st != ST_IDLE) {
            if (ev.tx_done) {
                if (S.role == ROLE_RESP) {
                    resp_on_tx_done();
                }
#if PHASE4_LOOPBACK_TEST
                else if (S.role == ROLE_MOCK) {
                    mock_on_tx_done();
                }
#endif
            }
            if (ev.rx_ok) {
                if (S.role == ROLE_RESP) {
                    resp_on_rx_ok();
                }
#if PHASE4_LOOPBACK_TEST
                else if (S.role == ROLE_MOCK) {
                    mock_on_rx_ok();
                } else if (S.role == ROLE_SNIFF) {
                    sniff_on_rx_ok();
                }
#endif
            }
            if (ev.rx_err || ev.rx_to) {
                if (S.role == ROLE_RESP) {
                    resp_on_rx_fail(ev.rx_to);
                }
#if PHASE4_LOOPBACK_TEST
                else if (S.role == ROLE_MOCK) {
                    if (S.st == M_WAIT_RESP) {
                        mock_fail(ev.rx_to ? "RESP RX timeout" : "RESP RX error");
                    } else if (S.st == M_WAIT_RRRM) {
                        mock_fail(ev.rx_to ? "RRRM RX timeout" : "RRRM RX error");
                    }
                } else if (S.role == ROLE_SNIFF) {
                    S.sniff_errs++;
                    (void)rx_now(0);
                }
#endif
            }
        }
    }
    if (bits & FIRA_NOTIFY_TIMER_BIT) {
        on_timer();
    }
}

/* ------------------------------------------------------------------------------------------------ */

esp_err_t fira_scheduler_init(TaskHandle_t uwb_task, fira_result_cb_t on_result)
{
    if (uwb_task == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t lerr = fira_log_start();
    if (lerr != ESP_OK) {
        ESP_LOGW(TAG, "deferred log not started (%s), printing directly", esp_err_to_name(lerr));
    }
    memset(&S, 0, sizeof(S));
    S.task = uwb_task;
    S.on_result = on_result;

    gptimer_config_t cfg = {};
    cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    cfg.direction = GPTIMER_COUNT_UP;
    cfg.resolution_hz = 1000000;
    esp_err_t err = gptimer_new_timer(&cfg, &S.timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gptimer_new_timer: %s", esp_err_to_name(err));
        return err;
    }
    gptimer_event_callbacks_t cbs = {};
    cbs.on_alarm = on_alarm;
    err = gptimer_register_event_callbacks(S.timer, &cbs, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gptimer_register_event_callbacks: %s", esp_err_to_name(err));
        return err;
    }
    err = gptimer_enable(S.timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gptimer_enable: %s", esp_err_to_name(err));
        return err;
    }
    err = gptimer_start(S.timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gptimer_start: %s", esp_err_to_name(err));
        return err;
    }

    dwt_setcallbacks(cb_tx_done, cb_rx_ok, cb_rx_to, cb_rx_err, cb_spi_err, NULL);
    err = fira_set_mode(FIRA_MODE_CTRL);
    if (err != ESP_OK) {
        return err;
    }
    S.st = ST_IDLE;
    ESP_LOGI(TAG, "scheduler ready on core %d", (int)xPortGetCoreID());
    return ESP_OK;
}

void fira_scheduler_stop(void)
{
    if (S.timer != NULL && S.wd_armed) {
        wd_disarm();
    }
    if (S.role != ROLE_NONE) {
        radio_off();
        (void)fira_set_mode(FIRA_MODE_CTRL);
        printf("FIRA stopped (%s): ok %" PRIu32 " fail %" PRIu32 ", radio back in IDLE_PLL\n",
               S.role == ROLE_RESP ? "responder" : S.role == ROLE_MOCK ? "mock" : "sniffer",
               S.n_ok, S.n_fail);
    }
    S.role = ROLE_NONE;
    S.st = ST_IDLE;
}

bool fira_scheduler_active(void)
{
    return S.role != ROLE_NONE && S.st != ST_IDLE;
}

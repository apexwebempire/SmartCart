/*
 * uwb_radio_init.cpp  --  Phase 2: DW3000 init + CONFIG_ID_1 RF config + static STS key/IV
 *
 * All register/enum names are verified against main/dw3000/dw3000_device_api.h,
 * dw3000_regs.h and dw3000_vals.h; FiRa values against FiraParams.java and
 * FiraOpenSessionParams.java (see the table in uwb_radio_init.h).
 */

#include "uwb_radio_init.h"

#include <inttypes.h>
#include <stdio.h>
#include <unistd.h>

#include "dw3000_port.h"
#include "dw3000_regs.h"
#include "dw3000_vals.h"
#include "dw3000_board_config.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

static const char *TAG = "uwb_radio";

static void diag_flush(void);

#define UWB_OTP_XTRIM_ADDRESS    0x1E   /* XTRIM_ADDRESS in dw3000_device_api.cpp:59 (file-private there) */
#define UWB_OTP_LDOTUNELO_ADDRESS 0x04  /* LDOTUNELO_ADDRESS, dw3000_device_api.cpp:53 (file-private) */
#define UWB_OTP_LDOTUNEHI_ADDRESS 0x05  /* LDOTUNEHI_ADDRESS, api.cpp:54 */
#define UWB_OTP_BIAS_TUNE_ADDRESS 0x0A  /* BIAS_TUNE_ADDRESS, api.cpp:61 */
#define UWB_SETTLE_AFTER_INIT_MS  10    /* let 3V3 settle after LDO start-up, before the PLL */
#define UWB_DEFAULT_XTAL_TRIM    0x2E   /* driver's own default for unprogrammed OTP (api.cpp:797) */

/* ---------------------------------------------------------------------------------------------
 * CONFIG_ID_1 RF configuration (field order = dwt_config_t, dw3000_device_api.h:411-426)
 * --------------------------------------------------------------------------------------------- */
#ifndef FIRA_STS_LEN
#define FIRA_STS_LEN 64
#endif
#if FIRA_STS_LEN == 32
#define FIRA_DWT_STS_LEN DWT_STS_LEN_32
#elif FIRA_STS_LEN == 64
#define FIRA_DWT_STS_LEN DWT_STS_LEN_64
#elif FIRA_STS_LEN == 128
#define FIRA_DWT_STS_LEN DWT_STS_LEN_128
#else
#error "FIRA_STS_LEN must be 32, 64 or 128"
#endif

static dwt_config_t s_config = {
    9,                 /* chan            : UWB_CHANNEL_9 (7987.2 MHz)                          */
    DWT_PLEN_64,       /* txPreambLength  : PREAMBLE_DURATION_T64_SYMBOLS                       */
    DWT_PAC8,          /* rxPAC           : PAC 8, recommended for preambles <= 128             */
    10,                /* txCode          : UWB_PREAMBLE_CODE_INDEX_10 (BPRF)                   */
    10,                /* rxCode          : UWB_PREAMBLE_CODE_INDEX_10                          */
    DWT_SFD_IEEE_4Z,   /* sfdType         : SFD_ID_VALUE_2 -> IEEE 802.15.4z 8-symbol SFD (=3)  */
    DWT_BR_6M8,        /* dataRate        : PSDU_DATA_RATE_6M81                                 */
    DWT_PHRMODE_STD,   /* phrMode         : standard 127-byte PHR                               */
    DWT_PHRRATE_STD,   /* phrRate         : BPRF_PHR_DATA_RATE_850K (PHR at base rate)          */
    (64 + 1 + 8 - 8),  /* sfdTO           : preamble 64 + 1 + SFD 8 - PAC 8 = 65 symbols        */
    DWT_STS_MODE_1,    /* stsMode         : SP1 for Phase 2 payload frames (SP3 = ND in Phase 4) */
    FIRA_DWT_STS_LEN,  /* stsLength       : STS_LENGTH_64_SYMBOLS (FIRA_STS_LEN overrides)      */
    DWT_PDOA_M0        /* pdoaMode        : off                                                 */
};

/* TX spectrum for channel 9: same values as txconfig_options_ch9 in src/dw3000_config_options.cpp.
 * Calibrate PG delay / power per board before any regulatory test. */
static dwt_txconfig_t s_txconfig = {
    0x34,              /* PGdly   */
    0xFEFEFEFEUL,      /* power   */
    0x0                /* PGcount: 0 -> use PGdly, no PG calibration */
};

/* TEST static STS material. NOT FiRa-derived: in Phase 5 the 128-bit key and IV come from the
 * Android session (FiraOpenSessionParams requires vendorId = 2 bytes and staticStsIV = 6 bytes,
 * FiraOpenSessionParams.java:1260-1261). Both boards in a TX/RX test must use the same values. */
static dwt_sts_cp_key_t s_sts_key = {
    0x14EB220FUL, 0xF86050A8UL, 0xD1D336AAUL, 0x14148674UL
};
static dwt_sts_cp_iv_t s_sts_iv = {
    0x1F9A3DE4UL, 0xD37EC3CAUL, 0xC44FA8FBUL, 0x362EEB34UL
};

/* --------------------------------------------------------------------------------------------- */

static esp_err_t take_spi_err(const char *where)
{
    esp_err_t err = dw3000_port_take_spi_error();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI error during %s: %s", where, esp_err_to_name(err));
    }
    return err;
}

static esp_err_t wait_idle_rc(uint32_t timeout_us)
{
    const int64_t t0 = esp_timer_get_time();
    for (;;) {
        const uint8_t idle = dwt_checkidlerc();
        esp_err_t err = take_spi_err("dwt_checkidlerc");
        if (err != ESP_OK) {
            return err;
        }
        if (idle) {
            ESP_LOGI(TAG, "IDLE_RC after %" PRId64 " us", esp_timer_get_time() - t0);
            return ESP_OK;
        }
        if ((esp_timer_get_time() - t0) > (int64_t)timeout_us) {
            ESP_LOGW(TAG, "IDLE_RC not reached within %" PRIu32 " us", timeout_us);
            return ESP_ERR_TIMEOUT;
        }
        esp_rom_delay_us(50);
    }
}

esp_err_t uwb_radio_check_pll(uint32_t *sys_status_out)
{
    const uint32_t status = dwt_read32bitreg(SYS_STATUS_ID);
    esp_err_t err = take_spi_err("read SYS_STATUS");
    if (err != ESP_OK) {
        return err;
    }
    if (sys_status_out != NULL) {
        *sys_status_out = status;
    }
    if ((status & SYS_STATUS_CP_LOCK_BIT_MASK) == 0) {
        ESP_LOGE(TAG, "PLL not locked: SYS_STATUS=0x%08" PRIX32 " (CP_LOCK=0)", status);
        return ESP_FAIL;
    }
    if (status & SYS_STATUS_PLL_HILO_BIT_MASK) {
        ESP_LOGE(TAG, "PLL HILO error: SYS_STATUS=0x%08" PRIX32, status);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t uwb_radio_configure_session_phy(uint8_t channel, uint8_t preamble_index)
{
    if (channel != 9 || preamble_index < 9 || preamble_index > 12) {
        ESP_LOGE(TAG, "unsupported Android PHY request: channel=%u preamble=%u (supported: ch9, preamble 9..12)",
                 (unsigned)channel, (unsigned)preamble_index);
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s_config.chan == channel && s_config.txCode == preamble_index &&
        s_config.rxCode == preamble_index) {
        return ESP_OK;
    }
    dwt_config_t next = s_config;
    next.chan = channel;
    next.txCode = preamble_index;
    next.rxCode = preamble_index;
    const int rc = dwt_configure(&next);
    esp_err_t err = take_spi_err("session dwt_configure");
    if (err != ESP_OK) return err;
    if (rc != DWT_SUCCESS) return ESP_FAIL;
    s_config = next;
    uint32_t status = 0;
    err = uwb_radio_check_pll(&status);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Android session PHY configured: channel=%u preamble=%u",
                 (unsigned)channel, (unsigned)preamble_index);
    }
    return err;
}

esp_err_t uwb_radio_sts_reload_iv(void)
{
    dwt_configurestsiv(&s_sts_iv);
    dwt_configurestsloadiv();
    return take_spi_err("STS IV reload");
}

esp_err_t uwb_radio_set_sts_mode(uint8_t sts_mode)
{
    dwt_configurestsmode(sts_mode);
    esp_err_t err = take_spi_err("dwt_configurestsmode");
    if (err == ESP_OK) {
        s_config.stsMode = sts_mode;
    }
    return err;
}

const dwt_config_t *uwb_radio_config(void)
{
    return &s_config;
}

/* Dump the registers that explain a dwt_configure() failure.
 *
 * In dw3000_device_api.cpp, "PLL LOCKING ERROR" (dwt_configure, ~line 1495) is printed ONLY when
 * SYS_STATUS.CP_LOCK (bit 1) is still 0 after MAX_RETRIES_FOR_PLL (6) polls spaced
 * DELAY_20uUSec (20 us) apart, i.e. a ~120 us + SPI-overhead window after
 * dwt_setdwstate(DWT_DW_IDLE). A PGF calibration failure prints "PGF CAL ERROR" instead.
 * After the dump, CP_LOCK is polled for a further 2 ms to show whether the PLL locks late
 * (window too short) or never locks (clock / config / supply problem). */
static void dump_configure_failure(void)
{
    const uint32_t sys_status = dwt_read32bitreg(SYS_STATUS_ID);
    const uint32_t chan_ctrl  = dwt_read32bitreg(CHAN_CTRL_ID);
    const uint32_t pll_cfg    = dwt_read32bitreg(PLL_CFG_ID);
    const uint32_t pll_cal    = dwt_read32bitreg(PLL_CAL_ID);
    const uint32_t xtal       = dwt_read32bitreg(XTAL_ID);
    const uint32_t clk_ctrl   = dwt_read32bitreg(CLK_CTRL_ID);
    const uint32_t seq_ctrl   = dwt_read32bitreg(SEQ_CTRL_ID);
    const uint32_t sys_state  = dwt_read32bitreg(SYS_STATE_LO_ID);
    esp_err_t err = take_spi_err("failure dump");

    printf("---- dwt_configure failure dump (SPI %" PRIu32 " Hz, SPI err %s) ----\n",
           dw3000_port_get_spi_rate(), esp_err_to_name(err));
    printf("  SYS_STATUS   (0x%05X) = 0x%08" PRIX32 "  CP_LOCK=%u PLL_HILO=%u RCINIT=%u SPIRDY=%u\n",
           (unsigned)SYS_STATUS_ID, sys_status,
           (unsigned)((sys_status & SYS_STATUS_CP_LOCK_BIT_MASK) != 0),
           (unsigned)((sys_status & SYS_STATUS_PLL_HILO_BIT_MASK) != 0),
           (unsigned)((sys_status & SYS_STATUS_RCINIT_BIT_MASK) != 0),
           (unsigned)((sys_status & SYS_STATUS_SPIRDY_BIT_MASK) != 0));
    printf("  CHAN_CTRL    (0x%05X) = 0x%08" PRIX32 "\n", (unsigned)CHAN_CTRL_ID, chan_ctrl);
    printf("  PLL_CFG      (0x%05X) = 0x%08" PRIX32 "  (expect low 16 = 0x%04X for ch9)\n",
           (unsigned)PLL_CFG_ID, pll_cfg, (unsigned)RF_PLL_CFG_CH9);
    printf("  PLL_CAL      (0x%05X) = 0x%08" PRIX32 "  (expect low 8 = 0x%02X)\n",
           (unsigned)PLL_CAL_ID, pll_cal, (unsigned)RF_PLL_CFG_LD);
    printf("  XTAL         (0x%05X) = 0x%08" PRIX32 "\n", (unsigned)XTAL_ID, xtal);
    printf("  CLK_CTRL     (0x%05X) = 0x%08" PRIX32 "\n", (unsigned)CLK_CTRL_ID, clk_ctrl);
    printf("  SEQ_CTRL     (0x%05X) = 0x%08" PRIX32 "\n", (unsigned)SEQ_CTRL_ID, seq_ctrl);
    printf("  SYS_STATE_LO (0x%05X) = 0x%08" PRIX32 "\n", (unsigned)SYS_STATE_LO_ID, sys_state);

    const int64_t t0 = esp_timer_get_time();
    int64_t locked_after = -1;
    while ((esp_timer_get_time() - t0) < 2000) {
        if (dwt_read8bitoffsetreg(SYS_STATUS_ID, 0) & SYS_STATUS_CP_LOCK_BIT_MASK) {
            locked_after = esp_timer_get_time() - t0;
            break;
        }
        esp_rom_delay_us(20);
    }
    (void)take_spi_err("late-lock probe");
    if (locked_after >= 0) {
        printf("  CP_LOCK set %" PRId64 " us AFTER dwt_configure gave up -> lock window too short\n",
               locked_after);
    } else {
        printf("  CP_LOCK still 0 after a further 2 ms -> PLL never locks (clock/config/supply)\n");
    }
    printf("------------------------------------------------------------\n");
    diag_flush();
}

/* Push everything printed so far out of the UART before continuing. fsync() on the console
 * VFS waits until the UART TX FIFO is empty, so lines are not lost if the board resets
 * (e.g. supply collapse) during the next step. */
static void diag_flush(void)
{
    fflush(stdout);
    (void)fsync(fileno(stdout));
}

/* LDO_TUNE / BIAS_TUNE report.
 * dwt_initialise() (dw3000_device_api.cpp:744-752) reads OTP words LDOTUNELO (0x04), LDOTUNEHI (0x05)
 * and BIAS_TUNE (0x0A, bits [20:16]) and, ONLY if all three are non-zero, calls
 * _dwt_prog_ldo_and_bias_tune() (api.cpp:634-638): it sets OTP_CFG LDO_KICK|BIAS_KICK (0x180) so the
 * hardware copies the OTP LDO tune into LDO_TUNE_LO/HI, and writes bias_tune into BIAS_CTRL[4:0].
 * If any OTP word is 0 the kick is skipped silently and the LDOs stay at reset defaults. */
static void print_ldo_bias_tune(void)
{
    uint32_t otp_lo = 0, otp_hi = 0, otp_bias = 0;
    dwt_otpread(UWB_OTP_LDOTUNELO_ADDRESS, &otp_lo, 1);
    dwt_otpread(UWB_OTP_LDOTUNEHI_ADDRESS, &otp_hi, 1);
    dwt_otpread(UWB_OTP_BIAS_TUNE_ADDRESS, &otp_bias, 1);
    const uint32_t reg_lo   = dwt_read32bitreg(LDO_TUNE_LO_ID);
    const uint32_t reg_hi   = dwt_read32bitreg(LDO_TUNE_HI_ID);
    const uint16_t reg_bias = dwt_read16bitoffsetreg(BIAS_CTRL_ID, 0);
    esp_err_t err = take_spi_err("LDO/BIAS read");
    const uint32_t bias_tune = (otp_bias >> 16) & BIAS_CTRL_BIAS_MASK;
    const bool kicked = (otp_lo != 0) && (otp_hi != 0) && (bias_tune != 0);
    printf("LDO/BIAS tune (SPI %s):\n", esp_err_to_name(err));
    printf("  OTP LDOTUNE_LO[0x04]=0x%08" PRIX32 "  LDOTUNE_HI[0x05]=0x%08" PRIX32
           "  BIAS_TUNE[0x0A]=0x%08" PRIX32 " (bias=0x%02" PRIX32 ")\n", otp_lo, otp_hi, otp_bias, bias_tune);
    printf("  -> dwt_initialise %s the LDO/BIAS kick\n", kicked ? "APPLIED" : "SKIPPED (an OTP word is 0)");
    printf("  REG LDO_TUNE_LO=0x%08" PRIX32 "  LDO_TUNE_HI=0x%08" PRIX32 "  BIAS_CTRL=0x%04X (bias=0x%02X)\n",
           reg_lo, reg_hi, (unsigned)reg_bias, (unsigned)(reg_bias & BIAS_CTRL_BIAS_MASK));
    diag_flush();
}

esp_err_t uwb_radio_init(void)
{
    esp_err_t err;

    /* 1. SPI at 2 MHz for the whole bring-up (reset, initialise, configure, txrf). */
    port_set_dw_ic_spi_slowrate();
    err = take_spi_err("port_set_dw_ic_spi_slowrate");
    if (err != ESP_OK) {
        return err;
    }

    /* 2. Reset (GPIO 12 -> Q1, active-high: HIGH 5 ms, LOW, wait 5 ms; then 500 ms, dwt_softreset,
     *    500 ms = "Strategy 4"), IDLE_RC, and
     *    DEV_ID == 0xDECA0302 BEFORE dwt_initialise(). On mismatch: log, and retry reset + read
     *    every DW3000_DEVID_RETRY_MS (1 s) forever, so the J11 / UWB1 connector can be reseated
     *    live. The bus diagnosis is printed on the first failure and every 10th after that.
     *    Note: wait_idle_rc() alone cannot catch a dead bus (all-ones MISO reads RCINIT=1). */
    {
        uint32_t attempt = 0;
        for (;;) {
            attempt++;
            /* Strategy 4: Q1 pulse (GPIO 12 HIGH 5 ms, then LOW), 500 ms, soft reset, 500 ms. */
            reset_DWIC();
            err = take_spi_err("reset_DWIC");
            if (err != ESP_OK) {
                return err;
            }
            vTaskDelay(pdMS_TO_TICKS(DW3000_BOOT_SETTLE_MS));
            dwt_softreset();
            err = take_spi_err("dwt_softreset");
            if (err != ESP_OK) {
                return err;
            }
            vTaskDelay(pdMS_TO_TICKS(DW3000_SOFTRESET_SETTLE_MS));
            err = wait_idle_rc(DW3000_IDLE_RC_TIMEOUT_US);
            if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
                return err;
            }
            const uint32_t dev_id = dwt_readdevid();
            err = take_spi_err("dwt_readdevid");
            if (err != ESP_OK) {
                return err;
            }
            if (dev_id == DWT_C0_DEV_ID) {
                printf("Reset attempt %" PRIu32 ": DEV_ID = 0x%08" PRIX32 " @ %" PRIu32 " Hz -> OK\n",
                       attempt, dev_id, dw3000_port_get_spi_rate());
                break;
            }
            printf("Reset attempt %" PRIu32 ": DEV_ID = 0x%08" PRIX32 " @ %" PRIu32
                   " Hz -> MISMATCH, retrying in %u ms\n",
                   attempt, dev_id, dw3000_port_get_spi_rate(), (unsigned)DW3000_DEVID_RETRY_MS);

            if (attempt == 1 || (attempt % 10) == 0) {
                dw3000_bus_diag_t d = {};
                esp_err_t derr = dw3000_port_bus_diag(&d);
                printf("---- DW3000 bus diagnosis (%s) ----\n", esp_err_to_name(derr));
                printf("  RST  GPIO%d (Q1 gate) at release : %d %s\n", (int)DW3000_PIN_RST, d.rst_level,
                       d.rst_level != DW3000_RST_RELEASE_LEVEL ? "<- not at release level: Q1 may be holding UWB_RSTN LOW" : "(Q1 off)");
                printf("  CS   GPIO%d pad while driven HIGH : %d %s\n", (int)DW3000_PIN_CS, d.cs_level,
                       d.cs_level == 0 ? "<- held LOW (short / wrong pin)" : "");
                printf("  SD_CS GPIO%d                      : %d (must be 1)\n", (int)DW3000_PIN_SD_CS,
                       gpio_get_level(DW3000_PIN_SD_CS));
                printf("  IRQ  GPIO%d level                 : %d\n", (int)DW3000_PIN_IRQ, d.irq_level);
                printf("  DEV_ID with MISO pull-up         : 0x%08" PRIX32 "\n", d.id_miso_pullup);
                printf("  DEV_ID with MISO pull-down       : 0x%08" PRIX32 "\n", d.id_miso_pulldown);
                if (d.id_miso_pullup != d.id_miso_pulldown) {
                    printf("  => MISO follows the ESP32 pull: nobody is driving MISO (DW3000 not selected/powered).\n");
                } else if (d.id_miso_pullup == 0xFFFFFFFFUL) {
                    printf("  => MISO held HIGH against the pull-down: some device is actively driving it\n"
                           "     (another chip selected on the bus, or MISO shorted to 3.3 V).\n");
                } else if (d.id_miso_pullup == 0x00000000UL) {
                    printf("  => MISO held LOW against the pull-up: driven low or shorted to GND.\n");
                } else {
                    printf("  => MISO is driven but the value is wrong: check SCK/MOSI wiring and SPI mode.\n");
                }
                printf("--------------------------------------\n");
            }
            /* Bring-up only (not a ranging round): block the task so the bus stays idle. */
            vTaskDelay(pdMS_TO_TICKS(DW3000_DEVID_RETRY_MS));
        }
    }

    /* 3. dwt_initialise at 2 MHz (reads OTP: LDO/BIAS tune, DGC, XTAL trim). */
    int rc = dwt_initialise(DWT_DW_INIT);
    err = take_spi_err("dwt_initialise");
    if (err != ESP_OK) {
        return err;
    }
    if (rc != DWT_SUCCESS) {
        ESP_LOGE(TAG, "dwt_initialise(DWT_DW_INIT) returned %d", rc);
        return ESP_FAIL;
    }

    /* 3b. XTAL trim. dwt_initialise() already writes OTP XTRIM (addr 0x1E) to XTAL (0x09:0x14), or 0x2E
     *     if OTP reads 0 (dw3000_device_api.cpp:794-800, prints "XTRIM OTP READ FAIL"). Re-check the
     *     register and force the mid-range value if it is 0 or outside the 6-bit trim range. */
    {
        uint32_t otp_xtrim = 0;
        dwt_otpread(UWB_OTP_XTRIM_ADDRESS, &otp_xtrim, 1);
        const uint8_t xtal_reg = dwt_read8bitoffsetreg(XTAL_ID, 0);
        err = take_spi_err("XTAL trim read");
        if (err != ESP_OK) {
            return err;
        }
        const uint8_t trim = xtal_reg & XTAL_XTAL_TRIM_BIT_MASK;
        if (trim == 0 || trim > XTAL_TRIM_BIT_MASK) {
            dwt_setxtaltrim(UWB_DEFAULT_XTAL_TRIM);
            err = take_spi_err("dwt_setxtaltrim");
            if (err != ESP_OK) {
                return err;
            }
            printf("XTAL trim: OTP=0x%02" PRIX32 ", reg=0x%02X invalid -> forced 0x%02X\n",
                   otp_xtrim & 0x7FU, (unsigned)xtal_reg, (unsigned)UWB_DEFAULT_XTAL_TRIM);
        } else {
            printf("XTAL trim: OTP=0x%02" PRIX32 ", reg=0x%02X (in use)\n", otp_xtrim & 0x7FU, (unsigned)xtal_reg);
        }
    }

    print_ldo_bias_tune();

    /* 3c. Let the 3.3 V rail settle between LDO start-up and the PLL current step.
     *     Bring-up only, not a ranging round. */
    vTaskDelay(pdMS_TO_TICKS(UWB_SETTLE_AFTER_INIT_MS));

    /* 4. RF configuration, still at 2 MHz. dwt_configure() polls CP_LOCK and returns DWT_ERROR
     *    ("PLL LOCKING ERROR") or the PGF calibration result. */
    rc = dwt_configure(&s_config);
    err = take_spi_err("dwt_configure");
    if (err != ESP_OK) {
        return err;
    }
    if (rc != DWT_SUCCESS) {
        ESP_LOGE(TAG, "dwt_configure(ch%u) returned %d at %" PRIu32 " Hz", (unsigned)s_config.chan, rc,
                 dw3000_port_get_spi_rate());
        dump_configure_failure();
        print_ldo_bias_tune();

        /* Stop the failed lock attempt before anything else: dwt_setdwstate(DWT_DW_IDLE) left
         * SEQ_CTRL.AINIT2IDLE set (api.cpp:824), so the sequencer keeps trying to move to the PLL.
         * DWT_DW_IDLE_RC clears it and forces the RC clock (api.cpp:826-835). */
        dwt_setdwstate(DWT_DW_IDLE_RC);
        err = take_spi_err("dwt_setdwstate(IDLE_RC)");
        if (err != ESP_OK) {
            return err;
        }
        printf("Back in IDLE_RC: SEQ_CTRL=0x%08" PRIX32 " SYS_STATE_LO=0x%08" PRIX32 "\n",
               dwt_read32bitreg(SEQ_CTRL_ID), dwt_read32bitreg(SYS_STATE_LO_ID));
        diag_flush();

        /* Diagnostic only: same config on channel 5 (6.4896 GHz) to tell a ch9-specific PLL
         * problem from a general one. Phase 2 still fails; CONFIG_ID_1 requires channel 9. */
        dwt_config_t ch5 = s_config;
        ch5.chan = 5;
        printf("---- Fallback test: dwt_configure on channel 5 (diagnostic) ----\n");
        diag_flush();
        vTaskDelay(pdMS_TO_TICKS(UWB_SETTLE_AFTER_INIT_MS));
        const int rc5 = dwt_configure(&ch5);
        err = take_spi_err("dwt_configure(ch5)");
        if (err != ESP_OK) {
            return err;
        }
        if (rc5 == DWT_SUCCESS) {
            printf("  Channel 5: PLL LOCKED -> problem is specific to channel 9 (8 GHz VCO range / ch9 supply)\n");
        } else {
            printf("  Channel 5: PLL also FAILED (rc %d) -> general PLL / supply / clock problem\n", rc5);
            dump_configure_failure();
        }
        printf("---------------------------------------------------------------\n");
        diag_flush();
        return ESP_FAIL;
    }

    uint32_t status = 0;
    err = uwb_radio_check_pll(&status);
    if (err != ESP_OK) {
        dump_configure_failure();
        return err;
    }
    ESP_LOGI(TAG, "PLL locked, SYS_STATUS=0x%08" PRIX32, status);

    /* 5. TX spectrum, still at 2 MHz. */
    dwt_configuretxrf(&s_txconfig);
    err = take_spi_err("dwt_configuretxrf");
    if (err != ESP_OK) {
        return err;
    }

    /* 6. Only now: SPI to 20 MHz. */
    port_set_dw_ic_spi_fastrate();
    err = take_spi_err("port_set_dw_ic_spi_fastrate");
    if (err != ESP_OK) {
        return err;
    }

    /* 7. Static STS key + IV, then load the IV into the STS generator. */
    dwt_configurestskey(&s_sts_key);
    err = take_spi_err("dwt_configurestskey");
    if (err != ESP_OK) {
        return err;
    }
    err = uwb_radio_sts_reload_iv();
    if (err != ESP_OK) {
        return err;
    }

    /* 8. Re-check PLL after everything is configured (at 20 MHz). */
    err = uwb_radio_check_pll(&status);
    if (err != ESP_OK) {
        return err;
    }

    printf("UWB radio ready: ch%u, PLEN64/PAC8, code %u/%u, SFD 4z, 6.8 Mb/s, PHR std, "
           "STS mode 0x%X len64, PDOA off, SPI %" PRIu32 " Hz\n",
           (unsigned)s_config.chan, (unsigned)s_config.txCode, (unsigned)s_config.rxCode,
           (unsigned)s_config.stsMode, dw3000_port_get_spi_rate());
    return ESP_OK;
}

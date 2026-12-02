/*
 * uwb_radio_init.h  --  Phase 2: DW3000 radio bring-up for Android Jetpack UWB CONFIG_ID_1
 *
 * RF parameters are the FiraOpenSessionParams.Builder defaults (FiraOpenSessionParams.java:750-778),
 * which is what CONFIG_ID_1 (unicast DS-TWR, deferred, static STS) leaves untouched:
 *
 *   FiRa parameter (FiraParams.java)            value                 -> dwt_config_t field
 *   ------------------------------------------  --------------------  ------------------------------
 *   mChannelNumber      UWB_CHANNEL_9           9 (7987.2 MHz)        chan           = 9
 *   mPreambleCodeIndex  UWB_PREAMBLE_CODE_INDEX_10  10                txCode/rxCode  = 10
 *   mPrfMode            PRF_MODE_BPRF           BPRF (64 MHz codes 9-12)  (implied by code 10)
 *   mPreambleDuration   PREAMBLE_DURATION_T64_SYMBOLS                 txPreambLength = DWT_PLEN_64
 *                                                                     rxPAC          = DWT_PAC8
 *   mSfdId              SFD_ID_VALUE_2          4z 8-symbol SFD       sfdType        = DWT_SFD_IEEE_4Z (3)
 *   mPsduDataRate       PSDU_DATA_RATE_6M81     6.81 Mb/s             dataRate       = DWT_BR_6M8
 *   mBprfPhrDataRate    BPRF_PHR_DATA_RATE_850K PHR at 850 kb/s       phrRate        = DWT_PHRRATE_STD
 *   (PSDU <= 127 B)                                                   phrMode        = DWT_PHRMODE_STD
 *   mStsConfig          STS_CONFIG_STATIC       static STS            key/IV loaded below
 *   mStsSegmentCount    STS_SEGMENT_COUNT_VALUE_1   1 segment
 *   mStsLength          STS_LENGTH_64_SYMBOLS   64 symbols            stsLength      = DWT_STS_LEN_64
 *   mFcsType            MAC_FCS_TYPE_CRC_16     2-byte FCS            (DW3000 default CRC-16)
 *   (no AoA in Phase 2)                                               pdoaMode       = DWT_PDOA_M0
 *   mRframeConfig       RFRAME_CONFIG_SP3       see note              stsMode        = DWT_STS_MODE_1 (Phase 2)
 *
 * RFRAME note: CONFIG_ID_1 ranging frames are SP3 (STS, no PHR/payload) = DWT_STS_MODE_ND (0x3).
 * An SP3 frame cannot carry bytes, so the Phase 2 test frames use SP1 = DWT_STS_MODE_1 (0x1,
 * STS between SFD and PHR, payload present). Everything else is identical. Phase 4 switches the
 * ranging frames to DWT_STS_MODE_ND via uwb_radio_set_sts_mode().
 * DWT_STS_MODE_SDC (0x8) is NOT used: SDC ignores the key, which is not FiRa static STS.
 */

#ifndef UWB_RADIO_INIT_H_
#define UWB_RADIO_INIT_H_

#include <stdint.h>
#include "esp_err.h"
#include "dw3000_device_api.h"

/* 2-byte FCS (MAC_FCS_TYPE_CRC_16), included in the length given to dwt_writetxfctrl(). */
#define UWB_FCS_LEN            2u

/* Interrupt sources the Phase 2 test enables (SYS_ENABLE). CPERR and CIAERR are deliberately not
 * enabled as separate IRQ sources: they are reported in dwt_cb_data_t.rx_flags with the frame. */
#define UWB_RADIO_IRQ_MASK     (DWT_INT_TFRS | DWT_INT_RFCG | DWT_INT_RPHE | DWT_INT_RFCE | \
                                DWT_INT_RFSL | DWT_INT_SFDT | DWT_INT_ARFE | DWT_INT_RFTO | DWT_INT_RXPTO)

/* Full bring-up, in this order:
 *   hard reset (GPIO 12) -> wait IDLE_RC -> dwt_initialise(DWT_DW_INIT) @ 2 MHz -> SPI 20 MHz ->
 *   dwt_configure(CONFIG_ID_1) -> verify SYS_STATUS.CP_LOCK and no PLL_HILO ->
 *   dwt_configuretxrf -> dwt_configurestskey / dwt_configurestsiv / dwt_configurestsloadiv.
 * Must run in the Core 1 UWB task (uses the SPI port; busy-waits only). */
esp_err_t uwb_radio_init(void);
/* Apply Android session channel/preamble before ranging; this integration currently supports ch9. */
esp_err_t uwb_radio_configure_session_phy(uint8_t channel, uint8_t preamble_index);

/* Re-write the STS IV and reload it (dwt_configurestsiv + dwt_configurestsloadiv).
 * The DW3000 advances the STS counter every frame; Phase 2 reloads the same IV on both sides
 * before every frame so TX and RX STS stay aligned even if frames are missed. */
esp_err_t uwb_radio_sts_reload_iv(void);

/* Switch STS packet structure (e.g. DWT_STS_MODE_ND for SP3 ranging frames in Phase 4). */
esp_err_t uwb_radio_set_sts_mode(uint8_t sts_mode);

/* Read SYS_STATUS and check the PLL is locked (CP_LOCK=1) with no PLL_HILO error. */
esp_err_t uwb_radio_check_pll(uint32_t *sys_status_out);

/* The active configuration (read-only view). */
const dwt_config_t *uwb_radio_config(void);

#endif /* UWB_RADIO_INIT_H_ */

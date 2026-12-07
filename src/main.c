/*
 * esp32-bare-lora — Bare ESP32-S3 2.4 GHz LoRa CSS Transceiver (TX + RX)
 * NO SX1262, NO SX1280, NO SDR — uses ONLY the ESP32-S3 built-in 2.4 GHz Wi-Fi ADC/DAC SRAM bypass!
 *
 * Waveform: Standard LoRa CSS (SF5, M=32, BW=2.0 MHz, T_sym=16 us):
 *   4 Preamble upchirps + 2 SFD downchirps + 18 Data symbols (9B payload + CRC-16) = 24 symbols = 384 us!
 *   Fits 100% gap-free inside ESP32-S3's 16,128-sample @ 40 Msps TX SRAM aperture (0x3fcd0000)
 *   AND inside ESP32-S3's 16,380-sample @ 16 Msps (1,024 us) RX SRAM capture!
 *
 * Based on the ESP32-S3 RF SRAM register paths documented by ESPARGOS/esp-sdr and whstudio123/esp32-iq-tx.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_phy_cert_test.h"
#include "esp_phy_init.h"
#include "esp_private/periph_ctrl.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/periph_defs.h"
#include "soc/soc.h"

/* Reserve 64 KiB RF SRAM aperture at 0x3fcd0000 out of ESP-IDF heap/BSS */
#define RF_SRAM_BASE   0x3fcd0000u
#define RF_SRAM_END    0x3fce0000u
#define REG_SRAM_OWNER 0x600c101cu
#define REG_ADC_CTRL   0x60033d5cu
#define REG_PLAY_CTRL  0x60033d64u
#define REG_ADC_PACK   0x60033d90u

SOC_RESERVE_MEMORY_REGION(RF_SRAM_BASE, RF_SRAM_END, esp32s3_rf_sram_aperture);

/* Vendor PHY / ROM functions from libphy.a & librftest.a */
extern void rom_pbus_debugmode(void);
extern void rom_pbus_workmode(void);
extern void rom_pbus_xpd_tx_on(unsigned, unsigned);
extern void rom_pbus_xpd_tx_off(void);
extern void rom_pbus_xpd_rx_on(unsigned);
extern void rom_pbus_xpd_rx_off(void);
extern void rom_set_txclk_en(unsigned);
extern void rom_set_rxclk_en(unsigned);
extern void rom_dac_rate_set(unsigned);
extern void rom_loopback_mode_en(unsigned);
extern void rom_set_loopback_gain(unsigned, unsigned, unsigned);
extern void force_txon_mode(unsigned, unsigned, unsigned);
extern void force_rx_gain(unsigned, unsigned, unsigned);
extern void stop_tx_tone(unsigned);
extern void set_chanfreq(unsigned, unsigned);
extern void set_rf_freq_offset(unsigned, unsigned, int);

/* Required stub for librftest.a */
int cmd_parse(char *cmd, char *name, int *argc, char **argv) {
    (void)cmd; (void)name; (void)argc; (void)argv;
    return -1;
}

static uint32_t g_owner_idle = 0;
typedef enum { RF_MODE_NONE = 0, RF_MODE_RX = 1, RF_MODE_TX = 2 } rf_mode_t;
static rf_mode_t g_rf_mode = RF_MODE_NONE;
static bool g_wifi_inited = false;

static inline void mem_fence(void) {
    __asm__ volatile("memw" ::: "memory");
}

/* -------------------- LoRa CSS PHY (SF5, M=32, BW=2.0 MHz) -------------------- */
#define LORA_M          32
#define LORA_N_PRE      4
#define LORA_N_SFD      2
#define LORA_N_DATA     18
#define LORA_N_SYMS     (LORA_N_PRE + LORA_N_SFD + LORA_N_DATA) /* 24 symbols */
#define TX_SPS_PER_SYM  640  /* 16 us @ 40 Msps -> 24 * 640 = 15,360 samples (div by 256!) */
#define TX_TOTAL_SAMP   (LORA_N_SYMS * TX_SPS_PER_SYM)
#define RX_CAPTURE_N    16380u /* 1,023.75 us @ 16 Msps */
#define RX_DECIM_N      (RX_CAPTURE_N / 8u) /* 2,047 samples @ 2.0 Msps (32 samp/sym!) */

static uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void encode_payload9_to_syms18(const uint8_t msg9[9], uint8_t syms[LORA_N_DATA]) {
    uint8_t buf11[11];
    memcpy(buf11, msg9, 9);
    uint16_t crc = crc16_ccitt(msg9, 9);
    buf11[9]  = (uint8_t)(crc >> 8);
    buf11[10] = (uint8_t)(crc & 0xFFu);

    /* Pack 88 bits + 2 zero bits = 90 bits -> 18 x 5-bit LoRa symbols (with simple whitening XOR) */
    static const uint8_t WHITEN[18] = {13, 27, 5, 19, 2, 30, 11, 22, 9, 17, 29, 4, 15, 25, 7, 21, 10, 18};
    for (int s = 0; s < LORA_N_DATA; s++) {
        uint8_t v = 0;
        for (int b = 0; b < 5; b++) {
            int bit_idx = s * 5 + b;
            uint8_t bit = (bit_idx < 88) ? (uint8_t)((buf11[bit_idx >> 3] >> (7 - (bit_idx & 7))) & 1u) : 0u;
            v = (uint8_t)((v << 1) | bit);
        }
        syms[s] = (uint8_t)((v ^ WHITEN[s]) & 31u);
    }
}

static bool decode_syms18_to_payload9(const uint8_t syms[LORA_N_DATA], uint8_t out9[9]) {
    static const uint8_t WHITEN[18] = {13, 27, 5, 19, 2, 30, 11, 22, 9, 17, 29, 4, 15, 25, 7, 21, 10, 18};
    uint8_t buf11[11];
    memset(buf11, 0, sizeof(buf11));
    for (int s = 0; s < LORA_N_DATA; s++) {
        uint8_t v = (uint8_t)((syms[s] ^ WHITEN[s]) & 31u);
        for (int b = 0; b < 5; b++) {
            int bit_idx = s * 5 + b;
            if (bit_idx < 88 && ((v >> (4 - b)) & 1u)) {
                buf11[bit_idx >> 3] |= (uint8_t)(1u << (7 - (bit_idx & 7)));
            }
        }
    }
    uint16_t rx_crc = (uint16_t)(((uint16_t)buf11[9] << 8) | buf11[10]);
    if (crc16_ccitt(buf11, 9) != rx_crc) return false;
    memcpy(out9, buf11, 9);
    return true;
}

static inline uint32_t pack_iq10(float i_val, float q_val) {
    int32_t ii = (int32_t)lrintf(i_val);
    int32_t qq = (int32_t)lrintf(q_val);
    if (ii > 511) ii = 511; else if (ii < -512) ii = -512;
    if (qq > 511) qq = 511; else if (qq < -512) qq = -512;
    return ((uint32_t)(ii & 0x3FF)) | (((uint32_t)(qq & 0x3FF)) << 10);
}

/* Synthesize 24-symbol SF5/BW2MHz LoRa CSS packet directly into 0x3fcd0000 @ 40 Msps */
static void synthesize_lora_sram_tx(const uint8_t msg9[9]) {
    uint8_t data_syms[LORA_N_DATA];
    encode_payload9_to_syms18(msg9, data_syms);

    REG_WRITE(REG_SRAM_OWNER, g_owner_idle);
    mem_fence();

    volatile uint32_t *dst = (volatile uint32_t *)RF_SRAM_BASE;
    const float fs = 40e6f;
    const float bw = 2.0e6f;
    const float two_pi = 6.28318530718f;
    const float amp = 180.0f;
    float phase = 0.0f;
    size_t idx = 0;

    for (int sym_i = 0; sym_i < LORA_N_SYMS; sym_i++) {
        bool is_down = (sym_i >= LORA_N_PRE && sym_i < LORA_N_PRE + LORA_N_SFD);
        int s_val = (sym_i < LORA_N_PRE) ? 0 : (is_down ? 0 : (int)data_syms[sym_i - LORA_N_PRE - LORA_N_SFD]);
        float s_frac = (float)s_val / (float)LORA_M;

        for (int n = 0; n < TX_SPS_PER_SYM; n++) {
            float u = (float)n / (float)TX_SPS_PER_SYM;
            float f_inst;
            if (is_down) {
                f_inst = bw * (0.5f - u);
            } else {
                float p = u + s_frac;
                if (p >= 1.0f) p -= 1.0f;
                f_inst = bw * (p - 0.5f);
            }
            phase += two_pi * (f_inst / fs);
            if (phase > 3.14159265f) phase -= two_pi;
            else if (phase < -3.14159265f) phase += two_pi;
            dst[idx++] = pack_iq10(amp * cosf(phase), amp * sinf(phase));
        }
    }
    mem_fence();
}

/* -------------------- ESP32-S3 RF Bring-Up / Stop / TX / RX -------------------- */

/* Synthesize pure +500 kHz complex tone into 0x3fcd0000 @ 40 Msps (for SRAM DAC verification) */
static void synthesize_sram_tone_500k(void) {
    REG_WRITE(REG_SRAM_OWNER, g_owner_idle);
    mem_fence();
    volatile uint32_t *dst = (volatile uint32_t *)RF_SRAM_BASE;
    const float two_pi = 6.28318530718f;
    for (size_t n = 0; n < TX_TOTAL_SAMP; n++) {
        float ph = two_pi * (500e3f / 40e6f) * (float)n;
        dst[n] = pack_iq10(180.0f * cosf(ph), 180.0f * sinf(ph));
    }
    mem_fence();
}

static void rf_stop_tx_regs(void) {
    REG_WRITE(REG_PLAY_CTRL, 0);
    REG_WRITE(REG_ADC_CTRL, 0);
    stop_tx_tone(0);
    force_txon_mode(0, 0, 0);
    rom_loopback_mode_en(0);
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_off();
    rom_set_txclk_en(0);
    rom_set_rxclk_en(0);
    rom_pbus_workmode();
    REG_WRITE(REG_SRAM_OWNER, g_owner_idle);
    mem_fence();
}

static void rf_enter_rx_mode(void) {
    if (g_rf_mode == RF_MODE_RX) return;
    if (g_rf_mode == RF_MODE_TX) {
        rf_stop_tx_regs();
    }
    if (!g_wifi_inited) {
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        cfg.nvs_enable = false;
        cfg.static_rx_buf_num = 4;
        cfg.dynamic_rx_buf_num = 8;
        cfg.dynamic_tx_buf_num = 8;
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));
        ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());
        ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
        ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
        ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
        g_wifi_inited = true;
    }
    g_owner_idle = REG_READ(REG_SRAM_OWNER) & ~15u;
    g_rf_mode = RF_MODE_RX;
}

static void rf_enter_tx_mode(void) {
    if (g_rf_mode == RF_MODE_TX) return;
    if (g_wifi_inited) {
        esp_wifi_set_promiscuous(false);
        esp_wifi_stop();
        esp_wifi_deinit();
        g_wifi_inited = false;
    } else {
        /* Exact esp32-iq-tx one-time Wi-Fi bringup & deinit before rftest */
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        cfg.nvs_enable = false;
        cfg.static_rx_buf_num = 4;
        cfg.dynamic_rx_buf_num = 8;
        cfg.dynamic_tx_buf_num = 8;
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));
        ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());
        ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
        ESP_ERROR_CHECK(esp_wifi_stop());
        ESP_ERROR_CHECK(esp_wifi_deinit());
    }
    esp_wifi_power_domain_on();
    periph_module_enable(PERIPH_WIFI_MODULE);
    esp_phy_enable(PHY_MODEM_WIFI);
    esp_phy_rftest_config(1);
    esp_phy_rftest_init();
    esp_phy_tx_contin_en(false);
    esp_phy_cbw40m_en(false);
    g_owner_idle = REG_READ(REG_SRAM_OWNER) & ~15u;
    rf_stop_tx_regs();
    g_rf_mode = RF_MODE_TX;
}

static void rf_init_once(void) {
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    /* Defer RX or TX init until first command so TX can boot 100% virgin like esp32-iq-tx! */
}

static unsigned nearest_wifi_ch(unsigned mhz) {
    if (mhz <= 2412) return 1;
    if (mhz >= 2472) return 13;
    return (mhz - 2412 + 2) / 5 + 1;
}

static bool is_std_wifi_mhz(unsigned mhz) {
    return (mhz >= 2412 && mhz <= 2472 && (mhz - 2412) % 5 == 0) || mhz == 2484;
}

static void tune_arbitrary_mhz(unsigned mhz) {
    bool is_std = is_std_wifi_mhz(mhz);
    set_chanfreq(is_std ? mhz : 2412, 0);
    if (!is_std) {
        set_rf_freq_offset(0, mhz, 0);
    }
}

static void rf_tx_cw_tone(unsigned ch, unsigned dur_ms, unsigned backoff_qdb) {
    rf_enter_tx_mode();
    rf_stop_tx_regs();
    esp_phy_wifi_tx_tone(1, ch, backoff_qdb);
    vTaskDelay(pdMS_TO_TICKS(dur_ms));
    esp_phy_wifi_tx_tone(0, ch, backoff_qdb);
    rf_stop_tx_regs();
}

static void rf_tx_wifi_ap_test(unsigned ch, unsigned dur_ms) {
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.nvs_enable = false;
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    wifi_config_t ap = {0};
    strcpy((char *)ap.ap.ssid, "BARE_LORA_TEST");
    ap.ap.ssid_len = strlen("BARE_LORA_TEST");
    ap.ap.channel = (uint8_t)ch;
    ap.ap.max_connection = 1;
    ap.ap.beacon_interval = 100;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());
    vTaskDelay(pdMS_TO_TICKS(dur_ms));
    esp_wifi_stop();
    esp_wifi_deinit();
}

static void rf_tx_sram_play(unsigned freq_mhz, unsigned dur_ms, unsigned backoff_qdb) {
    unsigned ch = nearest_wifi_ch(freq_mhz);
    unsigned dac_clock = 1; /* 1 = 40 Msps */
    /* Exact whstudio123/esp32-iq-tx/firmware/src/targets/esp32s3.c sequence */
    set_chanfreq(2412 + 5 * (ch - 1), 0);
    stop_tx_tone(0);
    rom_pbus_debugmode();
    rom_set_txclk_en(1);
    rom_dac_rate_set(dac_clock);
    rom_pbus_xpd_tx_on(0, 128);
    rom_set_rxclk_en(1);
    rom_set_loopback_gain(0, 0x104, 128);
    rom_loopback_mode_en(1);
    force_txon_mode(1, 0, 10);
    esp_rom_delay_us(20);
    rom_loopback_mode_en(0);

    esp_phy_wifi_tx_tone(1, ch, backoff_qdb);
    /* Only nudge PLL offset if user requested a non-Wi-Fi frequency (never call set_chanfreq here!) */
    if (!is_std_wifi_mhz(freq_mhz)) {
        set_rf_freq_offset(0, freq_mhz, 0);
    }

    rom_set_txclk_en(1);
    rom_set_rxclk_en(0);
    rom_dac_rate_set(dac_clock);

    /* Essential: disable all 3 internal NCO tone generators so SRAM IQ drives the DAC! */
    uint32_t nco0 = REG_READ(0x60006040), nco1 = REG_READ(0x60006044), nco2 = REG_READ(0x6000604c);
    REG_CLR_BIT(0x60006040, BIT(18));
    REG_CLR_BIT(0x60006044, BIT(18));
    REG_CLR_BIT(0x6000604c, BIT(18));

    REG_WRITE(REG_ADC_CTRL, 0);
    REG_WRITE(REG_PLAY_CTRL, 0);
    REG_WRITE(REG_SRAM_OWNER, g_owner_idle | 4u);

    uint32_t count = TX_TOTAL_SAMP; /* 15,360 samples (div by 256) */
    uint32_t ctrl = count | ((count & 255u) << 20) | BIT(19); /* BIT(19) = hardware loop */
    REG_WRITE(REG_PLAY_CTRL, ctrl);
    mem_fence();
    REG_WRITE(REG_PLAY_CTRL, ctrl | BIT(31));
    mem_fence();
    uint32_t play_rb = REG_READ(REG_PLAY_CTRL);
    printf("TX_PLAY_REG=0x%08lx owner=0x%08lx nco=%08lx/%08lx/%08lx ch=%u backoff=%u\n",
           (unsigned long)play_rb, (unsigned long)REG_READ(REG_SRAM_OWNER),
           (unsigned long)nco0, (unsigned long)nco1, (unsigned long)nco2, ch, backoff_qdb);
    fflush(stdout);

    vTaskDelay(pdMS_TO_TICKS(dur_ms));
    rf_stop_tx_regs();
}

static void rf_tx_lora_burst(unsigned freq_mhz, const uint8_t msg9[9], unsigned dur_ms, unsigned backoff_qdb) {
    rf_enter_tx_mode();
    rf_stop_tx_regs();
    synthesize_lora_sram_tx(msg9);
    rf_tx_sram_play(freq_mhz, dur_ms, backoff_qdb);
}

/* -------------------- Bare-ESP32-S3 On-Chip 2.4 GHz LoRa CSS Receiver -------------------- */

static float g_rx_i[RX_DECIM_N];
static float g_rx_q[RX_DECIM_N];
static float g_up_i[LORA_M], g_up_q[LORA_M];
static float g_dn_i[LORA_M], g_dn_q[LORA_M];
static float g_cos32[LORA_M], g_sin32[LORA_M];

static void init_ref_chirps(void) {
    /* Reference SF5 upchirp & downchirp at 1x sample rate (Fs = BW = 2.0 MHz, 32 samples) */
    const float two_pi = 6.28318530718f;
    float ph_up = 0.0f, ph_dn = 0.0f;
    for (int n = 0; n < LORA_M; n++) {
        float u = (float)n / (float)LORA_M;
        ph_up += two_pi * (u - 0.5f);
        ph_dn += two_pi * (0.5f - u);
        g_up_i[n] = cosf(ph_up); g_up_q[n] = sinf(ph_up);
        g_dn_i[n] = cosf(ph_dn); g_dn_q[n] = sinf(ph_dn);
        float ang = -two_pi * (float)n / (float)LORA_M;
        g_cos32[n] = cosf(ang);
        g_sin32[n] = sinf(ang);
    }
}

static bool rf_rx_prepare(unsigned freq_mhz, unsigned gain_code) {
    rf_enter_rx_mode();
    tune_arbitrary_mhz(freq_mhz);
    stop_tx_tone(1);
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    esp_rom_delay_us(3000);
    force_rx_gain(1, gain_code, 0);
    return true;
}

static bool rf_rx_capture_16msps(void) {
    volatile uint32_t *buf = (volatile uint32_t *)RF_SRAM_BASE;
    for (unsigned j = 0; j < RX_CAPTURE_N; j++) buf[j] = 0xa5a0055au;
    uint32_t owner = REG_READ(REG_SRAM_OWNER);
    int64_t t0 = esp_timer_get_time();

    REG_WRITE(REG_ADC_CTRL, 0);
    REG_WRITE(REG_ADC_PACK, 0u | (1u << 6) | (2u << 12) | (3u << 18));
    REG_WRITE(REG_SRAM_OWNER, (owner & ~15u) | 4u);
    /* bit16 = 16 Msps native hardware path */
    uint32_t ctrl = 0x80000000u | (1u << 16) | RX_CAPTURE_N;
    REG_WRITE(REG_ADC_CTRL, ctrl);
    REG_WRITE(REG_ADC_CTRL, ctrl | (1u << 19));
    REG_WRITE(REG_ADC_CTRL, ctrl);
    while (!(REG_READ(REG_ADC_CTRL) & (1u << 18)) && (esp_timer_get_time() - t0) < 25000) {}
    bool ok = (REG_READ(REG_ADC_CTRL) & (1u << 18)) != 0;
    REG_WRITE(REG_ADC_CTRL, 0);
    REG_WRITE(REG_SRAM_OWNER, owner);
    mem_fence();
    if (!ok) return false;
    if (buf[0] == 0xa5a0055au && buf[100] == 0xa5a0055au) return false;

    /* Decimate 16 Msps -> 2.0 Msps (8-sample boxcar) + remove DC offset */
    float sum_i = 0.0f, sum_q = 0.0f;
    for (unsigned k = 0; k < RX_DECIM_N; k++) {
        int32_t ai = 0, aq = 0;
        for (unsigned j = 0; j < 8; j++) {
            uint32_t w = buf[k * 8u + j];
            int16_t si = (int16_t)((int16_t)(w << 6) >> 6);
            int16_t sq = (int16_t)((int16_t)((w >> 10) << 6) >> 6);
            ai += si;
            aq += sq;
        }
        float fi = (float)ai * 0.125f;
        float fq = (float)aq * 0.125f;
        g_rx_i[k] = fi;
        g_rx_q[k] = fq;
        sum_i += fi;
        sum_q += fq;
    }
    float mi = sum_i / (float)RX_DECIM_N;
    float mq = sum_q / (float)RX_DECIM_N;
    for (unsigned k = 0; k < RX_DECIM_N; k++) {
        g_rx_i[k] -= mi;
        g_rx_q[k] -= mq;
    }
    return true;
}

/* 32-point DFT peak bin & peak-to-average ratio after dechirping against (ref_i, ref_q) */
static int dechirp_bin32(int pos, const float *ref_i, const float *ref_q, float *out_peak, float *out_mean) {
    float di[LORA_M], dq[LORA_M];
    for (int n = 0; n < LORA_M; n++) {
        float xi = g_rx_i[pos + n], xq = g_rx_q[pos + n];
        float ri = ref_i[n], rq = ref_q[n];
        /* Multiply x * ref (note: ref is already conjugate chirp!) */
        di[n] = xi * ri - xq * rq;
        dq[n] = xi * rq + xq * ri;
    }
    float best_e = -1.0f, tot_e = 0.0f;
    int best_k = 0;
    for (int k = 0; k < LORA_M; k++) {
        float re = 0.0f, im = 0.0f;
        int idx = 0;
        for (int n = 0; n < LORA_M; n++) {
            float c = g_cos32[idx], s = g_sin32[idx];
            re += di[n] * c - dq[n] * s;
            im += di[n] * s + dq[n] * c;
            idx = (idx + k) & 31;
        }
        float e = re * re + im * im;
        tot_e += e;
        if (e > best_e) { best_e = e; best_k = k; }
    }
    if (out_peak) *out_peak = best_e;
    if (out_mean) *out_mean = (tot_e - best_e) / (float)(LORA_M - 1);
    return best_k;
}

/* Try to lock SFD downchirp pair & decode our 18-symbol SF5/BW2M LoRa packet on-chip! */
static bool demodulate_captured_lora(uint8_t out9[9], float *out_snr_db, int *out_pos) {
    int max_sfd = (int)RX_DECIM_N - (LORA_N_SFD + LORA_N_DATA) * LORA_M - 2;
    /* Check both normal IQ and conjugated IQ (spectral inversion) */
    for (int conj = 0; conj < 2; conj++) {
        if (conj == 1) {
            for (unsigned k = 0; k < RX_DECIM_N; k++) g_rx_q[k] = -g_rx_q[k];
        }
        float best_score = 0.0f;
        int best_sfd_pos = -1;

        for (int pos = LORA_N_PRE * LORA_M; pos < max_sfd; pos += 4) {
            float p0, m0, p1, m1;
            dechirp_bin32(pos, g_up_i, g_up_q, &p0, &m0);
            dechirp_bin32(pos + LORA_M, g_up_i, g_up_q, &p1, &m1);
            float sc = (p0 / (m0 + 1e-3f)) + (p1 / (m1 + 1e-3f));
            if (sc > best_score) { best_score = sc; best_sfd_pos = pos; }
        }
        if (best_sfd_pos < 0 || best_score < 12.0f) continue;

        for (int delta = -6; delta <= 6; delta++) {
            int sp = best_sfd_pos + delta;
            if (sp < 0 || sp + (LORA_N_SFD + LORA_N_DATA) * LORA_M >= (int)RX_DECIM_N) continue;
            float p_sfd, m_sfd;
            int sfd_bin = dechirp_bin32(sp, g_up_i, g_up_q, &p_sfd, &m_sfd);
            int data_start = sp + LORA_N_SFD * LORA_M;
            uint8_t raw_bins[LORA_N_DATA];
            float snr_sum = 0.0f;
            for (int s = 0; s < LORA_N_DATA; s++) {
                float pk, mn;
                raw_bins[s] = (uint8_t)dechirp_bin32(data_start + s * LORA_M, g_dn_i, g_dn_q, &pk, &mn);
                snr_sum += 10.0f * log10f(pk / (mn + 1e-6f));
            }
            static const int SIGNS[2] = { -1, +1 };
            static const int OFFS[5]  = { 0, 1, -1, 2, -2 };
            for (int si = 0; si < 2; si++) {
                for (int oi = 0; oi < 5; oi++) {
                    uint8_t syms[LORA_N_DATA];
                    for (int s = 0; s < LORA_N_DATA; s++) {
                        syms[s] = (uint8_t)((raw_bins[s] + SIGNS[si] * sfd_bin + OFFS[oi] + 64) & 31);
                    }
                    if (decode_syms18_to_payload9(syms, out9)) {
                        *out_snr_db = snr_sum / (float)LORA_N_DATA;
                        *out_pos = sp;
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

void app_main(void) {
    uart_config_t ucfg = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(UART_NUM_0, &ucfg);
    uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);

    init_ref_chirps();
    rf_init_once();

    printf("\n=============================================================\n");
    printf("  esp32-bare-lora READY! (Bare ESP32-S3 2.4 GHz LoRa CSS)\n");
    printf("  NO SX1262 / NO SX1280 / NO SDR — Wi-Fi ADC/DAC SRAM bypass\n");
    printf("  Commands:\n");
    printf("    tx <mhz> <dur_ms> <msg9>  (e.g. tx 2425 800 OFFCATS!!)\n");
    printf("    rx <mhz> <snaps> <gain>   (e.g. rx 2425 40 50)\n");
    printf("    dump <mhz> <gain>         (dump 2Msps decimated IQ)\n");
    printf("=============================================================\n");
    fflush(stdout);

    char line[160];
    int pos = 0;
    while (1) {
        uint8_t ch;
        int n = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(50));
        if (n <= 0) continue;
        if (ch == '\r' || ch == '\n') {
            if (pos == 0) continue;
            line[pos] = '\0';
            pos = 0;

            if (strncmp(line, "tx ", 3) == 0) {
                unsigned mhz = 2472, dur = 1500, bo = 20;
                char msg_buf[32] = {0};
                if (sscanf(line + 3, "%u %u %31s %u", &mhz, &dur, msg_buf, &bo) >= 3) {
                    uint8_t m9[9];
                    memset(m9, ' ', 9);
                    size_t ml = strlen(msg_buf);
                    if (ml > 9) ml = 9;
                    memcpy(m9, msg_buf, ml);
                    printf("TX_START mhz=%u dur_ms=%u bo=%u msg='%.9s'\n", mhz, dur, bo, (const char *)m9);
                    fflush(stdout);
                    rf_tx_lora_burst(mhz, m9, dur, bo);
                    printf("TX_DONE\n");
                } else {
                    printf("ERR usage: tx <mhz> <dur_ms> <msg> [backoff_qdb]\n");
                }
            } else if (strncmp(line, "ap ", 3) == 0) {
                unsigned ch = 13, dur = 3000;
                sscanf(line + 3, "%u %u", &ch, &dur);
                printf("AP_START ch=%u dur_ms=%u\n", ch, dur);
                fflush(stdout);
                rf_tx_wifi_ap_test(ch, dur);
                printf("AP_DONE\n");
            } else if (strncmp(line, "cw ", 3) == 0) {
                unsigned ch = 13, dur = 800, bo = 40;
                sscanf(line + 3, "%u %u %u", &ch, &dur, &bo);
                printf("CW_START ch=%u dur_ms=%u bo=%u\n", ch, dur, bo);
                fflush(stdout);
                rf_tx_cw_tone(ch, dur, bo);
                printf("CW_DONE\n");
            } else if (strncmp(line, "sramtone ", 9) == 0) {
                unsigned mhz = 2472, dur = 1500, bo = 40;
                sscanf(line + 9, "%u %u %u", &mhz, &dur, &bo);
                printf("SRAMTONE_START mhz=%u dur_ms=%u bo=%u\n", mhz, dur, bo);
                fflush(stdout);
                rf_enter_tx_mode();
                rf_stop_tx_regs();
                synthesize_sram_tone_500k();
                rf_tx_sram_play(mhz, dur, bo);
                printf("SRAMTONE_DONE\n");
            } else if (strncmp(line, "rx ", 3) == 0) {
                unsigned mhz = 2472, snaps = 40, gain = 55;
                sscanf(line + 3, "%u %u %u", &mhz, &snaps, &gain);
                rf_rx_prepare(mhz, gain);
                printf("RX_SCAN mhz=%u snaps=%u gain=%u\n", mhz, snaps, gain);
                fflush(stdout);
                int hits = 0;
                for (unsigned k = 0; k < snaps; k++) {
                    if (!rf_rx_capture_16msps()) continue;
                    uint8_t out9[9];
                    float snr = 0.0f;
                    int spos = 0;
                    if (demodulate_captured_lora(out9, &snr, &spos)) {
                        hits++;
                        printf("BARE_LORA_RX_OK snap=%u pos=%d snr=%.1f dB msg='%.9s' hex=", k, spos, snr, (const char *)out9);
                        for (int i = 0; i < 9; i++) printf("%02X", out9[i]);
                        printf("\n");
                        fflush(stdout);
                    }
                }
                printf("RX_DONE hits=%d/%u\n", hits, snaps);
            } else if (strncmp(line, "dump ", 5) == 0) {
                unsigned mhz = 2472, gain = 55;
                sscanf(line + 5, "%u %u", &mhz, &gain);
                rf_rx_prepare(mhz, gain);
                bool ok = rf_rx_capture_16msps();
                if (ok) {
                    volatile uint32_t *raw = (volatile uint32_t *)RF_SRAM_BASE;
                    printf("DUMP_BEGIN %u raw0=0x%08lx raw1=0x%08lx\n", (unsigned)RX_DECIM_N,
                           (unsigned long)raw[0], (unsigned long)raw[1]);
                    for (unsigned k = 0; k < RX_DECIM_N; k++) {
                        int ii = (int)lrintf(g_rx_i[k]);
                        int qq = (int)lrintf(g_rx_q[k]);
                        printf("%d,%d ", ii, qq);
                        if ((k & 15u) == 15u) printf("\n");
                    }
                    printf("\nDUMP_END\n");
                } else {
                    printf("ERR capture\n");
                }
            } else if (strcmp(line, "ping") == 0) {
                printf("PONG\n");
            } else if (strcmp(line, "reboot") == 0) {
                printf("REBOOTING\n");
                fflush(stdout);
                vTaskDelay(pdMS_TO_TICKS(50));
                esp_restart();
            }
            fflush(stdout);
        } else if (pos < (int)sizeof(line) - 1) {
            line[pos++] = (char)ch;
        }
    }
}

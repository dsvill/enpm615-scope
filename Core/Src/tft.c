#include "tft.h"
#include "main.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

extern SPI_HandleTypeDef hspi1;

/* ---- control pin macros ---- */
#define CS_L()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6,  GPIO_PIN_RESET)
#define CS_H()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6,  GPIO_PIN_SET)
#define DC_CMD() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7,  GPIO_PIN_RESET)
#define DC_DAT() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7,  GPIO_PIN_SET)
#define RST_L()  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET)
#define RST_H()  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET)
#define BL_ON()  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET)

/* ---- ST7789 register addresses ---- */
#define ST_SWRESET  0x01u
#define ST_SLPOUT   0x11u
#define ST_NORON    0x13u
#define ST_INVON    0x21u
#define ST_DISPON   0x29u
#define ST_CASET    0x2Au
#define ST_RASET    0x2Bu
#define ST_RAMWR    0x2Cu
#define ST_MADCTL   0x36u
#define ST_COLMOD   0x3Au

/* ---- 5x7 bitmap font, column-major, bit 0 = top pixel ---- */
/* Covers printable ASCII 0x20-0x7E (95 characters, 5 bytes each) */
static const uint8_t font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00},  /* 0x20   */
    {0x00,0x00,0x5f,0x00,0x00},  /* 0x21 ! */
    {0x00,0x07,0x00,0x07,0x00},  /* 0x22 " */
    {0x14,0x7f,0x14,0x7f,0x14},  /* 0x23 # */
    {0x24,0x2a,0x7f,0x2a,0x12},  /* 0x24 $ */
    {0x23,0x13,0x08,0x64,0x62},  /* 0x25 % */
    {0x36,0x49,0x55,0x22,0x50},  /* 0x26 & */
    {0x00,0x05,0x03,0x00,0x00},  /* 0x27 ' */
    {0x00,0x1c,0x22,0x41,0x00},  /* 0x28 ( */
    {0x00,0x41,0x22,0x1c,0x00},  /* 0x29 ) */
    {0x14,0x08,0x3e,0x08,0x14},  /* 0x2a * */
    {0x08,0x08,0x3e,0x08,0x08},  /* 0x2b + */
    {0x00,0x50,0x30,0x00,0x00},  /* 0x2c , */
    {0x08,0x08,0x08,0x08,0x08},  /* 0x2d - */
    {0x00,0x60,0x60,0x00,0x00},  /* 0x2e . */
    {0x20,0x10,0x08,0x04,0x02},  /* 0x2f / */
    {0x3e,0x51,0x49,0x45,0x3e},  /* 0x30 0 */
    {0x00,0x42,0x7f,0x40,0x00},  /* 0x31 1 */
    {0x42,0x61,0x51,0x49,0x46},  /* 0x32 2 */
    {0x21,0x41,0x45,0x4b,0x31},  /* 0x33 3 */
    {0x18,0x14,0x12,0x7f,0x10},  /* 0x34 4 */
    {0x27,0x45,0x45,0x45,0x39},  /* 0x35 5 */
    {0x3c,0x4a,0x49,0x49,0x30},  /* 0x36 6 */
    {0x01,0x71,0x09,0x05,0x03},  /* 0x37 7 */
    {0x36,0x49,0x49,0x49,0x36},  /* 0x38 8 */
    {0x06,0x49,0x49,0x29,0x1e},  /* 0x39 9 */
    {0x00,0x36,0x36,0x00,0x00},  /* 0x3a : */
    {0x00,0x56,0x36,0x00,0x00},  /* 0x3b ; */
    {0x08,0x14,0x22,0x41,0x00},  /* 0x3c < */
    {0x14,0x14,0x14,0x14,0x14},  /* 0x3d = */
    {0x00,0x41,0x22,0x14,0x08},  /* 0x3e > */
    {0x02,0x01,0x51,0x09,0x06},  /* 0x3f ? */
    {0x32,0x49,0x79,0x41,0x3e},  /* 0x40 @ */
    {0x7e,0x11,0x11,0x11,0x7e},  /* 0x41 A */
    {0x7f,0x49,0x49,0x49,0x36},  /* 0x42 B */
    {0x3e,0x41,0x41,0x41,0x22},  /* 0x43 C */
    {0x7f,0x41,0x41,0x22,0x1c},  /* 0x44 D */
    {0x7f,0x49,0x49,0x49,0x41},  /* 0x45 E */
    {0x7f,0x09,0x09,0x09,0x01},  /* 0x46 F */
    {0x3e,0x41,0x49,0x49,0x7a},  /* 0x47 G */
    {0x7f,0x08,0x08,0x08,0x7f},  /* 0x48 H */
    {0x00,0x41,0x7f,0x41,0x00},  /* 0x49 I */
    {0x20,0x40,0x41,0x3f,0x01},  /* 0x4a J */
    {0x7f,0x08,0x14,0x22,0x41},  /* 0x4b K */
    {0x7f,0x40,0x40,0x40,0x40},  /* 0x4c L */
    {0x7f,0x02,0x04,0x02,0x7f},  /* 0x4d M */
    {0x7f,0x04,0x08,0x10,0x7f},  /* 0x4e N */
    {0x3e,0x41,0x41,0x41,0x3e},  /* 0x4f O */
    {0x7f,0x09,0x09,0x09,0x06},  /* 0x50 P */
    {0x3e,0x41,0x51,0x21,0x5e},  /* 0x51 Q */
    {0x7f,0x09,0x19,0x29,0x46},  /* 0x52 R */
    {0x46,0x49,0x49,0x49,0x31},  /* 0x53 S */
    {0x01,0x01,0x7f,0x01,0x01},  /* 0x54 T */
    {0x3f,0x40,0x40,0x40,0x3f},  /* 0x55 U */
    {0x1f,0x20,0x40,0x20,0x1f},  /* 0x56 V */
    {0x3f,0x40,0x38,0x40,0x3f},  /* 0x57 W */
    {0x63,0x14,0x08,0x14,0x63},  /* 0x58 X */
    {0x07,0x08,0x70,0x08,0x07},  /* 0x59 Y */
    {0x61,0x51,0x49,0x45,0x43},  /* 0x5a Z */
    {0x00,0x7f,0x41,0x41,0x00},  /* 0x5b [ */
    {0x02,0x04,0x08,0x10,0x20},  /* 0x5c \ */
    {0x00,0x41,0x41,0x7f,0x00},  /* 0x5d ] */
    {0x04,0x02,0x01,0x02,0x04},  /* 0x5e ^ */
    {0x40,0x40,0x40,0x40,0x40},  /* 0x5f _ */
    {0x00,0x01,0x02,0x04,0x00},  /* 0x60 ` */
    {0x20,0x54,0x54,0x54,0x78},  /* 0x61 a */
    {0x7f,0x48,0x44,0x44,0x38},  /* 0x62 b */
    {0x38,0x44,0x44,0x44,0x20},  /* 0x63 c */
    {0x38,0x44,0x44,0x48,0x7f},  /* 0x64 d */
    {0x38,0x54,0x54,0x54,0x18},  /* 0x65 e */
    {0x08,0x7e,0x09,0x01,0x02},  /* 0x66 f */
    {0x0c,0x52,0x52,0x52,0x3e},  /* 0x67 g */
    {0x7f,0x08,0x04,0x04,0x78},  /* 0x68 h */
    {0x00,0x44,0x7d,0x40,0x00},  /* 0x69 i */
    {0x20,0x40,0x44,0x3d,0x00},  /* 0x6a j */
    {0x7f,0x10,0x28,0x44,0x00},  /* 0x6b k */
    {0x00,0x41,0x7f,0x40,0x00},  /* 0x6c l */
    {0x7c,0x04,0x18,0x04,0x78},  /* 0x6d m */
    {0x7c,0x08,0x04,0x04,0x78},  /* 0x6e n */
    {0x38,0x44,0x44,0x44,0x38},  /* 0x6f o */
    {0x7c,0x14,0x14,0x14,0x08},  /* 0x70 p */
    {0x08,0x14,0x14,0x18,0x7c},  /* 0x71 q */
    {0x7c,0x08,0x04,0x04,0x08},  /* 0x72 r */
    {0x48,0x54,0x54,0x54,0x20},  /* 0x73 s */
    {0x04,0x3f,0x44,0x40,0x20},  /* 0x74 t */
    {0x3c,0x40,0x40,0x20,0x7c},  /* 0x75 u */
    {0x1c,0x20,0x40,0x20,0x1c},  /* 0x76 v */
    {0x3c,0x40,0x30,0x40,0x3c},  /* 0x77 w */
    {0x44,0x28,0x10,0x28,0x44},  /* 0x78 x */
    {0x0c,0x50,0x50,0x50,0x3c},  /* 0x79 y */
    {0x44,0x64,0x54,0x4c,0x44},  /* 0x7a z */
    {0x00,0x08,0x36,0x41,0x00},  /* 0x7b { */
    {0x00,0x00,0x7f,0x00,0x00},  /* 0x7c | */
    {0x00,0x41,0x36,0x08,0x00},  /* 0x7d } */
    {0x10,0x08,0x08,0x10,0x08},  /* 0x7e ~ */
};

/* ---- static buffers (never on stack) ---- */
static uint8_t pix_buf[TFT_WIDTH * 2u];  /* one row: 640 bytes          */
static uint8_t y_wave[TFT_WIDTH];         /* downsampled y per column    */
static uint8_t y_lo[TFT_WIDTH];           /* vertical trace span low     */
static uint8_t y_hi[TFT_WIDTH];           /* vertical trace span high    */

/* ---- low-level helpers ---- */

static void tft_cmd(uint8_t c)
{
    CS_L(); DC_CMD();
    HAL_SPI_Transmit(&hspi1, &c, 1u, HAL_MAX_DELAY);
    CS_H();
}

static void tft_data(const uint8_t *d, uint16_t len)
{
    CS_L(); DC_DAT();
    HAL_SPI_Transmit(&hspi1, (uint8_t *)d, len, HAL_MAX_DELAY);
    CS_H();
}

static void tft_cmd1(uint8_t c, uint8_t arg)
{
    tft_cmd(c);
    tft_data(&arg, 1u);
}

static void set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t b[4];

    b[0] = (uint8_t)(x0 >> 8u); b[1] = (uint8_t)(x0 & 0xFFu);
    b[2] = (uint8_t)(x1 >> 8u); b[3] = (uint8_t)(x1 & 0xFFu);
    tft_cmd(ST_CASET); tft_data(b, 4u);

    b[0] = (uint8_t)(y0 >> 8u); b[1] = (uint8_t)(y0 & 0xFFu);
    b[2] = (uint8_t)(y1 >> 8u); b[3] = (uint8_t)(y1 & 0xFFu);
    tft_cmd(ST_RASET); tft_data(b, 4u);

    tft_cmd(ST_RAMWR);
}

static void fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint8_t hi = (uint8_t)(color >> 8u);
    uint8_t lo = (uint8_t)(color & 0xFFu);
    uint16_t stride = (w <= (uint16_t)TFT_WIDTH) ? w : (uint16_t)TFT_WIDTH;

    for (uint16_t i = 0u; i < stride; i++) {
        pix_buf[i * 2u]      = hi;
        pix_buf[i * 2u + 1u] = lo;
    }

    set_window(x, y, (uint16_t)(x + w - 1u), (uint16_t)(y + h - 1u));
    CS_L(); DC_DAT();
    for (uint16_t r = 0u; r < h; r++) {
        HAL_SPI_Transmit(&hspi1, pix_buf, stride * 2u, HAL_MAX_DELAY);
    }
    CS_H();
}

/* ---- text rendering ---- */

/*
 * Draw one 6x8 character cell (5-pixel glyph + 1 spacing col,
 * 7-pixel glyph + 1 spacing row). Single RAMWR transaction (96 bytes).
 */
static void tft_draw_char(uint16_t x, uint16_t y, char c,
                           uint16_t fg, uint16_t bg)
{
    uint8_t cell[6u * 8u * 2u];
    if ((uint8_t)c < 0x20u || (uint8_t)c > 0x7Eu) c = '?';
    const uint8_t *glyph = font5x7[(uint8_t)c - 0x20u];

    for (uint8_t row = 0u; row < 8u; row++) {
        for (uint8_t col = 0u; col < 6u; col++) {
            uint8_t pix = 0u;
            if (col < 5u && row < 7u) {
                pix = (uint8_t)((glyph[col] >> row) & 1u);
            }
            uint16_t color = pix ? fg : bg;
            uint16_t idx   = (uint16_t)(row * 6u + col);
            cell[idx * 2u]      = (uint8_t)(color >> 8u);
            cell[idx * 2u + 1u] = (uint8_t)(color & 0xFFu);
        }
    }

    set_window(x, y, (uint16_t)(x + 5u), (uint16_t)(y + 7u));
    CS_L(); DC_DAT();
    HAL_SPI_Transmit(&hspi1, cell, (uint16_t)sizeof(cell), HAL_MAX_DELAY);
    CS_H();
}

static void tft_draw_string(uint16_t x, uint16_t y, const char *s,
                             uint16_t fg, uint16_t bg)
{
    while (*s != '\0') {
        if (x + 6u > TFT_WIDTH) break;
        tft_draw_char(x, y, *s, fg, bg);
        x += 6u;
        s++;
    }
}

/*
 * Render the 40-row stats bar below the waveform.
 * Uses only integer snprintf specifiers (%ld/%lu) — safe with newlib-nano,
 * which does not support %f by default.
 */
static void draw_stats_bar(float vpp, float vrms, float freq_hz,
                            float duty_pct, uint32_t fs_hz, uint16_t n,
                            float trig_v, float half_span_v, uint8_t rising)
{
    char line[56];

    /* Dark background + orange separator */
    fill_rect(0u, (uint16_t)TFT_WAVE_H,
              (uint16_t)TFT_WIDTH,
              (uint16_t)(TFT_HEIGHT - TFT_WAVE_H),
              TFT_DKBG);
    fill_rect(0u, (uint16_t)TFT_WAVE_H,
              (uint16_t)TFT_WIDTH, 1u, TFT_ORANGE);

    /* Manual float decomposition */
    int32_t vpp_i   = (int32_t)vpp;
    int32_t vpp_f   = (int32_t)((vpp   - (float)vpp_i)   * 100.0f + 0.5f);
    if (vpp_f   >= 100) { vpp_i++;   vpp_f   = 0; }

    int32_t vrms_i  = (int32_t)vrms;
    int32_t vrms_f  = (int32_t)((vrms  - (float)vrms_i)  * 100.0f + 0.5f);
    if (vrms_f  >= 100) { vrms_i++;  vrms_f  = 0; }

    int32_t dut_i   = (int32_t)duty_pct;
    int32_t dut_f   = (int32_t)((duty_pct - (float)dut_i) * 10.0f + 0.5f);
    if (dut_f   >= 10)  { dut_i++;   dut_f   = 0; }

    /* Trigger voltage can be negative — work with absolute value + sign char */
    char    trig_sign = (trig_v >= 0.0f) ? '+' : '-';
    float   trig_abs  = (trig_v >= 0.0f) ? trig_v : -trig_v;
    int32_t trig_i    = (int32_t)trig_abs;
    int32_t trig_f    = (int32_t)((trig_abs - (float)trig_i) * 100.0f + 0.5f);
    if (trig_f  >= 100) { trig_i++;  trig_f  = 0; }

    int32_t vdiv_i  = (int32_t)half_span_v;
    int32_t vdiv_f  = (int32_t)((half_span_v - (float)vdiv_i) * 100.0f + 0.5f);
    if (vdiv_f  >= 100) { vdiv_i++;  vdiv_f  = 0; }

    uint32_t freq_u = (freq_hz > 0.0f) ? (uint32_t)(freq_hz + 0.5f) : 0u;

    /* time/div = n samples / 4 divs / fs_hz → µs */
    uint32_t us_div = (uint32_t)((float)n * 250000.0f / (float)fs_hz);
    char tdiv_buf[12];
    if (us_div >= 1000u) {
        uint32_t ms_i = us_div / 1000u;
        uint32_t ms_f = (us_div % 1000u) / 100u;
        snprintf(tdiv_buf, sizeof(tdiv_buf), "%lu.%lums/d",
                 (unsigned long)ms_i, (unsigned long)ms_f);
    } else {
        snprintf(tdiv_buf, sizeof(tdiv_buf), "%luus/d", (unsigned long)us_div);
    }

    /* Line 1 — edge · Vpp · freq · duty */
    const char *edge_str = rising ? "RISE" : "FALL";
    if (freq_u > 0u) {
        snprintf(line, sizeof(line),
                 "%s Vpp=%ld.%02ldV  f=%luHz  d=%ld.%ld%%",
                 edge_str,
                 (long)vpp_i, (long)vpp_f,
                 (unsigned long)freq_u,
                 (long)dut_i, (long)dut_f);
    } else {
        snprintf(line, sizeof(line),
                 "%s Vpp=%ld.%02ldV  f=---  d=%ld.%ld%%",
                 edge_str,
                 (long)vpp_i, (long)vpp_f,
                 (long)dut_i, (long)dut_f);
    }
    tft_draw_string(4u, (uint16_t)(TFT_WAVE_H + 6u),  line, TFT_CYAN,   TFT_DKBG);

    /* Line 2 — Vrms · trig · V/div · time/div */
    snprintf(line, sizeof(line),
             "Vrms=%ld.%02ldV  T=%c%ld.%02ldV  Vdiv=+/-%ld.%02ldV  %s",
             (long)vrms_i, (long)vrms_f,
             trig_sign, (long)trig_i, (long)trig_f,
             (long)vdiv_i, (long)vdiv_f,
             tdiv_buf);
    tft_draw_string(4u, (uint16_t)(TFT_WAVE_H + 18u), line, TFT_YELLOW, TFT_DKBG);
}

/* ---- public API ---- */

void tft_init(void)
{
    RST_L(); HAL_Delay(10u);
    RST_H(); HAL_Delay(120u);

    tft_cmd(ST_SWRESET); HAL_Delay(150u);
    tft_cmd(ST_SLPOUT);  HAL_Delay(500u);

    tft_cmd1(ST_COLMOD, 0x55u); HAL_Delay(10u);  /* 16-bit RGB565          */
    tft_cmd1(ST_MADCTL, 0x60u);                   /* landscape: MX=1, MV=1 */
    tft_cmd(ST_INVON);  HAL_Delay(10u);
    tft_cmd(ST_NORON);  HAL_Delay(10u);
    tft_cmd(ST_DISPON); HAL_Delay(10u);

    BL_ON();

    fill_rect(0u, 0u, (uint16_t)TFT_WIDTH, (uint16_t)TFT_HEIGHT, TFT_BLACK);
}

/* Format a signed voltage into buf: "+1.23V" or "-0.50V". */
static void fmt_voltage(char *buf, uint8_t bufsz, float v)
{
    char    sign = (v >= 0.0f) ? '+' : '-';
    float   va   = (v >= 0.0f) ? v : -v;
    int32_t vi   = (int32_t)va;
    int32_t vf   = (int32_t)((va - (float)vi) * 100.0f + 0.5f);
    if (vf >= 100) { vi++; vf = 0; }
    snprintf(buf, bufsz, "%c%ld.%02ldV", sign, (long)vi, (long)vf);
}

/*
 * tft_draw_waveform — matches the Python scope_plot.py display:
 *   - Dark background with grey grid (4×4 divisions)
 *   - Green waveform trace with connected spans
 *   - Orange dashed trigger-level line
 *   - V/div zoom: same exponential mapping as Python
 *       half_span_v = 0.165 * pow(10, vdiv_raw/4095.0)   (0.165V–1.65V)
 *   - Center tracks display_center (ADC 2047 ≈ 1.65 V for unity-gain frontend)
 *   - Bottom 40 rows: live stats bar (Vpp, f, duty, Vrms, trig, V/div)
 */
void tft_draw_waveform(const uint16_t *adc_buf, uint16_t n, uint32_t fs_hz,
                       uint16_t trig_level, uint16_t vdiv_raw,
                       uint16_t display_center)
{
    /* 1. Compute voltage window — 8 discrete levels (CCW = full range, CW = tight zoom).
     * Table values are half-span in ADC counts; 4095 counts = 3.3 V full scale.
     * Level 0: ±1.65 V (shows full 0–3.3 V), Level 7: ±0.04 V (very tight). */
    static const uint16_t s_vdiv_half[8] = {
        2500,  /* ±2.00 V  full view + margin (-0.35 V to 3.65 V) */
        1667,  /* ±1.33 V                                          */
        1111,  /* ±0.89 V                                          */
         741,  /* ±0.60 V                                          */
         494,  /* ±0.40 V                                          */
         329,  /* ±0.26 V                                          */
         219,  /* ±0.18 V                                          */
         146,  /* ±0.12 V  tight                                   */
    };
    uint8_t  rising      = (vdiv_raw & 0x8000u) ? 0u : 1u;
    uint16_t vdiv_counts = vdiv_raw & 0x0FFFu;
    uint16_t vdiv_inv    = (uint16_t)(4095u - vdiv_counts);  /* CW = full range, CCW = zoom in */
    uint8_t  vd_idx      = (uint8_t)((uint32_t)vdiv_inv * 8u / 4096u);
    if (vd_idx >= 8u) vd_idx = 7u;
    int32_t  half_adc    = (int32_t)s_vdiv_half[vd_idx];
    float    half_span_v = (float)half_adc * (3.3f / 4095.0f);
    /* display_center: ADC code at screen midline (ADC 2047 = 1.65 V) */
    int32_t center_adc = (int32_t)display_center;

    /* 2. Compute trigger-level pixel row */
    int32_t trig_y_raw = (center_adc + half_adc - (int32_t)trig_level)
                         * (int32_t)(TFT_WAVE_H - 1u) / (2 * half_adc);
    uint8_t trig_row = (trig_y_raw < 0) ? 0u :
                       (trig_y_raw >= (int32_t)TFT_WAVE_H) ? (uint8_t)(TFT_WAVE_H - 1u) :
                       (uint8_t)trig_y_raw;

    /* 3. Per-column min/max: scan every sample that maps to each pixel column.
       Prevents aliasing when many samples land in one column (many cycles on screen). */
    for (uint16_t x = 0u; x < (uint16_t)TFT_WIDTH; x++) {
        uint32_t si_lo = (uint32_t)x        * n / TFT_WIDTH;
        uint32_t si_hi = (uint32_t)(x + 1u) * n / TFT_WIDTH;
        if (si_hi > n)      si_hi = n;
        if (si_hi <= si_lo) si_hi = si_lo + 1u;

        int32_t adc_mn = (int32_t)adc_buf[si_lo];
        int32_t adc_mx = adc_mn;
        for (uint32_t s = si_lo + 1u; s < si_hi; s++) {
            int32_t v = (int32_t)adc_buf[s];
            if (v < adc_mn) adc_mn = v;
            if (v > adc_mx) adc_mx = v;
        }

        int32_t ytop = (center_adc + half_adc - adc_mx)
                       * (int32_t)(TFT_WAVE_H - 1u) / (2 * half_adc);
        int32_t ybot = (center_adc + half_adc - adc_mn)
                       * (int32_t)(TFT_WAVE_H - 1u) / (2 * half_adc);

        if (ytop < 0)                     ytop = 0;
        if (ytop >= (int32_t)TFT_WAVE_H)  ytop = (int32_t)(TFT_WAVE_H - 1u);
        if (ybot < 0)                     ybot = 0;
        if (ybot >= (int32_t)TFT_WAVE_H)  ybot = (int32_t)(TFT_WAVE_H - 1u);

        y_lo[x] = (uint8_t)ytop;
        y_hi[x] = (uint8_t)ybot;
    }

    /* 4. Connect adjacent column spans so there are no vertical gaps */
    for (uint16_t x = 1u; x < (uint16_t)TFT_WIDTH; x++) {
        if (y_lo[x] > y_hi[x - 1u]) y_lo[x] = y_hi[x - 1u];
        if (y_hi[x] < y_lo[x - 1u]) y_hi[x] = y_lo[x - 1u];
    }

    /* 5. Stream pixels row-by-row in one RAMWR window */
    set_window(0u, 0u, (uint16_t)(TFT_WIDTH - 1u), (uint16_t)(TFT_WAVE_H - 1u));
    CS_L(); DC_DAT();

    for (uint16_t row = 0u; row < (uint16_t)TFT_WAVE_H; row++) {
        uint8_t hgrid = (row == TFT_WAVE_H / 4u ||
                         row == TFT_WAVE_H / 2u ||
                         row == 3u * TFT_WAVE_H / 4u) ? 1u : 0u;

        uint8_t trig_row_flag = (row == trig_row) ? 1u : 0u;

        for (uint16_t x = 0u; x < (uint16_t)TFT_WIDTH; x++) {
            uint16_t color = TFT_BLACK;

            if (hgrid || x == TFT_WIDTH / 4u ||
                         x == TFT_WIDTH / 2u ||
                         x == 3u * TFT_WIDTH / 4u) {
                color = TFT_DGREY;
            }
            /* Trigger line: dashed orange, every 8 pixels */
            if (trig_row_flag && ((x & 7u) < 4u)) {
                color = TFT_ORANGE;
            }
            if (row >= (uint16_t)y_lo[x] && row <= (uint16_t)y_hi[x]) {
                color = TFT_GREEN;
            }

            pix_buf[x * 2u]      = (uint8_t)(color >> 8u);
            pix_buf[x * 2u + 1u] = (uint8_t)(color & 0xFFu);
        }
        HAL_SPI_Transmit(&hspi1, pix_buf, (uint16_t)TFT_WIDTH * 2u, HAL_MAX_DELAY);
    }

    CS_H();

    /* 6a. Y-axis voltage labels — 5 positions relative to current display center */
    {
        char  lbl[9];
        /* center_v: voltage at screen midline; ADC 2047 = 1.65 V */
        float center_v = (float)center_adc * (3.3f / 4095.0f);

        fmt_voltage(lbl, sizeof(lbl), center_v + half_span_v);
        tft_draw_string(2u, 1u, lbl, TFT_YELLOW, TFT_BLACK);

        fmt_voltage(lbl, sizeof(lbl), center_v + half_span_v * 0.5f);
        tft_draw_string(2u, (uint16_t)(TFT_WAVE_H / 4u - 4u), lbl, TFT_YELLOW, TFT_BLACK);

        fmt_voltage(lbl, sizeof(lbl), center_v);
        tft_draw_string(2u, (uint16_t)(TFT_WAVE_H / 2u - 4u), lbl, TFT_YELLOW, TFT_BLACK);

        fmt_voltage(lbl, sizeof(lbl), center_v - half_span_v * 0.5f);
        tft_draw_string(2u, (uint16_t)(3u * TFT_WAVE_H / 4u - 4u), lbl, TFT_YELLOW, TFT_BLACK);

        fmt_voltage(lbl, sizeof(lbl), center_v - half_span_v);
        tft_draw_string(2u, (uint16_t)(TFT_WAVE_H - 9u), lbl, TFT_YELLOW, TFT_BLACK);
    }

    /* 6b. Time-per-division label (bottom-right corner of waveform area)
     *     t/div = n samples / (4 divs * fs_hz) = n*250000 / fs_hz  µs */
    {
        char lbl[10];
        uint32_t t_us = (uint32_t)n * 250000UL / fs_hz;
        if (t_us < 1000u) {
            snprintf(lbl, sizeof(lbl), "%luus/d", (unsigned long)t_us);
        } else {
            snprintf(lbl, sizeof(lbl), "%lu.%lums/d",
                     (unsigned long)(t_us / 1000u),
                     (unsigned long)((t_us % 1000u) / 100u));
        }
        uint16_t lbl_px = (uint16_t)(strlen(lbl) * 6u);
        tft_draw_string((uint16_t)(TFT_WIDTH - lbl_px - 2u),
                        (uint16_t)(TFT_WAVE_H - 9u),
                        lbl, TFT_CYAN, TFT_BLACK);
    }

    /* 6. Compute measurements and refresh stats bar
     * Scale: 3.3 V full range, ADC 0 = 0 V, ADC 4095 = 3.3 V. */
    {
        const float scale = 3.3f / 4095.0f;    /* 1 LSB = ~0.806 mV */
        uint16_t vmax = adc_buf[0], vmin = adc_buf[0];
        uint32_t sum_adc = 0u;
        uint64_t sum_sq  = 0u;

        for (uint16_t i = 0u; i < n; i++) {
            uint16_t v = adc_buf[i];
            if (v > vmax) vmax = v;
            if (v < vmin) vmin = v;
            sum_adc += v;
            sum_sq  += (uint64_t)v * v;
        }

        float vpp = (float)(vmax - vmin) * scale;
        /* AC Vrms: sqrt(mean(v²) − mean(v)²), scaled to actual volts */
        float mean_v = (float)sum_adc / (float)n;
        float var    = (float)sum_sq / (float)n - mean_v * mean_v;
        if (var < 0.0f) var = 0.0f;
        float vrms = sqrtf(var) * scale;

        uint16_t mid = (uint16_t)((vmax + vmin) / 2u);
        uint32_t crossings = 0u, first_x = 0u, last_x = 0u;
        for (uint16_t i = 1u; i < n; i++) {
            if ((adc_buf[i-1u] < mid && adc_buf[i] >= mid) ||
                (adc_buf[i-1u] >= mid && adc_buf[i] < mid)) {
                if (crossings == 0u) first_x = i;
                last_x = i;
                crossings++;
            }
        }
        float freq_hz = 0.0f;
        if (crossings >= 2u) {
            float half_p = (float)(last_x - first_x) / (float)(crossings - 1u);
            freq_hz = (float)fs_hz / (2.0f * half_p);
        }

        uint16_t above = 0u;
        for (uint16_t i = 0u; i < n; i++) {
            if (adc_buf[i] > mid) above++;
        }
        float duty   = (float)above / (float)n * 100.0f;
        float trig_v = (float)trig_level * scale;           /* ADC code → V (0–3.3 V) */

        draw_stats_bar(vpp, vrms, freq_hz, duty, fs_hz, n, trig_v, half_span_v, rising);
    }
}

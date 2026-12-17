#ifndef TFT_H
#define TFT_H

#include <stdint.h>

#define TFT_WIDTH   320u
#define TFT_HEIGHT  240u
#define TFT_WAVE_H  200u   /* rows for waveform; bottom 40 rows = stats bar */

/* RGB565 colors (big-endian byte order matches SPI output) */
#define TFT_BLACK   0x0000u
#define TFT_WHITE   0xFFFFu
#define TFT_GREEN   0x07E0u
#define TFT_ORANGE  0xFD20u
#define TFT_YELLOW  0xFFE0u
#define TFT_CYAN    0x07FFu
#define TFT_DGREY   0x0841u   /* dark grid lines */
#define TFT_DKBG    0x0421u   /* status bar background */

void tft_init(void);
void tft_draw_waveform(const uint16_t *adc_buf, uint16_t n, uint32_t fs_hz,
                       uint16_t trig_level, uint16_t vdiv_raw,
                       uint16_t display_center);

#endif /* TFT_H */

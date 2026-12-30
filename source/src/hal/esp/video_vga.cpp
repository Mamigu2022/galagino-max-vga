#include "video_vga.h"
#include <string.h>
#include "vga_scan.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace hal {

// Strip pixels are byte-swapped RGB565 (what the SPI panel wants; config.h
// says so for MASTER_ATTRACT_MENU_COUNTDOWN_BAR_COLOR565). Result 00BBGGRR:
// top two bits of each channel. The bit order must match the pin order
// given to vga_scan::start().
static inline uint32_t to6(uint16_t p) {
  return ((p >> 6) & 0x03) | ((p << 1) & 0x0C) | ((p >> 7) & 0x30);
}

void VgaVideo::begin(void) {
  vga_scan::start();
#ifdef VGA_TEST_PATTERN
  // bring-up: colour bars, nothing else runs
  vga_scan::testPattern();
  for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
#endif
}

void VgaVideo::submit(const uint16_t *strip, uint32_t pixels) {
  const uint16_t w = viewport_width;
  const uint16_t rows = pixels / w;                 // 8
  const uint16_t x0 = (CANVAS_W - w) / 2;
  const uint8_t idle = vga_scan::SYNC_IDLE;

  uint8_t *slot = vga_scan::acquire(strip_k);       // blocks until the beam freed a slot

  // the fast path stores 4 pixels at a time; x0 and w are multiples of 4 for
  // the widths machines use (224, 240); ring rows are 4-byte aligned
  const bool fast = !flip_x && (w & 3) == 0 && (x0 & 3) == 0;
  const uint32_t idle4 = idle * 0x01010101u;

  for (uint16_t r = 0; r < rows; r++) {
    const uint16_t *src = strip + r * w;
    uint8_t *dst = slot + (flip_y ? rows - 1 - r : r) * CANVAS_W;

    if (fast) {
      memset(dst, idle, x0);                        // side borders
      memset(dst + x0 + w, idle, CANVAS_W - x0 - w);
      uint32_t *d = (uint32_t *)(dst + x0);
      for (uint16_t x = 0; x < w; x += 4) {
        *d++ = vga_scan::pack4(to6(src[x]), to6(src[x + 1]), to6(src[x + 2]), to6(src[x + 3])) | idle4;
      }
    } else {
      memset(dst, idle, CANVAS_W);
      if (flip_x) {
        for (uint16_t x = 0; x < w; x++) vga_scan::px(dst, x0 + w - 1 - x) = to6(src[x]) | idle;
      } else {
        for (uint16_t x = 0; x < w; x++) vga_scan::px(dst, x0 + x) = to6(src[x]) | idle;
      }
    }
  }

  vga_scan::release();
  strip_k = (strip_k + 1 == vga_scan::STRIPS) ? 0 : strip_k + 1;
}

} // namespace hal
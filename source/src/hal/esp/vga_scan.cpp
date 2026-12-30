// File: src/hal/esp/vga_scan.cpp. UNTESTED: first run with -D VGA_TEST_PATTERN.
#include "../../config.h"

// File: src/hal/esp/vga_scan.cpp. UNTESTED: first run with -D VGA_TEST_PATTERN.
#include "../../config.h"

#ifdef HAL_VIDEO_VGA

#include "vga_scan.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_intr_alloc.h"
#include "esp_attr.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
#include "soc/i2s_struct.h"
#include "soc/i2s_reg.h"
#include "soc/gpio_sig_map.h"
#include "soc/lldesc.h"
#include "soc/periph_defs.h"
#include "esp_private/periph_ctrl.h"   // PERIPH_RCC_ATOMIC
#include "hal/i2s_ll.h"                // i2s_ll_enable_bus_clock

// Bring-up knobs (all three have a known alternative, see the notes):
//  - first I2S1 data signal of the 8 bits. OUT0 is what 8-bit parallel
//    drivers for the ESP32 use; some code uses OUT8 or OUT16. If the monitor
//    shows nothing at all, try those.
#ifndef VGA_I2S_DATA_BASE
#define VGA_I2S_DATA_BASE I2S1O_DATA_OUT0_IDX
#endif
//  - I2S clock divider: 80 MHz / CLKM_DIV = sample clock, 20 MHz for 800x600.
//    If the picture is twice too wide or narrow, the effective rate is off.
#ifndef VGA_CLKM_DIV
#define VGA_CLKM_DIV 4
#endif

namespace vga_scan {
namespace {

// One physical line = 528 samples (each 2 screen pixels): 400 visible
// (80 border + 240 image + 80 border) + 20 front + 64 sync + 44 back.
// The line is cut at the image start: [image 240][tail 288].
constexpr int LINE = 528;
constexpr int IMG = 240;
constexpr int TAIL = LINE - IMG;                 // 288
constexpr int HSYNC_FROM = 340, HSYNC_TO = 404;  // 240+80 border+20 front .. +64

// Physical lines of a frame (628): top border, picture (288 rows, each sent
// twice), bottom border, front porch, vsync, back porch.
constexpr int V_TOP = 12, V_IMG = 576, V_BOT = 12;
constexpr int V_FRONT = 1, V_SYNC = 4, V_BACK = 23;
constexpr int DESCS = V_TOP + 2 * V_IMG + V_BOT + V_FRONT + V_SYNC + V_BACK;
constexpr int LINES_PER_STRIP = STRIP_ROWS * 2;  // 16

constexpr int SLOT_BYTES = STRIP_ROWS * IMG;

uint8_t *ring;
uint8_t *blankLine;
uint8_t *vsyncLine;
lldesc_t *descs;
SemaphoreHandle_t sem;
volatile uint32_t eofCount;     // strips fully read by the beam since start()
uint32_t frameBase;             // global index of strip 0 of the frame being written
uint32_t curStrip;
uint32_t lateStrips;            // strips written after the beam had already shown them
uint32_t lateReported;
TickType_t lastReport;
int64_t frameStartUs;           // stats: start of the current frame
int64_t periodSumUs, blockedSumUs;
uint32_t statFrames;
TickType_t lastSleep;           // last time acquire() really waited

void fillLine(uint8_t *buf, bool vsync) {
  for (int i = 0; i < LINE; i++) {
    uint8_t v = SYNC_IDLE;
    if (vsync) v ^= VSYNC_BIT;
    if (i >= HSYNC_FROM && i < HSYNC_TO) v ^= HSYNC_BIT;
    px(buf, i) = v;
  }
}

void setDesc(lldesc_t *d, const void *buf, int len, bool eof) {
  memset(d, 0, sizeof(*d));
  d->size = len;
  d->length = len;
  d->owner = 1;
  d->eof = eof ? 1 : 0;
  d->buf = (volatile uint8_t *)buf;
}

void buildChain() {
  int n = 0;
  auto blank = [&](const uint8_t *line) { setDesc(&descs[n++], line, LINE, false); };

  for (int i = 0; i < V_TOP; i++) blank(blankLine);
  for (int l = 0; l < V_IMG; l++) {
    const int row = l / 2;
    const int strip = row / STRIP_ROWS;
    const uint8_t *src = ring + (strip % RING_SLOTS) * SLOT_BYTES + (row % STRIP_ROWS) * IMG;
    setDesc(&descs[n++], src, IMG, false);
    // the end of the last line of a strip: its slot is free
    setDesc(&descs[n++], blankLine + IMG, TAIL, (l % LINES_PER_STRIP) == LINES_PER_STRIP - 1);
  }
  for (int i = 0; i < V_BOT; i++) blank(blankLine);
  for (int i = 0; i < V_FRONT; i++) blank(blankLine);
  for (int i = 0; i < V_SYNC; i++) blank(vsyncLine);
  for (int i = 0; i < V_BACK; i++) blank(blankLine);

  for (int i = 0; i < n - 1; i++) descs[i].qe.stqe_next = &descs[i + 1];
  descs[n - 1].qe.stqe_next = &descs[0];          // circular: the frame repeats
  if (n != DESCS) {
    printf("vga_scan: descriptor count %d != %d\n", n, DESCS);
    abort();
  }
}

void IRAM_ATTR isr(void *) {
  const uint32_t st = I2S1.int_st.val;
  I2S1.int_clr.val = st;
  if (st & I2S_OUT_EOF_INT_ST) {
    eofCount = eofCount + 1;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(sem, &woken);
    if (woken) portYIELD_FROM_ISR();
  }
}

void i2sStart() {
  // data byte: bits 0..5 colour (R0 R1 G0 G1 B0 B1), bit 6 HSYNC, bit 7 VSYNC
  const int pins[8] = {VGA_R0, VGA_R1, VGA_G0, VGA_G1, VGA_B0, VGA_B1, VGA_HSYNC, VGA_VSYNC};
  for (int i = 0; i < 8; i++) {
    esp_rom_gpio_pad_select_gpio(pins[i]);
    gpio_set_direction((gpio_num_t)pins[i], GPIO_MODE_OUTPUT);
    esp_rom_gpio_connect_out_signal(pins[i], VGA_I2S_DATA_BASE + i, false, false);
  }

  PERIPH_RCC_ATOMIC() {
    i2s_ll_enable_bus_clock(1, true);   // I2S1
    i2s_ll_reset_register(1);
  }

  I2S1.conf.rx_reset = 1; I2S1.conf.rx_reset = 0;
  I2S1.conf.tx_reset = 1; I2S1.conf.tx_reset = 0;
  I2S1.lc_conf.in_rst = 1; I2S1.lc_conf.in_rst = 0;
  I2S1.lc_conf.out_rst = 1; I2S1.lc_conf.out_rst = 0;
  I2S1.conf.rx_fifo_reset = 1; I2S1.conf.rx_fifo_reset = 0;
  I2S1.conf.tx_fifo_reset = 1; I2S1.conf.tx_fifo_reset = 0;

  // LCD mode, 8 bits, every datum written twice (so BCK divided by 2 below)
  I2S1.conf2.val = 0;
  I2S1.conf2.lcd_en = 1;
  I2S1.conf2.lcd_tx_wrx2_en = 1;

  I2S1.sample_rate_conf.val = 0;
  I2S1.sample_rate_conf.rx_bits_mod = 8;
  I2S1.sample_rate_conf.tx_bits_mod = 8;
  I2S1.sample_rate_conf.rx_bck_div_num = 4;
  I2S1.sample_rate_conf.tx_bck_div_num = 2;

  // source 80 MHz (clka_en = 0), integer divider, no fraction
  I2S1.clkm_conf.val = 0;
  I2S1.clkm_conf.clka_en = 0;
  I2S1.clkm_conf.clkm_div_a = 1;
  I2S1.clkm_conf.clkm_div_b = 0;
  I2S1.clkm_conf.clkm_div_num = VGA_CLKM_DIV;

  I2S1.fifo_conf.val = 0;
  I2S1.fifo_conf.rx_fifo_mod_force_en = 1;
  I2S1.fifo_conf.tx_fifo_mod_force_en = 1;
  I2S1.fifo_conf.tx_fifo_mod = 1;
  I2S1.fifo_conf.rx_data_num = 32;
  I2S1.fifo_conf.tx_data_num = 32;
  I2S1.fifo_conf.dscr_en = 1;

  I2S1.conf1.val = 0;
  I2S1.conf1.tx_stop_en = 0;
  I2S1.conf1.tx_pcm_bypass = 1;

  I2S1.conf_chan.val = 0;
  I2S1.conf_chan.tx_chan_mod = 1;
  I2S1.conf_chan.rx_chan_mod = 1;

  I2S1.conf.tx_right_first = 0;
  I2S1.conf.rx_right_first = 0;
  I2S1.timing.val = 0;

  I2S1.lc_conf.in_rst = 1; I2S1.lc_conf.out_rst = 1;
  I2S1.lc_conf.ahbm_rst = 1; I2S1.lc_conf.ahbm_fifo_rst = 1;
  I2S1.lc_conf.in_rst = 0; I2S1.lc_conf.out_rst = 0;
  I2S1.lc_conf.ahbm_rst = 0; I2S1.lc_conf.ahbm_fifo_rst = 0;
  I2S1.conf.tx_reset = 1; I2S1.conf.tx_fifo_reset = 1; I2S1.conf.rx_fifo_reset = 1;
  I2S1.conf.tx_reset = 0; I2S1.conf.tx_fifo_reset = 0; I2S1.conf.rx_fifo_reset = 0;

  // end-of-strip interrupt
  I2S1.int_ena.val = 0;
  I2S1.int_clr.val = 0xFFFFFFFF;
  I2S1.int_ena.out_eof = 1;
  esp_intr_alloc(ETS_I2S1_INTR_SOURCE, ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL1, isr,
                 nullptr, nullptr);

  I2S1.lc_conf.val = I2S_OUT_DATA_BURST_EN | I2S_OUTDSCR_BURST_EN;
  I2S1.out_link.addr = (uint32_t)&descs[0];
  I2S1.out_link.start = 1;
  I2S1.conf.tx_start = 1;
}

} // namespace

void start() {
  ring = (uint8_t *)heap_caps_malloc(RING_SLOTS * SLOT_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  blankLine = (uint8_t *)heap_caps_malloc(LINE, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  vsyncLine = (uint8_t *)heap_caps_malloc(LINE, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  descs = (lldesc_t *)heap_caps_malloc(DESCS * sizeof(lldesc_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!ring || !blankLine || !vsyncLine || !descs) {
    // fragmented heap: call video.begin() earlier in galagino_setup()
    printf("vga_scan: out of DMA memory (need ring %d + descs %d)\n", RING_SLOTS * SLOT_BYTES,
           (int)(DESCS * sizeof(lldesc_t)));
    abort();
  }
  memset(ring, SYNC_IDLE, RING_SLOTS * SLOT_BYTES);   // black
  fillLine(blankLine, false);
  fillLine(vsyncLine, true);
  buildChain();

  sem = xSemaphoreCreateBinary();
  eofCount = 0;
  frameBase = 0;
  i2sStart();
}

uint8_t *acquire(uint8_t strip) {
  if (strip == 0) {
    // the frame after the last one written. Late by less than a frame: keep
    // it and catch up (only the top strips of this scan are stale). A whole
    // frame late: resync to the next frame start.
    uint32_t cand = frameBase + STRIPS;
    if ((int32_t)(eofCount - (cand + STRIPS)) >= 0) {
      cand = (eofCount / STRIPS + 1) * STRIPS;
    }
    frameBase = cand;

    // diagnostics: one short line every 2 s
    const int64_t nowUs = esp_timer_get_time();
    if (frameStartUs) {
      periodSumUs += nowUs - frameStartUs;
      statFrames++;
    }
    frameStartUs = nowUs;
    const TickType_t now = xTaskGetTickCount();
    if (now - lastReport > pdMS_TO_TICKS(2000)) {
      if (statFrames) {
        printf("vga: %u frames, avg %u us/frame (16667 = 60 Hz), waiting %u us/frame, late strips %u\n",
               (unsigned)statFrames, (unsigned)(periodSumUs / statFrames),
               (unsigned)(blockedSumUs / statFrames), (unsigned)lateStrips);
      }
      periodSumUs = blockedSumUs = 0;
      statFrames = 0;
      lateReported = lateStrips;
      lastReport = now;
    }
  }
  curStrip = frameBase + strip;
  if ((int32_t)(eofCount - curStrip) > 0) lateStrips++;   // beam already showed this strip

  // the slot held strip curStrip - RING_SLOTS: wait until the beam finished it
  int guard = 0;
  const int64_t waitStart = esp_timer_get_time();
  while ((int32_t)(eofCount + RING_SLOTS - curStrip) <= 0) {
    lastSleep = xTaskGetTickCount();
    if (xSemaphoreTake(sem, pdMS_TO_TICKS(20)) != pdTRUE && ++guard > 10) break;  // scan dead
  }
  blockedSumUs += esp_timer_get_time() - waitStart;
  return ring + (strip % RING_SLOTS) * SLOT_BYTES;
}

void houseKeeping() {
  if (esp_task_wdt_status(nullptr) == ESP_OK) {   // only if main is subscribed: otherwise
    esp_task_wdt_reset();                         // IDF logs an error on every call
  }
  const TickType_t now = xTaskGetTickCount();
  if (now - lastSleep > pdMS_TO_TICKS(1000)) {
    vTaskDelay(1);                               // always late: let IDLE0 run once
    lastSleep = xTaskGetTickCount();
  }
}

void release() {
  std::atomic_thread_fence(std::memory_order_release);
}

void testPattern() {
  // R G B W markers at the left edge, then 8 colour bars; first row of each
  // slot white (the ring slots show as lines every 16 screen lines)
  static const uint8_t bars[8] = {0x00, 0x03, 0x0C, 0x30, 0x0F, 0x33, 0x3C, 0x3F};
  for (int s = 0; s < RING_SLOTS; s++) {
    for (int r = 0; r < STRIP_ROWS; r++) {
      uint8_t *row = ring + s * SLOT_BYTES + r * IMG;
      for (int x = 0; x < IMG; x++) {
        uint8_t c;
        if (x < 4) c = (x == 0) ? 0x03 : (x == 1) ? 0x0C : (x == 2) ? 0x30 : 0x3F;
        else if (x < 8) c = 0;
        else c = bars[((x - 8) * 8 / (IMG - 8)) & 7];
        if (r == 0 && x >= 8) c = 0x3F;
        px(row, x) = c | SYNC_IDLE;
      }
    }
  }
}

} // namespace vga_scan

#endif // HAL_VIDEO_VGA
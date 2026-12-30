#ifndef HAL_ESP_VGA_SCAN_H
#define HAL_ESP_VGA_SCAN_H

#include <stdint.h>

// File: src/hal/esp/vga_scan.h
//
// I2S1 + circular DMA descriptor chain that scans out an 800x600@60 frame
// (40 MHz pixel clock). I2S runs at 20 MHz, one byte per sample, so every
// sample is two screen pixels: 400x300 logical, and every logical line is
// sent twice. I2S0 stays free for the built-in DAC audio.
//
// Picture: 240 x 288 game pixels centred (480 x 576 on screen).
// Per image line 2 descriptors: [ring slot row, 240 bytes] and [tail: right
// border + front porch + hsync + back porch + left border, 288 bytes, shared].
// Blank and vsync lines are one shared 528-byte line each. 1204 descriptors
// (14 KB) + ring (12 slots x 1920 = 23 KB) + 2 lines, all internal DRAM.
//
// The chain never changes: strip s of a frame is always read from ring slot
// s % RING_SLOTS. The end of every strip raises an interrupt; submit() waits
// on it so a slot is rewritten only after the beam has left it.
namespace vga_scan {

// Idle level of the sync bits (800x600@60: both syncs positive, idle = 0).
static const uint8_t SYNC_IDLE = 0x00;
static const uint8_t HSYNC_BIT = 0x40;   // bit 6 of the pixel byte
static const uint8_t VSYNC_BIT = 0x80;   // bit 7

// I2S 8-bit parallel mode sends the bytes of each 32-bit word in the order
// 2,3,0,1: pixel x of a row sits at byte x ^ 2. Every write into a ring row
// goes through px(). If bars show swapped pairs of pixels, this is it.
static inline uint8_t &px(uint8_t *row, uint16_t x) { return row[x ^ 2]; }

// Four consecutive pixels c0..c3 (x multiple of 4) as one 32-bit word,
// consistent with px().
static inline uint32_t pack4(uint32_t c0, uint32_t c1, uint32_t c2, uint32_t c3) {
  return c2 | (c3 << 8) | (c0 << 16) | (c1 << 24);
}

static const uint8_t STRIP_ROWS = 8;
static const uint8_t STRIPS = 36;        // strips per frame
static const uint8_t RING_SLOTS = 12;    // must divide STRIPS (36): 9, 12 or 18

void start();                       // pins, I2S, descriptors, EOF interrupt
// Slot for strip `strip` (0..35) of the frame being written: STRIP_ROWS x 240
// bytes. Blocks until the beam has left the slot. At strip 0 it picks the
// frame to write: the next one, or, if the beam is already past its start,
// the one after (a frame is dropped, 30 Hz for that frame).
uint8_t *acquire(uint8_t strip);
void release();                     // slot filled
void testPattern();                 // colour bars in every slot (bring-up)
// Once per frame from the main task: feeds the task watchdog and, if the main
// task has not slept for a second (strips always late), gives the idle task
// a tick so IDLE0 is not starved.
void houseKeeping();

}

#endif
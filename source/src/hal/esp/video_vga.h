#ifndef HAL_ESP_VIDEO_VGA_H
#define HAL_ESP_VIDEO_VGA_H

#include <stdint.h>
#include "../../config.h"

namespace hal {

// VGA out through I2S1 (8-bit parallel bus, 2 bits per colour, 64 colours).
// Same contract as SpiTftVideo, but nothing is stored as a full frame: the
// scanout reads a small ring of 8-row strips that submit() fills just ahead
// of the beam. submit() blocks until a ring slot is free, so the emulation
// is paced by the monitor (about 60 Hz) and endFrame() has nothing to wait for.
//
// Mode: 800x600@60 with every game pixel doubled in both directions
// (400x300 logical). 240x288 game pixels -> 480x576 on screen.
class VgaVideo {
public:
  enum : uint16_t { CANVAS_W = 240, CANVAS_H = 288 };
  enum : uint16_t { MAX_WIDTH = 240 };

  void begin(void);
  void setViewport(uint16_t width) { viewport_width = width; }
  // Flip is done in software: stripIndex() reverses the strip order and
  // submit() reverses rows (flipY) and pixels (flipX) while converting.
  void flip(char flipY, char flipX) { flip_y = flipY; flip_x = flipX; }
  void flipReset(char, char) { flip_y = false; flip_x = false; }

  void setHalfRate(bool) {}                 // the monitor sets the pace
  uint8_t screenParts() const { return 1; }

  // One strip of `pixels` RGB565 pixels (8 rows of viewport_width).
  void submit(const uint16_t *strip, uint32_t pixels);
  void endFrame(uint8_t, uint32_t) { strip_k = 0; }  // paced by submit()
  uint8_t stripIndex(uint8_t i) const { return flip_y ? 35 - i : i; }

private:
  uint16_t viewport_width = 224;
  bool flip_y = false;
  bool flip_x = false;
  uint8_t strip_k = 0;   // strip of the frame being submitted, 0..35
};

} // namespace hal

#endif // HAL_ESP_VIDEO_VGA_H

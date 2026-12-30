#ifndef HAL_ESP_GAMEPAD_H
#define HAL_ESP_GAMEPAD_H

// hal::Gamepad on ESP32 (Bluetooth Classic + BLE) through Bluepad32/BTstack.
// File: src/hal/esp/gamepad.h. The first connected pad is the player; other
// pads are ignored until it disconnects.
// NOTE: written without seeing rp2350/gamepad.h; adapt names to match it.

#include "../gamepad.h"

namespace hal {

class Gamepad {
public:
  // Starts BTstack + Bluepad32 in a task of its own and accepts pairings.
  static void begin();
  // Latest state of the pad into `s` (what input/bt_gamepad.cpp calls);
  // connected = false when none is connected. Returns s.connected.
  static bool read(GamepadState &s);
  static GamepadState state() { GamepadState s; read(s); return s; }
};

} // namespace hal

#endif // HAL_ESP_GAMEPAD_H
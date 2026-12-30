// File: src/hal/esp/gamepad.cpp (Bluepad32 5.x, custom platform).
#include "../../config.h"

// only with Bluetooth: -D VGA_NO_BT builds skip this file entirely
#ifdef HAL_GAMEPAD_BT

#include "gamepad_esp.h"

#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" {
#include <btstack_port_esp32.h>
#include <btstack_run_loop.h>
#include <uni.h>
//#include <hci_dump.h>
//#include <hci_dump_embedded_stdout.h>
}

#ifndef CONFIG_BLUEPAD32_PLATFORM_CUSTOM
#error "Bluepad32 must be built with CONFIG_BLUEPAD32_PLATFORM_CUSTOM=y (sdkconfig.defaults.esp32_vga)"
#endif

namespace hal {

static const char *TAG = "bp32_pad";
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static GamepadState shared;                  // written by the BT task, read by Input
static uni_hid_device_t *active = nullptr;   // the pad that plays

static int16_t clampStick(int32_t v) {
  if (v < GamepadState::STICK_MIN) return GamepadState::STICK_MIN;
  if (v > GamepadState::STICK_MAX) return GamepadState::STICK_MAX;
  return (int16_t)v;
}

// Bluepad32 dpad: RIGHT = bit 2, LEFT = bit 3; GamepadState has them swapped.
static GamepadState convert(const uni_gamepad_t *gp) {
  GamepadState s;
  memset(&s, 0, sizeof(s));
  s.connected = true;

  if (gp->dpad & DPAD_UP)    s.dpad |= GamepadState::UP;
  if (gp->dpad & DPAD_DOWN)  s.dpad |= GamepadState::DOWN;
  if (gp->dpad & DPAD_LEFT)  s.dpad |= GamepadState::LEFT;
  if (gp->dpad & DPAD_RIGHT) s.dpad |= GamepadState::RIGHT;

  s.x = clampStick(gp->axis_x);
  s.y = clampStick(gp->axis_y);                 // negative is up

  if (gp->buttons & BUTTON_A)          s.buttons |= GamepadState::A;
  if (gp->buttons & BUTTON_B)          s.buttons |= GamepadState::B;
  if (gp->buttons & BUTTON_X)          s.buttons |= GamepadState::X;
  if (gp->buttons & BUTTON_Y)          s.buttons |= GamepadState::Y;
  if (gp->buttons & BUTTON_SHOULDER_L) s.buttons |= GamepadState::L1;
  if (gp->buttons & BUTTON_SHOULDER_R) s.buttons |= GamepadState::R1;
  if (gp->buttons & BUTTON_TRIGGER_L)  s.buttons |= GamepadState::L2;
  if (gp->buttons & BUTTON_TRIGGER_R)  s.buttons |= GamepadState::R2;
  if (gp->misc_buttons & MISC_BUTTON_SELECT) s.buttons |= GamepadState::SELECT;
  if (gp->misc_buttons & MISC_BUTTON_START)  s.buttons |= GamepadState::START;
  if (gp->misc_buttons & MISC_BUTTON_SYSTEM) s.buttons |= GamepadState::SYSTEM;
  return s;
}

static void publish(const GamepadState &s) {
  portENTER_CRITICAL(&lock);
  shared = s;
  portEXIT_CRITICAL(&lock);
}

// ---- Bluepad32 custom platform ---------------------------------------------

static void onInit(int, const char **) {
  ESP_LOGI(TAG, "platform init");
}

static void onInitComplete(void) {
  uni_bt_start_scanning_and_autoconnect_unsafe();
  uni_bt_allow_incoming_connections(true);
  uni_bt_enable_service_safe(false);   // sin anuncio BLE
}

static uni_error_t onDeviceDiscovered(bd_addr_t addr, const char *name, uint16_t cod, uint8_t rssi) {
  ESP_LOGI(TAG, "discovered addr=%02X:%02X:%02X:%02X:%02X:%02X name='%s' cod=0x%04X rssi=%d",
           addr[0], addr[1], addr[2], addr[3], addr[4], addr[5],
           name ? name : "<null>", cod, (int8_t)rssi);
  return UNI_ERROR_SUCCESS;
}

static void onDeviceConnected(uni_hid_device_t *d) {
  ESP_LOGI(TAG, "device connected: %p", d);
}

static void onDeviceDisconnected(uni_hid_device_t *d) {
  ESP_LOGI(TAG, "device disconnected: %p", d);
  if (d == active) {
    active = nullptr;
    publish(GamepadState{});                    // connected = false
  }
}

static uni_error_t onDeviceReady(uni_hid_device_t *d) {
  if (!active) active = d;
  uni_bt_stop_scanning_safe();         // ya hay mando
  uni_bt_start_scanning_and_autoconnect_safe();
  return UNI_ERROR_SUCCESS;
}

static void onControllerData(uni_hid_device_t *d, uni_controller_t *ctl) {
  if (ctl->klass != UNI_CONTROLLER_CLASS_GAMEPAD) return;
  if (!active) active = d;                      // the first pad plays
  if (d != active) return;
  publish(convert(&ctl->gamepad));
}

static const uni_property_t *getProperty(uni_property_idx_t) {
  return nullptr;
}

static void onOobEvent(uni_platform_oob_event_t event, void *) {
  ESP_LOGI(TAG, "oob event: %d", (int)event);
}

static uni_platform *platform() {
  static uni_platform p;                        // zero-initialised
  p.name = "galagino";
  p.init = onInit;
  p.on_init_complete = onInitComplete;
  p.on_device_discovered = onDeviceDiscovered;
  p.on_device_connected = onDeviceConnected;
  p.on_device_disconnected = onDeviceDisconnected;
  p.on_device_ready = onDeviceReady;
  p.on_controller_data = onControllerData;
  p.get_property = getProperty;
  p.on_oob_event = onOobEvent;
  return &p;
}

// btstack_init() and btstack_run_loop_execute() must run in the same task, and
// the run loop never returns: BTstack gets a task of its own
static void btTask(void *) {
  btstack_init();
  //hci_dump_init(hci_dump_embedded_stdout_get_instance());
  uni_platform_set_custom(platform());
  uni_init(0, nullptr);
  btstack_run_loop_execute();
  vTaskDelete(nullptr);
}

void Gamepad::begin() {
  // core 0 with the BT controller; priority below the video/emulation tasks
  xTaskCreatePinnedToCore(btTask, "bluepad32", 8192, nullptr, 2, nullptr, 1);
  //while (true) vTaskDelay(pdMS_TO_TICKS(1000));   // sin vídeo ni emulador
}

bool Gamepad::read(GamepadState &s) {
  portENTER_CRITICAL(&lock);
  s = shared;
  portEXIT_CRITICAL(&lock);
  return s.connected;
}

} // namespace hal

#endif // HAL_GAMEPAD_BT
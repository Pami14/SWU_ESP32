// TMC2209 standalone STEP/DIR winding machine control (ESP32, ESP-IDF)
//
// The motor (direct drive, no gearbox) turns a frame that winds up silk.
//
// Frame (selected on the web page):
//   4well frame   fixed, h 10 / l 192 / w 95 mm
//   user defined  h / l / w editable on the web page
//   manual mode   no frame, constant speed (rpm), started from the web page or the switch
//
// Options (frame modes only), each with its own distance (m) and speed (rpm):
//   Length  winds the distance around the length of the frame: turn = 2 x (l + h)
//   Width   winds the distance around the width of the frame:  turn = 2 x (w + h)
//   The motor turns until the distance is used up (counted in steps).
//
// 3-position SPDT switch (ON-OFF-ON):
//   left = Length (see LENGTH_ON_LEFT), right = Width
//   - side: start / continue the option, center: pause (the remaining distance is kept)
//   - while an option is unfinished, the other side does nothing
//   - after a finished option, and after power-up, the switch must go to center first
//   Manual mode: either side runs the motor, center stops it.
//
// All settings are stored in flash (NVS) and loaded at start-up.
// The state and the settings are sent over the serial port.
//
// Step pulses are generated in hardware by the LEDC peripheral (50 % duty square wave) and
// counted by the PCNT peripheral, so the distance is exact. MS1 = MS2 = GND -> 1/8 microstepping.

#include <atomic>
#include <cmath>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "nvs.h"

// 1 = count the step pulses with the PCNT peripheral (ESP-IDF 5.x, exact)
// 0 = calculate the steps from the step frequency (works on any version, less exact)
#define STEP_COUNT_USE_PCNT 1
#if STEP_COUNT_USE_PCNT
#include "driver/pulse_cnt.h"
#endif

// ---- WiFi ----
// 0 = ESP32 creates its own network (open http://192.168.4.1)
// 1 = ESP32 joins your router (the IP address is printed on the serial port)
#define WIFI_USE_STA 0

static constexpr const char *AP_SSID  = "TMC2209-Motor";
static constexpr const char *AP_PASS  = "motor1234";        // at least 8 characters
static constexpr const char *STA_SSID = "YOUR_WIFI_NAME";
static constexpr const char *STA_PASS = "YOUR_WIFI_PASSWORD";

// ---- Pins ----
static constexpr gpio_num_t PIN_STEP = GPIO_NUM_25;
static constexpr gpio_num_t PIN_DIR  = GPIO_NUM_26;
static constexpr gpio_num_t PIN_EN   = GPIO_NUM_27;   // active LOW

// 3-position SPDT switch (ON-OFF-ON): common -> GND, each side contact -> 220 ohm -> GPIO.
// Internal pull-ups, active LOW.
static constexpr gpio_num_t PIN_SW_LEFT  = GPIO_NUM_32;
static constexpr gpio_num_t PIN_SW_RIGHT = GPIO_NUM_33;
static constexpr uint32_t   SW_POLL_MS     = 10;
static constexpr uint32_t   SW_DEBOUNCE_MS = 20;          // position must be stable this long
static constexpr bool       LENGTH_ON_LEFT = true;        // false: left = Width, right = Length

// RGB status LED (PWM), one series resistor per colour leg (see README)
static constexpr gpio_num_t PIN_LED_R = GPIO_NUM_23;
static constexpr gpio_num_t PIN_LED_G = GPIO_NUM_19;
static constexpr gpio_num_t PIN_LED_B = GPIO_NUM_18;
static constexpr bool       LED_COMMON_ANODE = false;   // false = common cathode (common pin to GND)
                                                        // true  = common anode (common pin to 3V3)
static constexpr float      LED_SCALE_R = 0.4f;         // brightness balance per colour (0.0 to 1.0)
static constexpr float      LED_SCALE_G = 1.0f;
static constexpr float      LED_SCALE_B = 1.0f;

// ---- Motor config ----
static constexpr uint32_t MICROSTEPS    = 8;
static constexpr uint32_t STEPS_PER_REV = 200 * MICROSTEPS;               // 1.8 deg motor -> 1600
static constexpr float    SPS_PER_RPM   = (float)STEPS_PER_REV / 60.0f;   // steps/s per rpm

static constexpr int      MIN_RPM       = 5;
static constexpr int      MAX_RPM       = 200;
static constexpr float    START_RPM     = 10.0f;     // ramps start/end here (or at the set speed if lower)
static constexpr float    ACCEL_RPM_S   = 60.0f;     // acceleration: 10 -> 100 rpm in 1.5 s
static constexpr float    DECEL_RPM_S   = 90.0f;     // braking: 100 -> 10 rpm in 1 s

static constexpr float    MIN_MM        = 1.0f;      // frame dimensions
static constexpr float    MAX_MM        = 1000.0f;
static constexpr float    MIN_DIST_M    = 0.01f;     // winding distance
static constexpr float    MAX_DIST_M    = 100.0f;

// 4well frame (fixed)
static constexpr float    FRAME4_H_MM   = 10.0f;
static constexpr float    FRAME4_L_MM   = 192.0f;
static constexpr float    FRAME4_W_MM   = 95.0f;

static constexpr int      UPDATE_MS     = 10;        // motion update interval

// ---- LED blink timing ----
static constexpr float    LED_BLINK_SLOW_MS   = 1600.0f;   // option blink period at the start
static constexpr float    LED_BLINK_FAST_MS   = 250.0f;    // option blink period just before the end
static constexpr float    LED_MANUAL_BLINK_MS = 800.0f;    // manual mode while running
static constexpr float    LED_FAULT_BLINK_MS  = 200.0f;    // wiring fault (both switch inputs LOW)
static constexpr int      LED_UPDATE_MS       = 20;

// ---- Types ----
enum Prog      { PROG_NONE = 0, PROG_LENGTH = 1, PROG_WIDTH = 2, PROG_MANUAL = 3 };
enum UiState   { ST_IDLE = 0, ST_WAIT_CENTER = 1, ST_RUNNING = 2, ST_PAUSED = 3 };
enum SwitchPos { SW_CENTER = 0, SW_LEFT = 1, SW_RIGHT = 2, SW_INVALID = 3, SW_UNKNOWN = 4 };
enum Frame     { FRAME_4WELL = 0, FRAME_USER = 1, FRAME_MANUAL = 2 };
enum WebCmd    { CMD_NONE = 0, CMD_LENGTH = 1, CMD_WIDTH = 2, CMD_CANCEL = 3 };

// ---- Settings (stored in flash) ----
static constexpr uint32_t SETTINGS_MAGIC = 0x544D4333;   // "TMC3", change when the struct changes

struct Settings {
  uint32_t magic;
  int32_t  frame;                       // Frame
  float    user_h, user_l, user_w;      // user defined frame (mm)
  int32_t  manual_rpm;
  int32_t  forward;                     // 1 = forward, 0 = reverse
  float    len_dist_m;                  // option length: distance (m)
  int32_t  len_rpm;                     // option length: speed (rpm)
  float    wid_dist_m;                  // option width: distance (m)
  int32_t  wid_rpm;                     // option width: speed (rpm)
};

static Settings default_settings() {
  Settings s = {};
  s.magic      = SETTINGS_MAGIC;
  s.frame      = FRAME_4WELL;
  s.user_h     = 1.0f;
  s.user_l     = 1.0f;
  s.user_w     = 1.0f;
  s.manual_rpm = 100;
  s.forward    = 1;
  s.len_dist_m = 1.0f;
  s.len_rpm    = 100;
  s.wid_dist_m = 1.0f;
  s.wid_rpm    = 100;
  return s;
}

template <typename T> static T clampv(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void sanitize(Settings &s) {
  s.magic      = SETTINGS_MAGIC;
  s.frame      = clampv<int32_t>(s.frame, FRAME_4WELL, FRAME_MANUAL);
  s.user_h     = clampv(s.user_h, MIN_MM, MAX_MM);
  s.user_l     = clampv(s.user_l, MIN_MM, MAX_MM);
  s.user_w     = clampv(s.user_w, MIN_MM, MAX_MM);
  s.manual_rpm = clampv<int32_t>(s.manual_rpm, MIN_RPM, MAX_RPM);
  s.forward    = s.forward ? 1 : 0;
  s.len_dist_m = clampv(s.len_dist_m, MIN_DIST_M, MAX_DIST_M);
  s.len_rpm    = clampv<int32_t>(s.len_rpm, MIN_RPM, MAX_RPM);
  s.wid_dist_m = clampv(s.wid_dist_m, MIN_DIST_M, MAX_DIST_M);
  s.wid_rpm    = clampv<int32_t>(s.wid_rpm, MIN_RPM, MAX_RPM);
}

static bool settings_equal(const Settings &a, const Settings &b, bool ignore_manual_rpm) {
  return a.frame == b.frame &&
         a.user_h == b.user_h && a.user_l == b.user_l && a.user_w == b.user_w &&
         (ignore_manual_rpm || a.manual_rpm == b.manual_rpm) &&
         a.forward == b.forward &&
         a.len_dist_m == b.len_dist_m && a.len_rpm == b.len_rpm &&
         a.wid_dist_m == b.wid_dist_m && a.wid_rpm == b.wid_rpm;
}

static Settings          g_cfg;
static SemaphoreHandle_t g_cfg_mtx = nullptr;

static Settings cfg_get() {
  xSemaphoreTake(g_cfg_mtx, portMAX_DELAY);
  Settings c = g_cfg;
  xSemaphoreGive(g_cfg_mtx);
  return c;
}

static const char *frame_text(int f) {
  switch (f) {
    case FRAME_USER:   return "user";
    case FRAME_MANUAL: return "manual";
    default:           return "4well";
  }
}

static const char *dir_text(bool forward) { return forward ? "forward" : "reverse"; }

static void print_settings(const char *prefix, const Settings &c) {
  printf("%s frame=%s  dir=%s  manual=%d rpm  length=%.3f m @ %d rpm  width=%.3f m @ %d rpm  "
         "user frame h=%.1f l=%.1f w=%.1f mm\n",
         prefix, frame_text(c.frame), dir_text(c.forward != 0), (int)c.manual_rpm,
         c.len_dist_m, (int)c.len_rpm, c.wid_dist_m, (int)c.wid_rpm,
         c.user_h, c.user_l, c.user_w);
}

// ---- Flash storage (NVS) ----
static void settings_load() {
  Settings s = default_settings();
  bool loaded = false;

  nvs_handle_t h;
  if (nvs_open("motor", NVS_READONLY, &h) == ESP_OK) {
    Settings tmp = {};
    size_t sz = sizeof(tmp);
    if (nvs_get_blob(h, "cfg", &tmp, &sz) == ESP_OK && sz == sizeof(tmp) && tmp.magic == SETTINGS_MAGIC) {
      s = tmp;
      loaded = true;
    }
    nvs_close(h);
  }
  sanitize(s);

  xSemaphoreTake(g_cfg_mtx, portMAX_DELAY);
  g_cfg = s;
  xSemaphoreGive(g_cfg_mtx);

  print_settings(loaded ? "SETTINGS: loaded from flash:" : "SETTINGS: defaults (nothing stored):", s);
}

static void settings_save(const Settings &s) {
  nvs_handle_t h;
  if (nvs_open("motor", NVS_READWRITE, &h) != ESP_OK) {
    printf("ERROR: could not open flash storage\n");
    return;
  }
  esp_err_t e = nvs_set_blob(h, "cfg", &s, sizeof(s));
  if (e == ESP_OK) e = nvs_commit(h);
  nvs_close(h);
  if (e != ESP_OK) printf("ERROR: could not store the settings in flash\n");
}

// Stores the settings (and writes to flash only if something changed)
static bool cfg_store(const Settings &n) {
  xSemaphoreTake(g_cfg_mtx, portMAX_DELAY);
  const bool changed = !settings_equal(g_cfg, n, false);
  g_cfg = n;
  xSemaphoreGive(g_cfg_mtx);
  if (changed) settings_save(n);
  return changed;
}

// ---- Frame geometry ----
static void frame_dims(const Settings &c, float &h, float &l, float &w) {
  if (c.frame == FRAME_4WELL)      { h = FRAME4_H_MM; l = FRAME4_L_MM; w = FRAME4_W_MM; }
  else if (c.frame == FRAME_USER)  { h = c.user_h;    l = c.user_l;    w = c.user_w; }
  else                             { h = 0.0f;        l = 0.0f;        w = 0.0f; }
}

// Winding length of one turn around the frame
static float circumference_mm(const Settings &c, int prog) {
  float h, l, w;
  frame_dims(c, h, l, w);
  return (prog == PROG_LENGTH) ? 2.0f * (l + h) : 2.0f * (w + h);
}

// ---- Shared state (web server / switch task / LED task <-> motion task) ----
static std::atomic<int>  g_active{PROG_NONE};       // unfinished option (running or paused)
static std::atomic<int>  g_active_ui{PROG_NONE};    // what is shown as active (option or manual)
static std::atomic<bool> g_active_web{false};       // true = started from the web page
static std::atomic<bool> g_web_run{false};          // web option: run (true) or paused (false)
static std::atomic<bool> g_manual_web{false};       // manual mode started from the web page
static std::atomic<bool> g_armed{false};            // switch has been in center, it may start things
static std::atomic<bool> g_busy{false};             // an option is active or the motor is turning
static std::atomic<int>  g_state{ST_WAIT_CENTER};
static std::atomic<int>  g_cur_rpm{0};
static std::atomic<int>  g_remaining_steps{0};
static std::atomic<int>  g_total_steps{0};
static std::atomic<int>  g_prog_dist_um{0};         // distance of the active option in micrometres
static std::atomic<int>  g_prog_rpm{0};
static std::atomic<int>  g_web_cmd{CMD_NONE};

static std::atomic<int>  g_switch{SW_UNKNOWN};      // last valid debounced position
static std::atomic<bool> g_switch_fault{false};     // both inputs LOW

static const char *prog_text(int p) {
  switch (p) {
    case PROG_LENGTH: return "length";
    case PROG_WIDTH:  return "width";
    case PROG_MANUAL: return "manual";
    default:          return "none";
  }
}

static const char *switch_text(int pos) {
  switch (pos) {
    case SW_LEFT:   return "left";
    case SW_RIGHT:  return "right";
    case SW_CENTER: return "center";
    default:        return "unknown";
  }
}

// Switch position as seen by the motion logic (a wiring fault counts as "no valid position")
static int effective_switch() {
  return g_switch_fault.load() ? (int)SW_INVALID : g_switch.load();
}

// Which switch side belongs to which option
static int side_of(int prog) {
  const bool left = ((prog == PROG_LENGTH) == LENGTH_ON_LEFT);
  return left ? SW_LEFT : SW_RIGHT;
}

static int prog_of_side(int sw) {
  return ((sw == SW_LEFT) == LENGTH_ON_LEFT) ? PROG_LENGTH : PROG_WIDTH;
}

// ---- LEDC step generator ----
static constexpr ledc_mode_t     STEP_MODE    = LEDC_LOW_SPEED_MODE;
static constexpr ledc_timer_t    STEP_TIMER   = LEDC_TIMER_0;
static constexpr ledc_channel_t  STEP_CHANNEL = LEDC_CHANNEL_0;
static constexpr uint32_t        STEP_DUTY    = 512;      // 50 % of 10 bit

static void step_gen_init() {
  ledc_timer_config_t t = {};
  t.speed_mode      = STEP_MODE;
  t.duty_resolution = LEDC_TIMER_10_BIT;
  t.timer_num       = STEP_TIMER;
  t.freq_hz         = 1000;
  t.clk_cfg         = LEDC_AUTO_CLK;
  ledc_timer_config(&t);

  ledc_channel_config_t c = {};
  c.gpio_num   = PIN_STEP;
  c.speed_mode = STEP_MODE;
  c.channel    = STEP_CHANNEL;
  c.intr_type  = LEDC_INTR_DISABLE;
  c.timer_sel  = STEP_TIMER;
  c.duty       = 0;
  c.hpoint     = 0;
  ledc_channel_config(&c);
}

static void step_gen_set_rpm(float rpm) {
  uint32_t freq = (uint32_t)(rpm * SPS_PER_RPM);
  if (freq < 100) freq = 100;
  ledc_set_freq(STEP_MODE, STEP_TIMER, freq);
}

static void step_gen_start() {
  ledc_set_duty(STEP_MODE, STEP_CHANNEL, STEP_DUTY);
  ledc_update_duty(STEP_MODE, STEP_CHANNEL);
}

static void step_gen_stop() {
  ledc_set_duty(STEP_MODE, STEP_CHANNEL, 0);
  ledc_update_duty(STEP_MODE, STEP_CHANNEL);
}

// ---- Step counter ----
// PCNT counts the rising edges on the STEP pin (the same pin that LEDC drives).
// The hardware counter wraps at PCNT_WRAP, the difference between two reads is used.
static constexpr int PCNT_WRAP = 30000;

#if STEP_COUNT_USE_PCNT
static pcnt_unit_handle_t g_pcnt_unit = nullptr;
static int                g_pcnt_last = 0;
#endif

static void steps_counter_init() {
#if STEP_COUNT_USE_PCNT
  pcnt_unit_config_t uc = {};
  uc.high_limit = PCNT_WRAP;
  uc.low_limit  = -1;
  if (pcnt_new_unit(&uc, &g_pcnt_unit) != ESP_OK) {
    printf("ERROR: PCNT unit could not be created, using calculated steps\n");
    g_pcnt_unit = nullptr;
    return;
  }

  pcnt_chan_config_t cc = {};
  cc.edge_gpio_num  = PIN_STEP;
  cc.level_gpio_num = -1;
  pcnt_channel_handle_t chan = nullptr;
  if (pcnt_new_channel(g_pcnt_unit, &cc, &chan) != ESP_OK ||
      pcnt_channel_set_edge_action(chan, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                   PCNT_CHANNEL_EDGE_ACTION_HOLD) != ESP_OK) {
    printf("ERROR: PCNT channel could not be set up, using calculated steps\n");
    g_pcnt_unit = nullptr;
    return;
  }

  // Note: gpio_set_direction() must NOT be called on the STEP pad here. It would connect the pad
  // to the plain GPIO output and detach the LEDC step signal, and the motor would not turn.
  // PCNT enables the input buffer of the pad by itself, the LEDC output stays connected.

  pcnt_unit_enable(g_pcnt_unit);
  pcnt_unit_clear_count(g_pcnt_unit);
  pcnt_unit_start(g_pcnt_unit);
  g_pcnt_last = 0;
#endif
}

// Number of step pulses since the last call.
// freq_hz / dt_ms are only used for the calculated fallback.
static int steps_since_last(float freq_hz, int dt_ms) {
#if STEP_COUNT_USE_PCNT
  static int  zero_ms     = 0;
  static bool pcnt_failed = false;
  if (g_pcnt_unit && !pcnt_failed) {
    int v = 0;
    pcnt_unit_get_count(g_pcnt_unit, &v);
    int d = v - g_pcnt_last;
    if (d < 0) d += PCNT_WRAP;
    g_pcnt_last = v;

    // Safety: if the motor should be stepping but PCNT sees no pulses for 0.5 s, PCNT cannot
    // read the pad. Switch to calculated steps, so that options still finish.
    if (d == 0 && freq_hz > 100.0f && dt_ms > 0) zero_ms += dt_ms; else zero_ms = 0;
    if (zero_ms > 500) {
      pcnt_failed = true;
      printf("WARNING: PCNT sees no step pulses, using calculated steps (distance is less exact)\n");
    }
    return d;
  }
#endif
  static double acc = 0.0;
  acc += (double)freq_hz * (double)dt_ms / 1000.0;
  const int d = (int)acc;
  acc -= d;
  return d;
}

// ---- RGB status LED (LEDC PWM on its own timer, 5 kHz, 8 bit) ----
static constexpr ledc_timer_t   LED_TIMER = LEDC_TIMER_1;
static constexpr ledc_channel_t LED_CH_R  = LEDC_CHANNEL_1;
static constexpr ledc_channel_t LED_CH_G  = LEDC_CHANNEL_2;
static constexpr ledc_channel_t LED_CH_B  = LEDC_CHANNEL_3;

static void rgb_write(ledc_channel_t ch, uint8_t value, float scale) {
  uint32_t duty = (uint32_t)((float)value * scale * 256.0f / 255.0f);   // 0..256 (256 = always on)
  if (duty > 256) duty = 256;
  if (LED_COMMON_ANODE) duty = 256 - duty;                              // common anode: LOW = on
  ledc_set_duty(STEP_MODE, ch, duty);
  ledc_update_duty(STEP_MODE, ch);
}

static void rgb_set(uint8_t r, uint8_t g, uint8_t b) {
  rgb_write(LED_CH_R, r, LED_SCALE_R);
  rgb_write(LED_CH_G, g, LED_SCALE_G);
  rgb_write(LED_CH_B, b, LED_SCALE_B);
}

static void rgb_init() {
  ledc_timer_config_t t = {};
  t.speed_mode      = STEP_MODE;
  t.duty_resolution = LEDC_TIMER_8_BIT;
  t.timer_num       = LED_TIMER;
  t.freq_hz         = 5000;
  t.clk_cfg         = LEDC_AUTO_CLK;
  ledc_timer_config(&t);

  const struct { gpio_num_t pin; ledc_channel_t ch; } leds[] = {
    { PIN_LED_R, LED_CH_R }, { PIN_LED_G, LED_CH_G }, { PIN_LED_B, LED_CH_B },
  };
  for (const auto &l : leds) {
    ledc_channel_config_t c = {};
    c.gpio_num   = l.pin;
    c.speed_mode = STEP_MODE;
    c.channel    = l.ch;
    c.intr_type  = LEDC_INTR_DISABLE;
    c.timer_sel  = LED_TIMER;
    c.duty       = LED_COMMON_ANODE ? 256 : 0;      // off
    c.hpoint     = 0;
    ledc_channel_config(&c);
  }
  rgb_set(0, 0, 0);
}

// ---- GPIO helpers ----
static void gpio_setup() {
  gpio_config_t io = {};
  io.pin_bit_mask = (1ULL << PIN_DIR) | (1ULL << PIN_EN);
  io.mode         = GPIO_MODE_OUTPUT;
  io.pull_up_en   = GPIO_PULLUP_DISABLE;
  io.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io.intr_type    = GPIO_INTR_DISABLE;
  gpio_config(&io);

  gpio_config_t sw = {};
  sw.pin_bit_mask = (1ULL << PIN_SW_LEFT) | (1ULL << PIN_SW_RIGHT);
  sw.mode         = GPIO_MODE_INPUT;
  sw.pull_up_en   = GPIO_PULLUP_ENABLE;       // active LOW switch
  sw.pull_down_en = GPIO_PULLDOWN_DISABLE;
  sw.intr_type    = GPIO_INTR_DISABLE;
  gpio_config(&sw);

  gpio_set_level(PIN_EN, 1);    // driver disabled
  gpio_set_level(PIN_DIR, 0);
}

static void driver_enable() { gpio_set_level(PIN_EN, 0); }

static void set_dir(bool forward) {
  gpio_set_level(PIN_DIR, forward ? 1 : 0);
  vTaskDelay(pdMS_TO_TICKS(2));                 // DIR setup time
}

// ---- Switch ----
static int read_switch_raw() {
  const bool left  = gpio_get_level(PIN_SW_LEFT)  == 0;    // active LOW
  const bool right = gpio_get_level(PIN_SW_RIGHT) == 0;
  if (left && right) return SW_INVALID;                    // wiring fault
  if (left)          return SW_LEFT;
  if (right)         return SW_RIGHT;
  return SW_CENTER;                                        // both HIGH = nothing selected
}

static void switch_task(void *) {
  int candidate = read_switch_raw();
  int64_t since = esp_timer_get_time();
  int accepted  = -1;                  // -1 so the start position is reported once
  bool warned   = false;

  while (true) {
    const int raw = read_switch_raw();
    const int64_t now = esp_timer_get_time();

    if (raw != candidate) {
      candidate = raw;
      since = now;
      warned = false;
    } else if ((now - since) / 1000 >= (int64_t)SW_DEBOUNCE_MS) {
      if (candidate == SW_INVALID) {
        g_switch_fault = true;                             // treated like "pause" by the motion logic
        if (!warned) {
          printf("SWITCH: both inputs LOW, invalid (check wiring)\n");
          warned = true;
        }
      } else {
        g_switch_fault = false;
        if (candidate != accepted) {
          accepted = candidate;
          g_switch = accepted;
          if (accepted == SW_LEFT)       printf("SWITCH: left (option 1)\n");
          else if (accepted == SW_RIGHT) printf("SWITCH: right (option 2)\n");
          else                           printf("SWITCH: center (nothing selected)\n");
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(SW_POLL_MS));
  }
}

// ---- Motion / options ----
// Speed (rpm) from which the remaining steps can still be braked down to start_rpm.
static float v_down_rpm(int remaining_steps, float start_rpm) {
  const float v0 = start_rpm * SPS_PER_RPM;                 // steps/s
  const float a  = DECEL_RPM_S * SPS_PER_RPM;               // steps/s^2
  return sqrtf(v0 * v0 + 2.0f * a * (float)remaining_steps) / SPS_PER_RPM;
}

static float remaining_m() {
  const int total = g_total_steps.load();
  if (total <= 0) return 0.0f;
  return ((float)g_prog_dist_um.load() / 1.0e6f) * ((float)g_remaining_steps.load() / (float)total);
}

static void begin_program(int which, bool from_web, const Settings &cfg) {
  const float circ    = circumference_mm(cfg, which);
  const float dist_m  = (which == PROG_LENGTH) ? cfg.len_dist_m : cfg.wid_dist_m;
  const int   rpm     = (which == PROG_LENGTH) ? cfg.len_rpm : cfg.wid_rpm;
  const float dist_mm = dist_m * 1000.0f;

  long long steps = llroundf(dist_mm / circ * (float)STEPS_PER_REV);
  if (steps < 1) steps = 1;
  if (steps > 2000000000LL) steps = 2000000000LL;

  g_total_steps     = (int)steps;
  g_remaining_steps = (int)steps;
  g_prog_dist_um    = (int)(dist_mm * 1000.0f);
  g_prog_rpm        = rpm;
  g_active_web      = from_web;
  g_web_run         = from_web;
  g_active          = which;
  g_armed           = false;
  printf("PROGRAM: %s started (%s), distance=%.3f m, %d steps (%.2f turns of %.1f mm), speed=%d rpm\n",
         prog_text(which), from_web ? "web" : "switch", dist_m, (int)steps,
         (double)steps / (double)STEPS_PER_REV, circ, rpm);
}

static void motion_task(void *) {
  bool  moving     = false;      // step generator running (including ramps)
  bool  cancelling = false;
  float cur        = 0.0f;       // current speed in rpm
  float freq_hz    = 0.0f;       // current step frequency
  int   report_ms  = 0;
  int64_t last     = esp_timer_get_time();

  steps_since_last(0.0f, 0);     // reset the reference

  while (true) {
    vTaskDelay(pdMS_TO_TICKS(UPDATE_MS));
    const int64_t now = esp_timer_get_time();
    const int dt_ms = (int)((now - last) / 1000);
    last = now;

    const Settings cfg = cfg_get();
    const bool manual_mode = (cfg.frame == FRAME_MANUAL);
    const int sw = effective_switch();
    int active = g_active.load();

    // Steps used since the last tick are taken from the remaining steps of the active option
    auto consume = [&](int steps) {
      if (active != PROG_NONE && steps > 0) {
        int rem = g_remaining_steps.load() - steps;
        if (rem < 0) rem = 0;
        g_remaining_steps = rem;
      }
    };
    consume(steps_since_last(freq_hz, dt_ms));

    // 1) Commands from the web page
    const int cmd = g_web_cmd.exchange(CMD_NONE);
    if (!manual_mode) {
      g_manual_web = false;
      if (cmd == CMD_LENGTH || cmd == CMD_WIDTH) {
        const int which = (cmd == CMD_LENGTH) ? PROG_LENGTH : PROG_WIDTH;
        if (active == PROG_NONE) {
          begin_program(which, true, cfg);
          active = which;
        } else if (active == which && g_active_web.load()) {
          g_web_run = !g_web_run.load();
        }
      } else if (cmd == CMD_CANCEL && active != PROG_NONE) {
        cancelling = true;
      }
    }

    // 2) Arm / start from the switch
    if (manual_mode) {
      if (sw == SW_CENTER && !g_armed.load()) {
        g_armed = true;
        printf("READY: switch in center, switch start armed\n");
      }
    } else if (active == PROG_NONE) {
      if (sw == SW_CENTER) {
        if (!g_armed.load()) {
          g_armed = true;
          printf("READY: switch in center, options armed\n");
        }
      } else if (g_armed.load() && (sw == SW_RIGHT || sw == SW_LEFT)) {
        begin_program(prog_of_side(sw), false, cfg);
        active = g_active.load();
      }
    }

    // 3) Should the motor run now, and how fast?
    bool  want    = false;
    bool  limited = false;           // an option with a step budget (not manual mode)
    float target  = 0.0f;

    if (manual_mode) {
      target = (float)cfg.manual_rpm;
      const bool by_switch = g_armed.load() && (sw == SW_LEFT || sw == SW_RIGHT);
      want = g_manual_web.load() || by_switch;
    } else if (active != PROG_NONE) {
      target  = (float)g_prog_rpm.load();
      limited = true;
      if (!cancelling) {
        if (g_active_web.load()) want = g_web_run.load();
        else                     want = (sw == side_of(active));
      }
    }
    const float start = (target < START_RPM) ? target : START_RPM;

    auto stop_motor = [&]() {
      step_gen_stop();
      freq_hz = 0.0f;
      moving  = false;
      cur     = 0.0f;
    };

    auto end_program = [&](const char *what) {
      printf("PROGRAM: %s %s\n", prog_text(active), what);
      g_active          = PROG_NONE;
      g_active_web      = false;
      g_web_run         = false;
      g_armed           = false;
      g_remaining_steps = 0;
      g_total_steps     = 0;
      cancelling        = false;
      active            = PROG_NONE;
      printf("WAIT: move the switch to center to arm the next option\n");
    };

    // 4) Start the motor (new ramp up from the start speed)
    if (want && !moving) {
      set_dir(cfg.forward != 0);
      cur = start;
      freq_hz = cur * SPS_PER_RPM;
      step_gen_set_rpm(cur);
      step_gen_start();
      moving = true;
      report_ms = 0;
      if (limited) {
        printf("PROGRAM: %s running  speed=%d rpm  dir=%s  remaining=%.3f m\n",
               prog_text(active), (int)target, dir_text(cfg.forward != 0), remaining_m());
      } else {
        printf("MANUAL: running at %d rpm  dir=%s\n", (int)target, dir_text(cfg.forward != 0));
      }
    }

    // 5) Update the speed, finish or pause
    if (moving) {
      const int rem = g_remaining_steps.load();

      if (want) {
        if (cur < target)      { cur += ACCEL_RPM_S * (float)dt_ms / 1000.0f; if (cur > target) cur = target; }
        else if (cur > target) { cur -= DECEL_RPM_S * (float)dt_ms / 1000.0f; if (cur < target) cur = target; }
      } else {
        cur -= DECEL_RPM_S * (float)dt_ms / 1000.0f;          // pause / stop: brake
      }
      if (limited) {                                          // brake so the option ends at the start speed
        const float vd = v_down_rpm(rem, start);
        if (cur > vd) cur = vd;
      }

      if (limited && rem <= 0) {                              // distance used up
        stop_motor();
        end_program("finished");
      } else if (!want && cur <= start) {                     // stopped
        stop_motor();
        if (limited) {
          consume(steps_since_last(0.0f, 0));                 // pulses between the last read and the stop
          if (g_remaining_steps.load() <= 0) end_program("finished");
          else printf("PROGRAM: %s paused, remaining=%.3f m\n", prog_text(active), remaining_m());
        } else {
          printf("MANUAL: stopped\n");
        }
      } else {
        step_gen_set_rpm(cur);
        freq_hz = cur * SPS_PER_RPM;
        report_ms += dt_ms;
        if (report_ms >= 1000) {
          report_ms -= 1000;
          if (limited) {
            printf("RUNNING  program=%s  speed=%d rpm  dir=%s  actual=%d rpm  remaining=%.3f m  (%d of %d steps left)\n",
                   prog_text(active), (int)target, dir_text(cfg.forward != 0), (int)(cur + 0.5f),
                   remaining_m(), rem, g_total_steps.load());
          } else {
            printf("RUNNING  manual  speed=%d rpm  dir=%s  actual=%d rpm\n",
                   (int)target, dir_text(cfg.forward != 0), (int)(cur + 0.5f));
          }
        }
      }
    }

    // 6) Cancel (after the motor has stopped)
    if (cancelling && !moving && active != PROG_NONE) {
      end_program("cancelled");
    }

    // 7) Publish the state for the web page and the LED
    const bool run_now = moving && want;
    int ui_active = PROG_NONE;
    int st;
    if (manual_mode) {
      ui_active = run_now ? PROG_MANUAL : PROG_NONE;
      st = run_now ? ST_RUNNING : (g_armed.load() ? ST_IDLE : ST_WAIT_CENTER);
    } else if (active == PROG_NONE) {
      st = g_armed.load() ? ST_IDLE : ST_WAIT_CENTER;
    } else {
      ui_active = active;
      st = run_now ? ST_RUNNING : ST_PAUSED;
    }
    g_cur_rpm   = moving ? (int)(cur + 0.5f) : 0;
    g_active_ui = ui_active;
    g_state     = st;
    g_busy      = (active != PROG_NONE) || moving;
  }
}

// ---- RGB LED task ----
// green          ready (armed, switch in center)
// yellow         waiting for the switch to go to center
// blue           option length (blinking = running, solid = paused)
// magenta        option width  (blinking = running, solid = paused)
// cyan blinking  manual mode, running
// red solid      switch is on the other side while an option is unfinished (ignored)
// red fast blink wiring fault (both switch inputs LOW)
// While an option runs, the blink gets faster as the remaining distance gets smaller.
static void led_task(void *) {
  float phase = 0.0f;

  while (true) {
    vTaskDelay(pdMS_TO_TICKS(LED_UPDATE_MS));

    const int act = g_active_ui.load();
    const int st  = g_state.load();
    const int sw  = g_switch.load();

    if (g_switch_fault.load()) {
      phase += (float)LED_UPDATE_MS / LED_FAULT_BLINK_MS;
      phase -= floorf(phase);
      if (phase < 0.5f) rgb_set(255, 0, 0); else rgb_set(0, 0, 0);
      continue;
    }

    if (act == PROG_NONE) {
      phase = 0.0f;
      if (st == ST_IDLE) rgb_set(0, 255, 0);        // green: ready
      else               rgb_set(255, 255, 0);      // yellow: move the switch to center
      continue;
    }

    if (act == PROG_MANUAL) {
      phase += (float)LED_UPDATE_MS / LED_MANUAL_BLINK_MS;
      phase -= floorf(phase);
      if (phase < 0.5f) rgb_set(0, 255, 255); else rgb_set(0, 0, 0);
      continue;
    }

    const uint8_t r = (act == PROG_WIDTH) ? 255 : 0;   // length = blue, width = magenta
    const uint8_t g = 0;
    const uint8_t b = 255;
    const int other_side = (side_of(act) == SW_LEFT) ? SW_RIGHT : SW_LEFT;

    if (!g_active_web.load() && sw == other_side) {
      phase = 0.0f;
      rgb_set(255, 0, 0);                           // red: switch on the other side, ignored
    } else if (st == ST_RUNNING) {
      const float total     = (float)g_total_steps.load();
      const float remaining = (float)g_remaining_steps.load();
      float progress = (total > 0.0f) ? 1.0f - remaining / total : 0.0f;
      if (progress < 0.0f) progress = 0.0f;
      if (progress > 1.0f) progress = 1.0f;

      const float period = LED_BLINK_SLOW_MS + (LED_BLINK_FAST_MS - LED_BLINK_SLOW_MS) * progress;
      phase += (float)LED_UPDATE_MS / period;
      phase -= floorf(phase);
      if (phase < 0.5f) rgb_set(r, g, b); else rgb_set(0, 0, 0);
    } else {
      phase = 0.0f;
      rgb_set(r, g, b);                             // paused: solid option colour
    }
  }
}

// ---- Web page ----
static const char PAGE[] = R"rawliteral(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>TMC2209 Motor</title>
<style>
:root{color-scheme:light dark;--bg:#f2f2f2;--card:#fff;--fg:#1a1a1a;--mut:#666;--acc:#1565c0;--ok:#2e7d32;--bad:#c62828;--warn:#ef6c00;--line:#ccc;--f1:#9aa3ad;--f2:#6f7882;--f3:#4b535c;--lab:#d84315}
@media (prefers-color-scheme:dark){:root{--bg:#121212;--card:#1e1e1e;--fg:#eee;--mut:#999;--acc:#64b5f6;--ok:#66bb6a;--bad:#ef5350;--warn:#ffa726;--line:#444;--f1:#7b848e;--f2:#58606a;--f3:#3a4048;--lab:#ff8a65}}
body{font-family:system-ui,sans-serif;background:var(--bg);color:var(--fg);margin:0;padding:16px}
.card{max-width:440px;margin:0 auto 16px;background:var(--card);border-radius:12px;padding:16px}
h1{font-size:1.2rem;margin:0 0 12px}
.state{font-size:1.6rem;font-weight:700}
.on{background:var(--acc)!important;color:#fff!important}
.row{display:flex;gap:8px;margin:10px 0;align-items:center}
.row>*{flex:1}
.opt{display:flex;align-items:center;gap:8px;margin:10px 0}
.opt label{flex:1;display:flex;align-items:center;gap:8px}
.opt small{display:block;color:var(--mut)}
.optname{flex:1;font-weight:600}
label{color:var(--fg);font-size:.95rem}
.lab{color:var(--mut);font-size:.9rem;display:block;margin-top:8px}
input[type=number]{font-size:1.1rem;padding:8px;border:1px solid var(--line);border-radius:8px;background:transparent;color:var(--fg);width:100%;box-sizing:border-box}
input[type=range]{width:100%}
input[type=radio]{width:20px;height:20px}
button{font-size:1rem;padding:12px;border:1px solid var(--line);border-radius:8px;background:transparent;color:var(--fg)}
button:disabled,input:disabled{opacity:.45}
.gear{flex:none;padding:10px 14px;font-size:1.2rem}
.go{background:var(--ok);color:#fff;border:0;flex:none;min-width:110px}
#cancel{background:var(--bad);color:#fff;border:0}
.kv{display:flex;justify-content:space-between;color:var(--mut);margin-top:6px}
.note{color:var(--mut);font-size:.85rem;margin-top:8px}
.bar{height:10px;background:var(--line);border-radius:5px;margin:10px 0;overflow:hidden}
#barfill{height:100%;width:0;background:var(--ok)}
dialog{border:0;border-radius:12px;padding:16px;background:var(--card);color:var(--fg);max-width:380px;width:calc(100% - 32px)}
dialog::backdrop{background:rgba(0,0,0,.55)}
.dim{fill:var(--lab);font:bold 16px system-ui;paint-order:stroke;stroke:var(--card);stroke-width:3px}
</style></head><body>
<div class="card">
  <h1>Status</h1>
  <div id="state" class="state">...</div>
  <div class="bar"><div id="barfill"></div></div>
  <div class="kv"><span>Active</span><span id="active">-</span></div>
  <div class="kv"><span>Remaining distance</span><span id="remdist">-</span></div>
  <div class="kv"><span>Approx. time left</span><span id="eta">-</span></div>
  <div class="kv"><span>Actual speed</span><span><span id="cur">0</span> rpm</span></div>
  <div class="kv"><span>Switch</span><span id="sw">-</span></div>
</div>
<div class="card">
  <h1>Settings</h1>
  <div class="opt"><label><input type="radio" name="frame" id="f4" value="4well"><span>4well frame<small>h 10 / l 192 / w 95 (mm)</small></span></label></div>
  <div class="opt"><label><input type="radio" name="frame" id="fu" value="user"><span>User defined<small id="userinfo">h 1 / l 1 / w 1 (mm)</small></span></label><button id="gearUser" class="gear" title="Edit frame">&#9881;</button></div>
  <div class="opt"><label><input type="radio" name="frame" id="fm" value="manual"><span>Manual mode<small>constant speed, no frame</small></span></label><button id="rpmBtn" class="gear" style="font-size:1rem">100 rpm &#9662;</button></div>
  <div id="rpmBar" hidden>
    <div class="row"><input id="mrange" type="range" min="5" max="200" value="100"></div>
    <div class="row"><input id="mrpm" type="number" min="5" max="200" value="100"></div>
  </div>
  <div id="manualBox" hidden><div class="row"><button id="mstart" class="go" style="flex:1">Start</button></div>
    <div class="note">The switch also runs the motor in manual mode, on either side.</div></div>
  <span class="lab">Direction</span>
  <div class="row"><button id="fwd" class="on">Forward</button><button id="rev">Reverse</button></div>
  <div class="note">Settings are stored and kept after a restart. They are locked while the motor is turning or an option is unfinished.</div>
</div>
<div class="card">
  <h1>Options</h1>
  <div class="opt"><div class="optname">Option length<small id="infoLen">-</small></div><button id="bLen" class="go">Start</button><button id="gLen" class="gear" title="Settings">&#9881;</button></div>
  <div class="opt"><div class="optname">Option width<small id="infoWid">-</small></div><button id="bWid" class="go">Start</button><button id="gWid" class="gear" title="Settings">&#9881;</button></div>
  <div class="row"><button id="cancel" disabled>Cancel option</button></div>
  <div class="note" id="optnote">The switch does the same: a side starts the option, center pauses it, the same side continues it.</div>
</div>

<dialog id="dlgUser">
  <h1>User defined frame</h1>
  <svg id="frameSvg" viewBox="0 0 240 160" width="100%" role="img" aria-label="Frame with h, l and w"></svg>
  <span class="lab">h = height (mm)</span><input id="uh" type="number" min="1" max="1000" step="0.1">
  <span class="lab">l = length (mm)</span><input id="ul" type="number" min="1" max="1000" step="0.1">
  <span class="lab">w = width (mm)</span><input id="uw" type="number" min="1" max="1000" step="0.1">
  <div class="note" id="userMsg"></div>
  <div class="row"><button id="userClose">Close</button><button id="userSave" class="on">Save</button></div>
</dialog>

<dialog id="dlgOpt">
  <h1 id="optTitle">Option</h1>
  <span class="lab">Distance (m)</span><input id="optDist" type="number" min="0.01" max="100" step="0.01">
  <span class="lab">Speed (rpm)</span><input id="optRpm" type="number" min="5" max="200" step="1">
  <div class="note" id="optHint"></div>
  <div class="note" id="optMsg"></div>
  <div class="row"><button id="optClose">Close</button><button id="optSave" class="on">Save</button></div>
</dialog>

<script>
const $=id=>document.getElementById(id);
let S=null,first=true,optEdit=null;
async function api(p){try{const r=await fetch(p,{method:'POST'});return r.ok;}catch(e){return false;}}
async function set(o){const ok=await api('/api/set?'+new URLSearchParams(o));await poll();return ok;}

function drawFrame(){
  const s=12,ox=110,oy=45,Lx=10,Wy=5,H=1.6,t=1.6;
  const P=(x,y,z)=>[ox+(x-y)*0.866*s,oy+(x+y)*0.5*s-z*s];
  const pts=a=>a.map(p=>P(p[0],p[1],p[2]).map(v=>v.toFixed(1)).join(',')).join(' ');
  const poly=(a,f)=>'<polygon points="'+pts(a)+'" fill="var('+f+')" stroke="var(--fg)" stroke-width=".8" stroke-linejoin="round"/>';
  const line=(a,b)=>{const p=P(a[0],a[1],a[2]),q=P(b[0],b[1],b[2]);return '<line x1="'+p[0]+'" y1="'+p[1]+'" x2="'+q[0]+'" y2="'+q[1]+'" stroke="var(--lab)" stroke-width="2.5" stroke-linecap="round"/>';};
  const txt=(x,y,z,dx,dy,c)=>{const p=P(x,y,z);return '<text class="dim" x="'+(p[0]+dx)+'" y="'+(p[1]+dy)+'">'+c+'</text>';};
  let o='';
  o+=poly([[t,t,H],[t,Wy-t,H],[t,Wy-t,0],[t,t,0]],'--f3');
  o+=poly([[t,t,H],[Lx-t,t,H],[Lx-t,t,0],[t,t,0]],'--f3');
  o+=poly([[Lx,0,H],[Lx,Wy,H],[Lx,Wy,0],[Lx,0,0]],'--f2');
  o+=poly([[0,Wy,H],[Lx,Wy,H],[Lx,Wy,0],[0,Wy,0]],'--f2');
  const out=[[0,0,H],[Lx,0,H],[Lx,Wy,H],[0,Wy,H]],inn=[[t,t,H],[Lx-t,t,H],[Lx-t,Wy-t,H],[t,Wy-t,H]];
  o+='<path fill-rule="evenodd" d="M'+pts(out).replace(/ /g,' L')+' Z M'+pts(inn).replace(/ /g,' L')+' Z" fill="var(--f1)" stroke="var(--fg)" stroke-width=".8"/>';
  o+=line([0,Wy,0],[Lx,Wy,0])+line([Lx,0,0],[Lx,Wy,0])+line([Lx,Wy,0],[Lx,Wy,H]);
  o+=txt(5,Wy,0,-22,22,'l')+txt(Lx,2.5,0,14,14,'w')+txt(Lx,Wy,H/2,9,5,'h');
  $('frameSvg').innerHTML=o;
}
drawFrame();

function circ(which){
  if(!S||S.frame==='manual')return 0;
  return which==='length'?2*(S.l_mm+S.h_mm):2*(S.w_mm+S.h_mm);
}
function optHint(){
  const c=circ(optEdit),d=parseFloat($('optDist').value);
  if(!c){$('optHint').textContent='No frame selected.';return;}
  const turns=isFinite(d)?(d*1000/c):0;
  $('optHint').textContent='One turn: '+c.toFixed(1)+' mm, '+turns.toFixed(2)+' turns for the distance.';
}
function openOpt(w){
  optEdit=w;const L=w==='length';
  $('optTitle').textContent='Option '+w;
  $('optDist').value=L?S.len_dist:S.wid_dist;
  $('optRpm').value=L?S.len_rpm:S.wid_rpm;
  $('optMsg').textContent='';optHint();
  $('dlgOpt').showModal();
}
$('optDist').oninput=optHint;
$('gLen').onclick=()=>openOpt('length');
$('gWid').onclick=()=>openOpt('width');
$('optClose').onclick=()=>$('dlgOpt').close();
$('optSave').onclick=async()=>{
  const L=optEdit==='length';
  const o=L?{len_dist:$('optDist').value,len_rpm:$('optRpm').value}:{wid_dist:$('optDist').value,wid_rpm:$('optRpm').value};
  if(await set(o))$('dlgOpt').close();else $('optMsg').textContent='Not saved. Check the values (distance 0.01 to 100 m, speed 5 to 200 rpm) and that nothing is running.';
};
$('gearUser').onclick=()=>{
  $('uh').value=S.user_h;$('ul').value=S.user_l;$('uw').value=S.user_w;$('userMsg').textContent='';
  $('dlgUser').showModal();
};
$('userClose').onclick=()=>$('dlgUser').close();
$('userSave').onclick=async()=>{
  if(await set({user_h:$('uh').value,user_l:$('ul').value,user_w:$('uw').value}))$('dlgUser').close();
  else $('userMsg').textContent='Not saved. Values must be 1 to 1000 mm and nothing may be running.';
};

for(const id of ['f4','fu','fm'])$(id).onchange=e=>{if(e.target.checked)set({frame:e.target.value});};
$('fwd').onclick=()=>set({dir:'forward'});
$('rev').onclick=()=>set({dir:'reverse'});
$('rpmBtn').onclick=()=>{$('rpmBar').hidden=!$('rpmBar').hidden;};
$('mrange').oninput=()=>{$('mrpm').value=$('mrange').value;};
$('mrpm').oninput=()=>{$('mrange').value=$('mrpm').value;};
$('mrange').onchange=()=>set({manual_rpm:$('mrange').value});
$('mrpm').onchange=()=>set({manual_rpm:$('mrpm').value});
$('mstart').onclick=async()=>{await api('/api/manual?run='+(S&&S.manual_web?0:1));poll();};
async function prog(w){await api('/api/prog?which='+w);poll();}
$('bLen').onclick=()=>prog('length');
$('bWid').onclick=()=>prog('width');
$('cancel').onclick=async()=>{await api('/api/cancel');poll();};

function optBtn(id,which){
  const b=$(id);
  if(S.active===which&&S.source==='web')b.textContent=(S.state==='running')?'Pause':'Continue';
  else b.textContent='Start';
  b.disabled=S.frame==='manual'||(S.active!=='none'&&S.active!==which)||(S.active===which&&S.source==='switch');
}
function fmtTime(s){if(!isFinite(s))return '-';const m=Math.floor(s/60);return m>0?m+' min '+Math.round(s-m*60)+' s':s.toFixed(1)+' s';}
function render(){
  const names={running:'RUNNING',paused:'PAUSED',idle:'READY',wait_center:'MOVE SWITCH TO CENTER'};
  $('state').textContent=names[S.state]||S.state;
  $('state').style.color=S.state==='running'?'var(--ok)':(S.state==='paused'||S.state==='wait_center')?'var(--warn)':'var(--fg)';
  $('active').textContent=S.active==='none'?'-':S.active+' ('+S.source+')';
  const opt=(S.active==='length'||S.active==='width');
  if(opt&&S.total_steps>0){
    const pct=100*(1-S.remaining_steps/S.total_steps);
    $('barfill').style.width=pct.toFixed(1)+'%';
    $('remdist').textContent=(S.remaining_mm/1000).toFixed(3)+' m';
    const rpm=S.active==='length'?S.len_rpm:S.wid_rpm;
    $('eta').textContent='~ '+fmtTime(S.remaining_steps/(rpm*S.steps_per_rev/60));
  }else{$('barfill').style.width='0';$('remdist').textContent='-';$('eta').textContent='-';}
  $('cur').textContent=S.current_rpm;
  $('sw').textContent=S.switch;

  $('f4').checked=S.frame==='4well';$('fu').checked=S.frame==='user';$('fm').checked=S.frame==='manual';
  $('userinfo').textContent='h '+S.user_h+' / l '+S.user_l+' / w '+S.user_w+' (mm)';
  $('rpmBtn').innerHTML=S.manual_rpm+' rpm &#9662;';
  const ae=document.activeElement;
  if(ae!==$('mrange')&&ae!==$('mrpm')){$('mrange').value=S.manual_rpm;$('mrpm').value=S.manual_rpm;}
  $('manualBox').hidden=S.frame!=='manual';
  $('mstart').textContent=S.manual_web?'Stop':'Start';
  $('fwd').classList.toggle('on',S.dir==='forward');
  $('rev').classList.toggle('on',S.dir==='reverse');

  $('infoLen').textContent=S.len_dist+' m @ '+S.len_rpm+' rpm';
  $('infoWid').textContent=S.wid_dist+' m @ '+S.wid_rpm+' rpm';
  optBtn('bLen','length');optBtn('bWid','width');
  $('cancel').disabled=!opt;
  $('optnote').textContent=S.frame==='manual'?'Options are not available in manual mode. Select a frame first.':'The switch does the same: a side starts the option, center pauses it, the same side continues it.';

  for(const id of ['f4','fu','fm','gearUser','gLen','gWid','fwd','rev'])$(id).disabled=S.busy;
  $('rpmBtn').disabled=false;
  $('gLen').disabled=S.busy||S.frame==='manual';
  $('gWid').disabled=S.busy||S.frame==='manual';
  $('gearUser').disabled=S.busy;
}
async function poll(){
  try{
    S=await (await fetch('/api/status')).json();
    render();
  }catch(e){$('state').textContent='no connection';}
}
poll();setInterval(poll,500);
</script></body></html>)rawliteral";

// ---- HTTP handlers ----
static esp_err_t send_json(httpd_req_t *req, const char *status, const char *body) {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_root(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_status(httpd_req_t *req) {
  const Settings c = cfg_get();
  float h, l, w;
  frame_dims(c, h, l, w);

  const int ui = g_active_ui.load();
  const char *source = "none";
  if (ui == PROG_MANUAL)      source = g_manual_web.load() ? "web" : "switch";
  else if (ui != PROG_NONE)   source = g_active_web.load() ? "web" : "switch";

  const int total = g_total_steps.load();
  const int rem   = g_remaining_steps.load();
  const double remaining_mm = (total > 0) ? ((double)g_prog_dist_um.load() / 1000.0) * ((double)rem / (double)total) : 0.0;

  char buf[900];
  snprintf(buf, sizeof(buf),
           "{\"state\":\"%s\",\"active\":\"%s\",\"source\":\"%s\",\"busy\":%s,\"armed\":%s,"
           "\"frame\":\"%s\",\"h_mm\":%.1f,\"l_mm\":%.1f,\"w_mm\":%.1f,"
           "\"user_h\":%.1f,\"user_l\":%.1f,\"user_w\":%.1f,"
           "\"manual_rpm\":%d,\"manual_web\":%s,\"dir\":\"%s\","
           "\"len_dist\":%.3f,\"len_rpm\":%d,\"wid_dist\":%.3f,\"wid_rpm\":%d,"
           "\"current_rpm\":%d,\"remaining_steps\":%d,\"total_steps\":%d,\"remaining_mm\":%.1f,"
           "\"steps_per_rev\":%u,\"switch\":\"%s\"}",
           (g_state.load() == ST_IDLE) ? "idle" : (g_state.load() == ST_WAIT_CENTER) ? "wait_center" :
           (g_state.load() == ST_RUNNING) ? "running" : "paused",
           prog_text(ui), source,
           g_busy.load() ? "true" : "false", g_armed.load() ? "true" : "false",
           frame_text(c.frame), h, l, w,
           c.user_h, c.user_l, c.user_w,
           (int)c.manual_rpm, g_manual_web.load() ? "true" : "false", dir_text(c.forward != 0),
           c.len_dist_m, (int)c.len_rpm, c.wid_dist_m, (int)c.wid_rpm,
           g_cur_rpm.load(), rem, total, remaining_mm,
           (unsigned)STEPS_PER_REV, switch_text(effective_switch()));
  return send_json(req, "200 OK", buf);
}

static bool parse_float(const char *s, float &out) {
  char *end = nullptr;
  const float v = strtof(s, &end);
  if (end == s || !std::isfinite(v)) return false;
  out = v;
  return true;
}

static bool parse_int(const char *s, int &out) {
  char *end = nullptr;
  const long v = strtol(s, &end, 10);
  if (end == s) return false;
  out = (int)v;
  return true;
}

static esp_err_t handle_set(httpd_req_t *req) {
  char query[320], val[24];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
    return send_json(req, "400 Bad Request", "{\"error\":\"missing parameters\"}");

  const Settings old = cfg_get();
  Settings n = old;
  bool err = false;

  auto has = [&](const char *key) { return httpd_query_key_value(query, key, val, sizeof(val)) == ESP_OK; };
  auto get_float = [&](const char *key, float lo, float hi, float &dst) {
    if (!has(key)) return;
    float v;
    if (!parse_float(val, v) || v < lo || v > hi) err = true; else dst = v;
  };
  auto get_int = [&](const char *key, int lo, int hi, int32_t &dst) {
    if (!has(key)) return;
    int v;
    if (!parse_int(val, v) || v < lo || v > hi) err = true; else dst = v;
  };

  if (has("frame")) {
    if (strcmp(val, "4well") == 0)       n.frame = FRAME_4WELL;
    else if (strcmp(val, "user") == 0)   n.frame = FRAME_USER;
    else if (strcmp(val, "manual") == 0) n.frame = FRAME_MANUAL;
    else err = true;
  }
  if (has("dir")) {
    if (strcmp(val, "forward") == 0)      n.forward = 1;
    else if (strcmp(val, "reverse") == 0) n.forward = 0;
    else err = true;
  }
  get_float("user_h", MIN_MM, MAX_MM, n.user_h);
  get_float("user_l", MIN_MM, MAX_MM, n.user_l);
  get_float("user_w", MIN_MM, MAX_MM, n.user_w);
  get_int("manual_rpm", MIN_RPM, MAX_RPM, n.manual_rpm);
  get_float("len_dist", MIN_DIST_M, MAX_DIST_M, n.len_dist_m);
  get_int("len_rpm", MIN_RPM, MAX_RPM, n.len_rpm);
  get_float("wid_dist", MIN_DIST_M, MAX_DIST_M, n.wid_dist_m);
  get_int("wid_rpm", MIN_RPM, MAX_RPM, n.wid_rpm);

  if (err) return send_json(req, "400 Bad Request", "{\"error\":\"bad value or value out of range\"}");

  // While the motor turns or an option is unfinished, only the manual speed may change
  if (g_busy.load() && !settings_equal(old, n, true))
    return send_json(req, "409 Conflict", "{\"error\":\"locked while the motor is turning or an option is unfinished\"}");

  if (cfg_store(n)) print_settings("SETTINGS: changed and stored:", n);
  return send_json(req, "200 OK", "{\"ok\":true}");
}

// Start / pause / continue an option from the web page
static esp_err_t handle_prog(httpd_req_t *req) {
  char query[32], val[16];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "which", val, sizeof(val)) != ESP_OK)
    return send_json(req, "400 Bad Request", "{\"error\":\"missing parameter\"}");

  int which = PROG_NONE;
  if (strcmp(val, "length") == 0)     which = PROG_LENGTH;
  else if (strcmp(val, "width") == 0) which = PROG_WIDTH;
  else return send_json(req, "400 Bad Request", "{\"error\":\"bad option\"}");

  if (cfg_get().frame == FRAME_MANUAL)
    return send_json(req, "409 Conflict", "{\"error\":\"not available in manual mode\"}");

  const int active = g_active.load();
  if (active != PROG_NONE && active != which)
    return send_json(req, "409 Conflict", "{\"error\":\"the other option is not finished\"}");
  if (active == which && !g_active_web.load())
    return send_json(req, "409 Conflict", "{\"error\":\"this option is controlled by the switch\"}");

  g_web_cmd = (which == PROG_LENGTH) ? CMD_LENGTH : CMD_WIDTH;
  return send_json(req, "200 OK", "{\"ok\":true}");
}

// Start / stop manual mode from the web page
static esp_err_t handle_manual(httpd_req_t *req) {
  char query[32], val[8];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "run", val, sizeof(val)) != ESP_OK)
    return send_json(req, "400 Bad Request", "{\"error\":\"missing parameter\"}");

  if (cfg_get().frame != FRAME_MANUAL)
    return send_json(req, "409 Conflict", "{\"error\":\"manual mode is not selected\"}");

  g_manual_web = (val[0] == '1');
  printf("MANUAL: %s from the web page\n", g_manual_web.load() ? "start requested" : "stop requested");
  return send_json(req, "200 OK", "{\"ok\":true}");
}

static esp_err_t handle_cancel(httpd_req_t *req) {
  g_web_cmd = CMD_CANCEL;
  return send_json(req, "200 OK", "{\"ok\":true}");
}

static void http_start() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.stack_size = 6144;
  httpd_handle_t server = nullptr;
  if (httpd_start(&server, &config) != ESP_OK) {
    printf("ERROR: web server did not start\n");
    return;
  }

  struct Route { const char *uri; httpd_method_t method; esp_err_t (*fn)(httpd_req_t *); };
  const Route routes[] = {
    { "/",           HTTP_GET,  handle_root   },
    { "/api/status", HTTP_GET,  handle_status },
    { "/api/set",    HTTP_POST, handle_set    },
    { "/api/prog",   HTTP_POST, handle_prog   },
    { "/api/manual", HTTP_POST, handle_manual },
    { "/api/cancel", HTTP_POST, handle_cancel },
  };
  for (const Route &r : routes) {
    httpd_uri_t u = {};
    u.uri     = r.uri;
    u.method  = r.method;
    u.handler = r.fn;
    httpd_register_uri_handler(server, &u);
  }
}

// ---- WiFi ----
static void wifi_event_handler(void *, esp_event_base_t base, int32_t id, void *data) {
#if WIFI_USE_STA
  if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
    esp_wifi_connect();
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
    printf("WIFI: disconnected, retrying\n");
    esp_wifi_connect();
  } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
    printf("WIFI: connected, open http://" IPSTR "\n", IP2STR(&e->ip_info.ip));
  }
#else
  if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
    printf("WIFI: a device connected\n");
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
    printf("WIFI: a device disconnected\n");
  }
#endif
}

static void wifi_start() {
  esp_netif_init();
  esp_event_loop_create_default();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  esp_wifi_init(&cfg);
  esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, nullptr);
  esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, nullptr);

  wifi_config_t wc = {};
#if WIFI_USE_STA
  esp_netif_create_default_wifi_sta();
  strncpy((char *)wc.sta.ssid, STA_SSID, sizeof(wc.sta.ssid) - 1);
  strncpy((char *)wc.sta.password, STA_PASS, sizeof(wc.sta.password) - 1);
  esp_wifi_set_mode(WIFI_MODE_STA);
  esp_wifi_set_config(WIFI_IF_STA, &wc);
  esp_wifi_start();
  printf("WIFI: connecting to \"%s\" ...\n", STA_SSID);
#else
  esp_netif_create_default_wifi_ap();
  strncpy((char *)wc.ap.ssid, AP_SSID, sizeof(wc.ap.ssid) - 1);
  strncpy((char *)wc.ap.password, AP_PASS, sizeof(wc.ap.password) - 1);
  wc.ap.ssid_len       = strlen(AP_SSID);
  wc.ap.channel        = 1;
  wc.ap.max_connection = 4;
  wc.ap.authmode       = WIFI_AUTH_WPA2_PSK;
  esp_wifi_set_mode(WIFI_MODE_AP);
  esp_wifi_set_config(WIFI_IF_AP, &wc);
  esp_wifi_start();
  printf("WIFI: access point \"%s\" (password \"%s\"), open http://192.168.4.1\n", AP_SSID, AP_PASS);
#endif
}

extern "C" void app_main(void) {
  // Flash storage (also needed by WiFi)
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }
  g_cfg_mtx = xSemaphoreCreateMutex();
  settings_load();

  gpio_setup();
  step_gen_init();
  steps_counter_init();      // after step_gen_init(): PCNT reads the pad that LEDC drives
  rgb_init();
  wifi_start();
  http_start();

  vTaskDelay(pdMS_TO_TICKS(500));   // let the TMC2209 power up
  driver_enable();
  xTaskCreate(switch_task, "switch", 3072, nullptr, 4, nullptr);
  xTaskCreate(led_task,    "led",    3072, nullptr, 3, nullptr);
  xTaskCreate(motion_task, "motion", 4096, nullptr, 5, nullptr);

  printf("TMC2209 winding control started, driver enabled\n");
  printf("WAIT: move the switch to center to arm the options\n");

  // Report the current settings every 5 s
  while (true) {
    const Settings c = cfg_get();
    const int st = g_state.load();
    printf("STATUS: state=%s  switch=%s  ",
           st == ST_IDLE ? "idle" : st == ST_WAIT_CENTER ? "wait_center" : st == ST_RUNNING ? "running" : "paused",
           switch_text(effective_switch()));
    print_settings("settings:", c);
    vTaskDelay(pdMS_TO_TICKS(5000));
  }
}
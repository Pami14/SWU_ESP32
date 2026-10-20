// TMC2209 standalone STEP/DIR control with web interface (ESP32, ESP-IDF)
//
// - WiFi: access point (default) or station mode, see WIFI_USE_STA below
// - Web page: set speed (rpm) and direction, start a 20 s run, stop
// - A run = ramp up -> RUN_MS at the set speed -> ramp down
// - The current settings and the state are printed on the serial port
//
// Step pulses are generated in hardware by the LEDC peripheral (50 % duty square wave).
// MS1 = MS2 = GND -> 1/8 microstepping.

#include <atomic>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"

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
static constexpr gpio_num_t PIN_LED  = GPIO_NUM_4;    // external LED + 330 ohm resistor to GND

// ---- Motor config ----
static constexpr uint32_t MICROSTEPS    = 8;
static constexpr uint32_t STEPS_PER_REV = 200 * MICROSTEPS;   // 1.8 deg motor -> 1600

static constexpr int      MIN_RPM       = 5;
static constexpr int      MAX_RPM       = 200;
static constexpr float    START_RPM     = 10.0f;     // ramp starts/ends here (or at the set speed if lower)
static constexpr uint32_t RAMP_UP_MS    = 1500;
static constexpr uint32_t RAMP_DOWN_MS  = 1000;
static constexpr uint32_t RUN_MS        = 20000;     // time at the set speed
static constexpr uint32_t TOTAL_MS      = RAMP_UP_MS + RUN_MS + RAMP_DOWN_MS;
static constexpr uint32_t UPDATE_MS     = 10;

// ---- Shared state (web server <-> motion task) ----
static std::atomic<int>  g_set_rpm{100};
static std::atomic<bool> g_set_forward{true};
static std::atomic<bool> g_spinning{false};
static std::atomic<bool> g_start_req{false};
static std::atomic<bool> g_stop_req{false};
static std::atomic<int>  g_cur_rpm{0};
static std::atomic<int>  g_remaining_s{0};
static int64_t           g_run_t0 = 0;

static const char *dir_text(bool forward) { return forward ? "forward" : "reverse"; }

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
  uint32_t freq = (uint32_t)(rpm * STEPS_PER_REV / 60.0f);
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

// ---- GPIO helpers ----
static void gpio_setup() {
  gpio_config_t io = {};
  io.pin_bit_mask = (1ULL << PIN_DIR) | (1ULL << PIN_EN) | (1ULL << PIN_LED);
  io.mode         = GPIO_MODE_OUTPUT;
  io.pull_up_en   = GPIO_PULLUP_DISABLE;
  io.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io.intr_type    = GPIO_INTR_DISABLE;
  gpio_config(&io);

  gpio_set_level(PIN_EN, 1);    // driver disabled
  gpio_set_level(PIN_DIR, 0);
  gpio_set_level(PIN_LED, 0);
}

static void driver_enable() { gpio_set_level(PIN_EN, 0); }
static void led(bool on)    { gpio_set_level(PIN_LED, on ? 1 : 0); }

static void set_dir(bool forward) {
  gpio_set_level(PIN_DIR, forward ? 1 : 0);
  vTaskDelay(pdMS_TO_TICKS(2));                 // DIR setup time
}

// ---- Motion ----
// Linear speed change from rpm_start to rpm_end over duration_ms.
// Returns false if a stop was requested (only checked when abortable).
static bool run_segment(float rpm_start, float rpm_end, uint32_t duration_ms, bool abortable) {
  const int64_t t0 = esp_timer_get_time();
  uint32_t next_report_ms = 0;

  while (true) {
    if (abortable && g_stop_req.load()) return false;

    uint32_t elapsed_ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
    if (elapsed_ms >= duration_ms) break;

    float frac = (float)elapsed_ms / (float)duration_ms;
    float rpm  = rpm_start + (rpm_end - rpm_start) * frac;
    step_gen_set_rpm(rpm);
    g_cur_rpm = (int)(rpm + 0.5f);

    int64_t total_elapsed_ms = (esp_timer_get_time() - g_run_t0) / 1000;
    int remaining = (total_elapsed_ms < (int64_t)TOTAL_MS)
                        ? (int)((TOTAL_MS - total_elapsed_ms + 999) / 1000) : 0;
    g_remaining_s = remaining;

    if (elapsed_ms >= next_report_ms) {
      printf("SPINNING  set=%d rpm  dir=%s  actual=%d rpm  remaining=%d s\n",
             g_set_rpm.load(), dir_text(g_set_forward.load()), g_cur_rpm.load(), remaining);
      next_report_ms += 1000;
    }

    vTaskDelay(pdMS_TO_TICKS(UPDATE_MS));
  }
  return true;
}

static void motion_task(void *) {
  while (true) {
    if (!g_start_req.exchange(false)) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    g_stop_req = false;
    const int  rpm     = g_set_rpm.load();
    const bool forward = g_set_forward.load();
    const float target = (float)rpm;
    const float start  = (target < START_RPM) ? target : START_RPM;

    set_dir(forward);
    led(true);
    printf("STATE: SPINNING  set=%d rpm  dir=%s  run=%u s\n",
           rpm, dir_text(forward), (unsigned)(RUN_MS / 1000));

    g_run_t0 = esp_timer_get_time();
    step_gen_set_rpm(start);
    step_gen_start();

    bool ok = run_segment(start, target, RAMP_UP_MS, true);       // ramp up
    if (ok) ok = run_segment(target, target, RUN_MS, true);       // run at set speed

    float from = ok ? target : (float)g_cur_rpm.load();
    if (from > start) run_segment(from, start, RAMP_DOWN_MS, false);   // brake

    step_gen_stop();
    g_cur_rpm = 0;
    g_remaining_s = 0;
    g_stop_req = false;
    led(false);
    g_spinning = false;
    printf("STATE: STOPPED%s\n", ok ? "" : "  (stopped by user)");
  }
}

// ---- Web page ----
static const char PAGE[] = R"rawliteral(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>TMC2209 Motor</title>
<style>
:root{color-scheme:light dark;--bg:#f2f2f2;--card:#fff;--fg:#1a1a1a;--mut:#666;--acc:#1565c0;--ok:#2e7d32;--bad:#c62828;--line:#ccc}
@media (prefers-color-scheme:dark){:root{--bg:#121212;--card:#1e1e1e;--fg:#eee;--mut:#999;--acc:#64b5f6;--ok:#66bb6a;--bad:#ef5350;--line:#444}}
body{font-family:system-ui,sans-serif;background:var(--bg);color:var(--fg);margin:0;padding:16px}
.card{max-width:420px;margin:0 auto 16px;background:var(--card);border-radius:12px;padding:16px}
h1{font-size:1.2rem;margin:0 0 12px}
.state{font-size:1.6rem;font-weight:700}
.on{background:var(--acc)!important;color:#fff!important}
.row{display:flex;gap:8px;margin:10px 0;align-items:center}
.row>*{flex:1}
label{color:var(--mut);font-size:.9rem}
input[type=number]{font-size:1.1rem;padding:8px;border:1px solid var(--line);border-radius:8px;background:transparent;color:var(--fg);width:100%;box-sizing:border-box}
input[type=range]{width:100%}
button{font-size:1rem;padding:12px;border:1px solid var(--line);border-radius:8px;background:transparent;color:var(--fg)}
button:disabled,input:disabled{opacity:.45}
#start{background:var(--ok);color:#fff;border:0}
#stop{background:var(--bad);color:#fff;border:0}
.kv{display:flex;justify-content:space-between;color:var(--mut);margin-top:6px}
</style></head><body>
<div class="card">
  <h1>Motor status</h1>
  <div id="state" class="state">...</div>
  <div class="kv"><span>Set values</span><span id="setinfo">-</span></div>
  <div class="kv"><span>Actual speed</span><span><span id="cur">0</span> rpm</span></div>
  <div class="kv"><span>Remaining</span><span><span id="rem">0</span> s</span></div>
</div>
<div class="card">
  <h1>Settings</h1>
  <label for="rpm">Speed (rpm), 5 to 200</label>
  <div class="row"><input id="rpm" type="number" min="5" max="200" value="100"></div>
  <div class="row"><input id="range" type="range" min="5" max="200" value="100"></div>
  <label>Direction</label>
  <div class="row"><button id="fwd" class="on">Forward</button><button id="rev">Reverse</button></div>
  <div class="row"><button id="apply">Apply settings</button></div>
</div>
<div class="card">
  <h1>Run</h1>
  <div class="row"><button id="start">Start (20 s)</button><button id="stop" disabled>Stop</button></div>
</div>
<script>
const $=id=>document.getElementById(id);
let dir='forward',first=true;
function setDirUi(d){dir=d;$('fwd').classList.toggle('on',d==='forward');$('rev').classList.toggle('on',d==='reverse');}
async function api(p){try{const r=await fetch(p,{method:'POST'});return r.ok;}catch(e){return false;}}
async function apply(){return api('/api/set?rpm='+$('rpm').value+'&dir='+dir);}
async function start(){if(await apply())await api('/api/start');poll();}
async function stop(){await api('/api/stop');poll();}
$('fwd').onclick=()=>setDirUi('forward');
$('rev').onclick=()=>setDirUi('reverse');
$('rpm').oninput=()=>{$('range').value=$('rpm').value;};
$('range').oninput=()=>{$('rpm').value=$('range').value;};
$('apply').onclick=async()=>{await apply();poll();};
$('start').onclick=start;
$('stop').onclick=stop;
async function poll(){
  try{
    const s=await (await fetch('/api/status')).json();
    const sp=s.state==='spinning';
    $('state').textContent=sp?'SPINNING':'STOPPED';
    $('state').style.color=sp?'var(--ok)':'var(--fg)';
    $('cur').textContent=s.current_rpm;
    $('rem').textContent=s.remaining_s;
    $('setinfo').textContent=s.set_rpm+' rpm, '+s.dir;
    if(first){$('rpm').value=s.set_rpm;$('range').value=s.set_rpm;setDirUi(s.dir);first=false;}
    ['rpm','range','fwd','rev','apply','start'].forEach(id=>$(id).disabled=sp);
    $('stop').disabled=!sp;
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
  char buf[160];
  snprintf(buf, sizeof(buf),
           "{\"state\":\"%s\",\"set_rpm\":%d,\"dir\":\"%s\",\"current_rpm\":%d,\"remaining_s\":%d}",
           g_spinning.load() ? "spinning" : "stopped",
           g_set_rpm.load(), dir_text(g_set_forward.load()),
           g_cur_rpm.load(), g_remaining_s.load());
  return send_json(req, "200 OK", buf);
}

static esp_err_t handle_set(httpd_req_t *req) {
  if (g_spinning.load()) return send_json(req, "409 Conflict", "{\"error\":\"motor is spinning\"}");

  char query[64], val[16];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
    return send_json(req, "400 Bad Request", "{\"error\":\"missing parameters\"}");

  int  rpm     = g_set_rpm.load();
  bool forward = g_set_forward.load();

  if (httpd_query_key_value(query, "rpm", val, sizeof(val)) == ESP_OK) {
    rpm = atoi(val);
    if (rpm < MIN_RPM || rpm > MAX_RPM)
      return send_json(req, "400 Bad Request", "{\"error\":\"rpm out of range\"}");
  }
  if (httpd_query_key_value(query, "dir", val, sizeof(val)) == ESP_OK) {
    if (strcmp(val, "forward") == 0)      forward = true;
    else if (strcmp(val, "reverse") == 0) forward = false;
    else return send_json(req, "400 Bad Request", "{\"error\":\"bad direction\"}");
  }

  g_set_rpm = rpm;
  g_set_forward = forward;
  printf("SETTINGS: speed=%d rpm  dir=%s\n", rpm, dir_text(forward));
  return send_json(req, "200 OK", "{\"ok\":true}");
}

static esp_err_t handle_start(httpd_req_t *req) {
  if (g_spinning.exchange(true))
    return send_json(req, "409 Conflict", "{\"error\":\"already spinning\"}");
  g_start_req = true;
  return send_json(req, "200 OK", "{\"ok\":true}");
}

static esp_err_t handle_stop(httpd_req_t *req) {
  if (g_spinning.load()) g_stop_req = true;
  return send_json(req, "200 OK", "{\"ok\":true}");
}

static void http_start() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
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
    { "/api/start",  HTTP_POST, handle_start  },
    { "/api/stop",   HTTP_POST, handle_stop   },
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
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }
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
  gpio_setup();
  step_gen_init();
  wifi_start();
  http_start();

  vTaskDelay(pdMS_TO_TICKS(500));   // let the TMC2209 power up
  driver_enable();
  xTaskCreate(motion_task, "motion", 4096, nullptr, 5, nullptr);

  printf("TMC2209 web control started, driver enabled\n");
  printf("STATE: STOPPED\n");

  // While idle, report the current settings every 5 s
  while (true) {
    printf("SETTINGS: speed=%d rpm  dir=%s  state=%s\n",
           g_set_rpm.load(), dir_text(g_set_forward.load()),
           g_spinning.load() ? "spinning" : "stopped");
    vTaskDelay(pdMS_TO_TICKS(5000));
  }
}
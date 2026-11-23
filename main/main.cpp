// TMC2209 standalone STEP/DIR control with 3-position switch and web interface (ESP32, ESP-IDF)
//
// Two timed programs, started by a SPDT ON-OFF-ON switch (or by buttons on the web page):
//   right = program "right" (default 5 s), left = program "left" (default 10 s)
//
//  - Switch to a side: the motor runs until the program time is used up.
//  - Switch to center: the motor brakes and the program is paused (remaining time is kept).
//  - Switch back to the same side: the program continues (with a new ramp up).
//  - While a program is unfinished, the other side does nothing.
//  - After a program has finished, the switch must go to center before anything can start again.
//  - After power-up the switch must be in center once before anything can start.
//
// The run time counts all the time the motor is turning, including the ramps.
// Speed and direction are shared by both programs and set on the web page.
//
// Step pulses are generated in hardware by the LEDC peripheral (50 % duty square wave).
// MS1 = MS2 = GND -> 1/8 microstepping.
 
#include <atomic>
#include <math.h>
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
 
// 3-position SPDT switch (ON-OFF-ON): common -> GND, each side contact -> 220 ohm -> GPIO.
// Internal pull-ups, active LOW.
static constexpr gpio_num_t PIN_SW_LEFT  = GPIO_NUM_32;
static constexpr gpio_num_t PIN_SW_RIGHT = GPIO_NUM_33;
static constexpr uint32_t   SW_POLL_MS     = 10;
static constexpr uint32_t   SW_DEBOUNCE_MS = 20;          // position must be stable this long
 
// ---- Motor config ----
static constexpr uint32_t MICROSTEPS    = 8;
static constexpr uint32_t STEPS_PER_REV = 200 * MICROSTEPS;   // 1.8 deg motor -> 1600
 
static constexpr int      MIN_RPM       = 5;
static constexpr int      MAX_RPM       = 200;
static constexpr float    START_RPM     = 10.0f;     // ramps start/end here (or at the set speed if lower)
static constexpr int      RAMP_UP_MS    = 1500;      // acceleration time (also after every pause)
static constexpr int      RAMP_DOWN_MS  = 1000;      // braking time
 
static constexpr int      MIN_TIME_S           = 1;
static constexpr int      MAX_TIME_S           = 120;     // 2 minutes
static constexpr int      DEFAULT_TIME_RIGHT_S = 5;
static constexpr int      DEFAULT_TIME_LEFT_S  = 10;
 
static constexpr int      UPDATE_MS     = 10;        // motion update interval
 
// ---- Types ----
enum Prog     { PROG_NONE = 0, PROG_RIGHT = 1, PROG_LEFT = 2 };
enum UiState  { ST_IDLE = 0, ST_WAIT_CENTER = 1, ST_RUNNING = 2, ST_PAUSED = 3 };
enum SwitchPos { SW_CENTER = 0, SW_LEFT = 1, SW_RIGHT = 2, SW_INVALID = 3, SW_UNKNOWN = 4 };
 
// ---- Shared state (web server / switch task <-> motion task) ----
static std::atomic<int>  g_set_rpm{100};
static std::atomic<bool> g_set_forward{true};
static std::atomic<int>  g_time_right_s{DEFAULT_TIME_RIGHT_S};
static std::atomic<int>  g_time_left_s{DEFAULT_TIME_LEFT_S};
 
static std::atomic<int>  g_active{PROG_NONE};       // unfinished program (running or paused)
static std::atomic<bool> g_active_web{false};       // true = started from the web page
static std::atomic<bool> g_web_run{false};          // web program: run (true) or paused (false)
static std::atomic<bool> g_armed{false};            // switch has been in center, programs may start
static std::atomic<int>  g_state{ST_WAIT_CENTER};
static std::atomic<int>  g_cur_rpm{0};
static std::atomic<int>  g_remaining_ms{0};
static std::atomic<int>  g_web_cmd{0};              // 1 = toggle right, 2 = toggle left, 3 = cancel
 
static std::atomic<int>  g_switch{SW_UNKNOWN};      // last valid debounced position
static std::atomic<bool> g_switch_fault{false};     // both inputs LOW
 
static const char *dir_text(bool forward) { return forward ? "forward" : "reverse"; }
 
static const char *prog_text(int p) {
  switch (p) {
    case PROG_RIGHT: return "right";
    case PROG_LEFT:  return "left";
    default:         return "none";
  }
}
 
static const char *state_text(int s) {
  switch (s) {
    case ST_IDLE:        return "idle";
    case ST_WAIT_CENTER: return "wait_center";
    case ST_RUNNING:     return "running";
    default:             return "paused";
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
 
  gpio_config_t sw = {};
  sw.pin_bit_mask = (1ULL << PIN_SW_LEFT) | (1ULL << PIN_SW_RIGHT);
  sw.mode         = GPIO_MODE_INPUT;
  sw.pull_up_en   = GPIO_PULLUP_ENABLE;       // active LOW switch
  sw.pull_down_en = GPIO_PULLDOWN_DISABLE;
  sw.intr_type    = GPIO_INTR_DISABLE;
  gpio_config(&sw);
 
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
 
// ---- Motion / programs ----
static void begin_program(int which, bool from_web) {
  const int secs = (which == PROG_RIGHT) ? g_time_right_s.load() : g_time_left_s.load();
  g_remaining_ms = secs * 1000;
  g_active_web   = from_web;
  g_web_run      = from_web;
  g_active       = which;
  g_armed        = false;
  printf("PROGRAM: %s started (%s), time=%d s\n", prog_text(which), from_web ? "web" : "switch", secs);
}
 
static void motion_task(void *) {
  bool  moving          = false;     // step generator running (including ramps)
  bool  cancelling      = false;
  float cur             = 0.0f;      // current speed in rpm
  int   since_resume_ms = 0;         // time since the motor (re)started, for the ramp up
  int   report_ms       = 0;
  int64_t last          = esp_timer_get_time();
 
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(UPDATE_MS));
    const int64_t now = esp_timer_get_time();
    const int dt_ms = (int)((now - last) / 1000);
    last = now;
 
    const int sw = effective_switch();
    int active = g_active.load();
 
    // 1) Commands from the web page
    const int cmd = g_web_cmd.exchange(0);
    if (cmd == 1 || cmd == 2) {
      const int which = (cmd == 1) ? PROG_RIGHT : PROG_LEFT;
      if (active == PROG_NONE) {
        begin_program(which, true);
        active = which;
      } else if (active == which && g_active_web.load()) {
        g_web_run = !g_web_run.load();
      }
    } else if (cmd == 3 && active != PROG_NONE) {
      cancelling = true;
    }
 
    // 2) Arm / start from the switch
    if (active == PROG_NONE) {
      if (sw == SW_CENTER) {
        if (!g_armed.load()) {
          g_armed = true;
          printf("READY: switch in center, programs armed\n");
        }
      } else if (g_armed.load() && (sw == SW_RIGHT || sw == SW_LEFT)) {
        begin_program(sw == SW_RIGHT ? PROG_RIGHT : PROG_LEFT, false);
        active = g_active.load();
      }
    }
 
    // 3) Should the motor run now?
    bool want = false;
    if (active != PROG_NONE && !cancelling) {
      if (g_active_web.load()) want = g_web_run.load();
      else                     want = (sw == (active == PROG_RIGHT ? SW_RIGHT : SW_LEFT));
    }
 
    const float target = (float)g_set_rpm.load();
    const float start  = (target < START_RPM) ? target : START_RPM;
 
    // 4) Start the motor (new ramp up from the start speed)
    if (want && !moving) {
      set_dir(g_set_forward.load());
      cur = start;
      since_resume_ms = 0;
      report_ms = 0;
      step_gen_set_rpm(cur);
      step_gen_start();
      led(true);
      moving = true;
      const int rem = g_remaining_ms.load();
      printf("PROGRAM: %s running  set=%d rpm  dir=%s  remaining=%d.%d s\n",
             prog_text(active), (int)target, dir_text(g_set_forward.load()), rem / 1000, (rem % 1000) / 100);
    }
 
    // 5) Update speed, count down the run time
    if (moving) {
      int remaining = g_remaining_ms.load() - dt_ms;
      if (remaining < 0) remaining = 0;
      g_remaining_ms = remaining;
 
      if (want) {
        since_resume_ms += dt_ms;
        float rpm = start + (target - start) * fminf(1.0f, (float)since_resume_ms / (float)RAMP_UP_MS);
        if (remaining < RAMP_DOWN_MS) {                       // brake so the program ends at the start speed
          float dn = start + (target - start) * ((float)remaining / (float)RAMP_DOWN_MS);
          if (dn < rpm) rpm = dn;
        }
        cur = rpm;
      } else {
        cur -= ((target - start) / (float)RAMP_DOWN_MS) * (float)dt_ms;   // pause: brake
      }
 
      if (remaining == 0) {                                    // program finished
        step_gen_stop();
        led(false);
        moving = false;
        cur = 0.0f;
        printf("PROGRAM: %s finished\n", prog_text(active));
        g_active = PROG_NONE;
        g_active_web = false;
        g_web_run = false;
        g_armed = false;
        cancelling = false;
        active = PROG_NONE;
        printf("WAIT: move the switch to center to arm the next program\n");
      } else if (!want && cur <= start) {                      // paused: motor stopped
        step_gen_stop();
        led(false);
        moving = false;
        cur = 0.0f;
        printf("PROGRAM: %s paused, remaining=%d.%d s\n",
               prog_text(active), remaining / 1000, (remaining % 1000) / 100);
      } else {
        step_gen_set_rpm(cur);
        report_ms += dt_ms;
        if (report_ms >= 1000) {
          report_ms -= 1000;
          printf("RUNNING  program=%s  set=%d rpm  dir=%s  actual=%d rpm  remaining=%d.%d s\n",
                 prog_text(active), (int)target, dir_text(g_set_forward.load()),
                 (int)(cur + 0.5f), remaining / 1000, (remaining % 1000) / 100);
        }
      }
    }
 
    // 6) Cancel (after the motor has stopped)
    if (cancelling && !moving) {
      printf("PROGRAM: %s cancelled\n", prog_text(active));
      g_active = PROG_NONE;
      g_active_web = false;
      g_web_run = false;
      g_remaining_ms = 0;
      g_armed = false;
      cancelling = false;
      active = PROG_NONE;
      printf("WAIT: move the switch to center to arm the next program\n");
    }
 
    // 7) Publish state for the web page
    g_cur_rpm = moving ? (int)(cur + 0.5f) : 0;
    if (active == PROG_NONE) g_state = g_armed.load() ? ST_IDLE : ST_WAIT_CENTER;
    else                     g_state = (moving && want) ? ST_RUNNING : ST_PAUSED;
    if (active == PROG_NONE) g_remaining_ms = 0;
  }
}
 
// ---- Web page ----
static const char PAGE[] = R"rawliteral(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>TMC2209 Motor</title>
<style>
:root{color-scheme:light dark;--bg:#f2f2f2;--card:#fff;--fg:#1a1a1a;--mut:#666;--acc:#1565c0;--ok:#2e7d32;--bad:#c62828;--warn:#ef6c00;--line:#ccc}
@media (prefers-color-scheme:dark){:root{--bg:#121212;--card:#1e1e1e;--fg:#eee;--mut:#999;--acc:#64b5f6;--ok:#66bb6a;--bad:#ef5350;--warn:#ffa726;--line:#444}}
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
.go{background:var(--ok);color:#fff;border:0}
#cancel{background:var(--bad);color:#fff;border:0}
.kv{display:flex;justify-content:space-between;color:var(--mut);margin-top:6px}
.note{color:var(--mut);font-size:.85rem;margin-top:8px}
</style></head><body>
<div class="card">
  <h1>Status</h1>
  <div id="state" class="state">...</div>
  <div class="kv"><span>Active program</span><span id="active">-</span></div>
  <div class="kv"><span>Time remaining</span><span id="rem">-</span></div>
  <div class="kv"><span>Actual speed</span><span><span id="cur">0</span> rpm</span></div>
  <div class="kv"><span>Switch</span><span id="sw">-</span></div>
  <div class="kv"><span>Set values</span><span id="setinfo">-</span></div>
</div>
<div class="card">
  <h1>Settings</h1>
  <label for="rpm">Speed (rpm), 5 to 200</label>
  <div class="row"><input id="rpm" type="number" min="5" max="200" value="100"></div>
  <div class="row"><input id="range" type="range" min="5" max="200" value="100"></div>
  <label>Direction</label>
  <div class="row"><button id="fwd" class="on">Forward</button><button id="rev">Reverse</button></div>
  <label for="rt">Time right option (s), 1 to 120</label>
  <div class="row"><input id="rt" type="number" min="1" max="120" value="5"></div>
  <label for="lt">Time left option (s), 1 to 120</label>
  <div class="row"><input id="lt" type="number" min="1" max="120" value="10"></div>
  <div class="row"><button id="apply">Apply settings</button></div>
  <div class="note">Settings can only be changed while no program is running or paused.</div>
</div>
<div class="card">
  <h1>Programs</h1>
  <div class="row"><button id="bright" class="go">Start right</button><button id="bleft" class="go">Start left</button></div>
  <div class="row"><button id="cancel" disabled>Cancel program</button></div>
  <div class="note">The switch does the same: a side starts the program, center pauses it, the same side continues it.</div>
</div>
<script>
const $=id=>document.getElementById(id);
let dir='forward',first=true,cur={active:'none',state:'idle',source:'none'};
const LOCK=['rpm','range','fwd','rev','rt','lt','apply'];
function setDirUi(d){dir=d;$('fwd').classList.toggle('on',d==='forward');$('rev').classList.toggle('on',d==='reverse');}
async function api(p){try{const r=await fetch(p,{method:'POST'});return r.ok;}catch(e){return false;}}
async function apply(){return api('/api/set?rpm='+$('rpm').value+'&dir='+dir+'&right_s='+$('rt').value+'&left_s='+$('lt').value);}
async function prog(which){
  if(cur.active==='none'){if(!(await apply()))return;}
  await api('/api/prog?which='+which);poll();
}
$('fwd').onclick=()=>setDirUi('forward');
$('rev').onclick=()=>setDirUi('reverse');
$('rpm').oninput=()=>{$('range').value=$('rpm').value;};
$('range').oninput=()=>{$('rpm').value=$('range').value;};
$('apply').onclick=async()=>{await apply();poll();};
$('bright').onclick=()=>prog('right');
$('bleft').onclick=()=>prog('left');
$('cancel').onclick=async()=>{await api('/api/cancel');poll();};
function btn(id,which,t){
  const b=$(id);
  if(cur.active===which&&cur.source==='web'){b.textContent=(cur.state==='running'?'Pause ':'Continue ')+which;}
  else{b.textContent='Start '+which+' ('+t+' s)';}
  b.disabled=(cur.active!=='none'&&cur.active!==which)||(cur.active===which&&cur.source==='switch');
}
async function poll(){
  try{
    const s=await (await fetch('/api/status')).json();
    cur=s;
    const names={running:'RUNNING',paused:'PAUSED',idle:'READY',wait_center:'MOVE SWITCH TO CENTER'};
    $('state').textContent=names[s.state]||s.state;
    $('state').style.color=s.state==='running'?'var(--ok)':(s.state==='paused'||s.state==='wait_center')?'var(--warn)':'var(--fg)';
    $('active').textContent=s.active==='none'?'-':s.active+' ('+s.source+')';
    $('rem').textContent=s.active==='none'?'-':(s.remaining_ms/1000).toFixed(1)+' s';
    $('cur').textContent=s.current_rpm;
    $('sw').textContent=s.switch;
    $('setinfo').textContent=s.set_rpm+' rpm, '+s.dir+', right '+s.time_right_s+' s, left '+s.time_left_s+' s';
    if(first){$('rpm').value=s.set_rpm;$('range').value=s.set_rpm;setDirUi(s.dir);$('rt').value=s.time_right_s;$('lt').value=s.time_left_s;first=false;}
    const busy=s.active!=='none';
    LOCK.forEach(id=>$(id).disabled=busy);
    btn('bright','right',$('rt').value);
    btn('bleft','left',$('lt').value);
    $('cancel').disabled=!busy;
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
  const int active = g_active.load();
  const char *source = (active == PROG_NONE) ? "none" : (g_active_web.load() ? "web" : "switch");
  char buf[320];
  snprintf(buf, sizeof(buf),
           "{\"state\":\"%s\",\"active\":\"%s\",\"source\":\"%s\",\"set_rpm\":%d,\"dir\":\"%s\","
           "\"time_right_s\":%d,\"time_left_s\":%d,\"current_rpm\":%d,\"remaining_ms\":%d,\"switch\":\"%s\"}",
           state_text(g_state.load()), prog_text(active), source,
           g_set_rpm.load(), dir_text(g_set_forward.load()),
           g_time_right_s.load(), g_time_left_s.load(),
           g_cur_rpm.load(), g_remaining_ms.load(),
           switch_text(effective_switch()));
  return send_json(req, "200 OK", buf);
}
 
static esp_err_t handle_set(httpd_req_t *req) {
  if (g_active.load() != PROG_NONE)
    return send_json(req, "409 Conflict", "{\"error\":\"a program is running or paused\"}");
 
  char query[96], val[16];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
    return send_json(req, "400 Bad Request", "{\"error\":\"missing parameters\"}");
 
  int  rpm     = g_set_rpm.load();
  bool forward = g_set_forward.load();
  int  right_s = g_time_right_s.load();
  int  left_s  = g_time_left_s.load();
 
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
  if (httpd_query_key_value(query, "right_s", val, sizeof(val)) == ESP_OK) {
    right_s = atoi(val);
    if (right_s < MIN_TIME_S || right_s > MAX_TIME_S)
      return send_json(req, "400 Bad Request", "{\"error\":\"right time out of range\"}");
  }
  if (httpd_query_key_value(query, "left_s", val, sizeof(val)) == ESP_OK) {
    left_s = atoi(val);
    if (left_s < MIN_TIME_S || left_s > MAX_TIME_S)
      return send_json(req, "400 Bad Request", "{\"error\":\"left time out of range\"}");
  }
 
  g_set_rpm = rpm;
  g_set_forward = forward;
  g_time_right_s = right_s;
  g_time_left_s = left_s;
  printf("SETTINGS: speed=%d rpm  dir=%s  time_right=%d s  time_left=%d s\n",
         rpm, dir_text(forward), right_s, left_s);
  return send_json(req, "200 OK", "{\"ok\":true}");
}
 
// Start / pause / continue a program from the web page
static esp_err_t handle_prog(httpd_req_t *req) {
  char query[32], val[16];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "which", val, sizeof(val)) != ESP_OK)
    return send_json(req, "400 Bad Request", "{\"error\":\"missing parameter\"}");
 
  int which = PROG_NONE;
  if (strcmp(val, "right") == 0)     which = PROG_RIGHT;
  else if (strcmp(val, "left") == 0) which = PROG_LEFT;
  else return send_json(req, "400 Bad Request", "{\"error\":\"bad program\"}");
 
  const int active = g_active.load();
  if (active != PROG_NONE && active != which)
    return send_json(req, "409 Conflict", "{\"error\":\"the other program is not finished\"}");
  if (active == which && !g_active_web.load())
    return send_json(req, "409 Conflict", "{\"error\":\"this program is controlled by the switch\"}");
 
  g_web_cmd = which;          // 1 = right, 2 = left
  return send_json(req, "200 OK", "{\"ok\":true}");
}
 
static esp_err_t handle_cancel(httpd_req_t *req) {
  g_web_cmd = 3;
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
    { "/api/prog",   HTTP_POST, handle_prog   },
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
  xTaskCreate(switch_task, "switch", 3072, nullptr, 4, nullptr);
  xTaskCreate(motion_task, "motion", 4096, nullptr, 5, nullptr);
 
  printf("TMC2209 web + switch control started, driver enabled\n");
  printf("WAIT: move the switch to center to arm the programs\n");
 
  // Report the current settings every 5 s
  while (true) {
    printf("SETTINGS: speed=%d rpm  dir=%s  time_right=%d s  time_left=%d s  state=%s  switch=%s\n",
           g_set_rpm.load(), dir_text(g_set_forward.load()),
           g_time_right_s.load(), g_time_left_s.load(),
           state_text(g_state.load()), switch_text(effective_switch()));
    vTaskDelay(pdMS_TO_TICKS(5000));
  }
}
 
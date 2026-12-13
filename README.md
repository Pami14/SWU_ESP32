# TMC2209 Winding Control (ESP32-WROOM-32, ESP-IDF, standalone mode)

C++ project for ESP-IDF that drives a stepper motor through a BigTreeTech TMC2209 board in **standalone STEP/DIR mode** (no UART). The motor turns a frame directly (no gearbox, no belt) so that it winds up silk.

- A **frame** is selected on a web page: the fixed 4well frame, a user-defined frame, or manual mode.
- Two **options**, *Length* and *Width*, wind a set distance around the frame. The motor turns until the distance is used up (counted in steps).
- A 3-position **switch** starts, pauses and continues the options. In manual mode it runs the motor.
- All settings are **stored in flash** and kept after a restart.
- An **RGB LED** shows the state, and the serial port reports everything.

File: `main/main.cpp`

## Frames

Selected on the web page (one at a time):

| Frame | Dimensions | Notes |
|---|---|---|
| 4well frame | h 10 / l 192 / w 95 (mm) | Fixed, cannot be changed |
| User defined | h / l / w (default 1 / 1 / 1 mm) | The gear button opens a popup with a drawing that shows h, l and w. Values from 1 to 1000 mm |
| Manual mode | none | Constant speed in rpm (default 100). The options are not available |

Dimensions: **h** = height, **l** = length, **w** = width of the frame.

## Options (Length and Width)

Each option has its own settings, opened with its gear button (popup with *Save* and *Close*):

| Setting | Default | Range |
|---|---|---|
| Distance | 1 m | 0.01 to 100 m |
| Speed | 100 rpm | 5 to 200 rpm |

The distance is the length of silk that is wound up. The length of one turn depends on the selected frame:

| Option | Length of one turn |
|---|---|
| Length | 2 x (l + h) |
| Width | 2 x (w + h) |

Example, 4well frame:
- Length: 2 x (192 + 10) = 404 mm per turn. 1 m is 2.48 turns, which is 3960 steps at 1/8 microstepping.
- Width: 2 x (95 + 10) = 210 mm per turn. 1 m is 4.76 turns, which is 7619 steps.

At 100 rpm, 1 m of Length takes a few seconds (about 1.5 s at full speed plus the ramps). The silk build-up on the frame is ignored, so the real wound length can be slightly different with many layers.

### Speed profile

The speed is defined by acceleration, not by time, so short distances work too:
- Start speed 10 rpm, acceleration 60 rpm/s (10 to 100 rpm in 1.5 s).
- Braking 90 rpm/s (100 to 10 rpm in 1 s), planned from the remaining steps so that the motor arrives at the end of the distance at the start speed.
- For short distances the motor may never reach the set speed.
- After every pause, the motor starts again at the start speed with a new ramp. This is safer, because starting at full speed can make the motor skip steps or not turn at all.
- If the set speed is below 10 rpm, the ramps start at the set speed.

### Accuracy

The step pulses are counted in hardware (PCNT), so the distance is exact in steps. The motor stops within about 3 steps of the target, which is about 0.7 mm of silk for the 4well length option. The motor current is only controlled by Vref, so make sure the motor does not skip steps (long ramps, enough current), because skipped steps are not detected.

## Switch

A 3-position SPDT switch (ON-OFF-ON) controls the options:

| Position | Frame modes | Manual mode |
|---|---|---|
| Left (option 1) | Option **Length** (`LENGTH_ON_LEFT`) | Motor runs |
| Center | Pause | Motor stops |
| Right (option 2) | Option **Width** | Motor runs |

Rules for the options:
1. **Start:** moving the switch to a side starts that option.
2. **Pause:** moving the switch back to center brakes the motor. The remaining distance is kept.
3. **Continue:** moving the switch to the same side again continues with the remaining distance (new ramp up).
4. **Interlock:** while an option is unfinished (running or paused), the other side does nothing.
5. **Finish:** when the distance is used up, the motor brakes and stops.
6. **Re-arm:** after a finished option, the switch must go to center before anything can start again.
7. **Power-up:** after a reset, the switch must be in center once before the switch can start anything. This also applies to manual mode.
8. **Wiring fault:** if both switch inputs read LOW, the motor is paused (as in center).

Set `LENGTH_ON_LEFT` to `false` in `main.cpp` to swap the sides.

## Web page

- **Status:** state (READY, RUNNING, PAUSED, MOVE SWITCH TO CENTER), a progress bar, the active option and its source (switch or web), the remaining distance, the approximate remaining time, the actual speed and the switch position. It refreshes twice per second.
- **Settings:** the frame selection (4well, user defined, manual mode) and the direction (forward or reverse).
  - *User defined* has a gear button for the h/l/w popup.
  - *Manual mode* has a button with the rpm value that opens a slider and a number field. A **Start / Stop** button appears below it when manual mode is selected. The speed can be changed while the motor runs.
- **Options:** *Option length* and *Option width*, each with a **Start** button and a gear button for distance and speed. A web-started option shows **Pause** and **Continue**. **Cancel option** brakes the motor and ends an unfinished option.
- **Locking:** settings are locked while the motor is turning or an option is unfinished (the controls are disabled and the server answers with HTTP 409). Only the manual speed can be changed while running.
- While a web option is active, the switch is ignored. While a switch option is active, its web button is disabled.
- The options are disabled in manual mode.

## Storage

The settings are stored in the flash memory of the ESP32 (NVS) and loaded at start-up:
frame selection, user-defined h/l/w, manual speed, direction, and the distance and speed of both options.

- A setting is written to flash only when its value actually changes, so flash wear is not a concern.
- An unfinished option is not stored. After a restart, the switch must go to center first.
- If the stored data is missing or from an older version of the software, the defaults are used.
- The web page is part of the firmware and takes only a few KB. The default application partition is about 1 MB, so there is plenty of room.

## RGB status LED

The colour is tied to the option, not to the rotation direction.

| State | LED |
|---|---|
| Ready (armed, switch in center) | green, solid |
| Waiting for center (after power-up or a finished or cancelled option) | yellow, solid |
| Option length running | blue, blinking |
| Option length paused (unfinished) | blue, solid |
| Option width running | magenta, blinking |
| Option width paused (unfinished) | magenta, solid |
| Manual mode running | cyan, blinking (constant rate) |
| Switch on the other side while an option is unfinished (ignored) | red, solid |
| Wiring fault (both switch inputs LOW) | red, fast blinking |

**Blink speed:** while an option runs, the blink goes from slow (1.6 s per cycle) at the start to fast (0.25 s per cycle) just before the end. It follows the remaining distance, so it keeps its place after a pause. A paused option is solid, so a running and a paused option never look alike. For an option started from the web page, the red "other side" colour is not shown.

## Connecting to the web page

### Access point mode (default, `WIFI_USE_STA 0`)

The ESP32 creates its own network.

1. Connect your phone or laptop to the network `TMC2209-Motor` (password `motor1234`).
2. Open **http://192.168.4.1** in a browser.

Most phones have no internet while connected to this network, and some warn about it. Choose to stay connected.

### Station mode (`WIFI_USE_STA 1`)

The ESP32 joins your router.

1. Set `STA_SSID` and `STA_PASS` in `main.cpp`.
2. Flash and open the serial monitor. The line `WIFI: connected, open http://<ip>` shows the address.
3. Open that address in a browser on the same network.

## Serial output

Open it with `idf.py monitor` (115200 baud, USB port).

| Message | When |
|---|---|
| `SETTINGS: loaded from flash: ...` / `defaults (nothing stored): ...` | At start-up |
| `SETTINGS: changed and stored: ...` | After a change on the web page (all values) |
| `STATUS: state=idle  switch=center  settings: frame=4well  dir=forward  manual=100 rpm  length=1.000 m @ 100 rpm  width=1.000 m @ 100 rpm  user frame h=1.0 l=1.0 w=1.0 mm` | Every 5 s |
| `READY: switch in center, options armed` | The switch was in center, things may start |
| `WAIT: move the switch to center to arm the next option` | At start-up, after a finished or cancelled option |
| `PROGRAM: length started (switch), distance=1.000 m, 3960 steps (2.48 turns of 404.0 mm), speed=100 rpm` | An option was started (source: switch or web) |
| `PROGRAM: length running  speed=100 rpm  dir=forward  remaining=1.000 m` | The motor starts or continues |
| `RUNNING  program=length  speed=100 rpm  dir=forward  actual=57 rpm  remaining=0.730 m  (2890 of 3960 steps left)` | Every second while an option runs |
| `PROGRAM: length paused, remaining=0.420 m` | The motor stopped after a pause |
| `PROGRAM: length finished` / `cancelled` | The distance is used up / cancelled from the web page |
| `MANUAL: running at 100 rpm  dir=forward` | Manual mode started |
| `RUNNING  manual  speed=100 rpm  dir=forward  actual=100 rpm` | Every second in manual mode |
| `MANUAL: stopped` | Manual mode stopped |
| `SWITCH: left (option 1)` / `right (option 2)` / `center (nothing selected)` | The switch position changed (stable for 20 ms) |
| `SWITCH: both inputs LOW, invalid (check wiring)` | Both inputs LOW, a wiring fault |
| `WIFI: ...` | WiFi events and connection info |

## HTTP interface

The web page uses this small API. You can also call it from scripts, for example with `curl`.

| Method | Path | Description |
|---|---|---|
| GET | `/` | Web page |
| GET | `/api/status` | JSON status (see below) |
| POST | `/api/set?...` | Change settings (all parameters optional, see below) |
| POST | `/api/prog?which=length` | Start the option, or pause/continue it if it was started from the web (`length` or `width`) |
| POST | `/api/manual?run=1` | Start (`1`) or stop (`0`) manual mode |
| POST | `/api/cancel` | Cancel an unfinished option (the motor brakes first) |

Parameters of `/api/set`:

| Parameter | Values |
|---|---|
| `frame` | `4well`, `user`, `manual` |
| `dir` | `forward`, `reverse` |
| `user_h`, `user_l`, `user_w` | 1 to 1000 (mm) |
| `manual_rpm` | 5 to 200 |
| `len_dist`, `wid_dist` | 0.01 to 100 (m) |
| `len_rpm`, `wid_rpm` | 5 to 200 |

Example:
```
curl -X POST "http://192.168.4.1/api/set?frame=4well&len_dist=1.5&len_rpm=120"
curl -X POST "http://192.168.4.1/api/prog?which=length"
curl http://192.168.4.1/api/status
```

Status fields: `state` (`idle`, `wait_center`, `running`, `paused`), `active` (`none`, `length`, `width`, `manual`), `source` (`none`, `switch`, `web`), `busy`, `armed`, `frame`, `h_mm`, `l_mm`, `w_mm` (dimensions of the selected frame), `user_h`, `user_l`, `user_w`, `manual_rpm`, `manual_web`, `dir`, `len_dist`, `len_rpm`, `wid_dist`, `wid_rpm`, `current_rpm`, `remaining_steps`, `total_steps`, `remaining_mm`, `steps_per_rev`, `switch`.

Status codes: 200 OK, 400 for a bad value or a value outside the range, 409 if the action is not possible (settings locked while running, the other option is unfinished, the option is controlled by the switch, or the wrong mode).

## Configuration (top of `main.cpp`)

| Constant | Default | Meaning |
|---|---|---|
| `STEP_COUNT_USE_PCNT` | 1 | 1 = count steps with PCNT (ESP-IDF 5.x), 0 = calculate them from the step frequency |
| `WIFI_USE_STA` | 0 | 0 = access point, 1 = join your router |
| `AP_SSID`, `AP_PASS` | TMC2209-Motor, motor1234 | Access point name and password (at least 8 characters) |
| `STA_SSID`, `STA_PASS` | placeholders | Router credentials for station mode |
| `PIN_STEP` | GPIO25 | STEP output |
| `PIN_DIR` | GPIO26 | DIR output |
| `PIN_EN` | GPIO27 | Enable output, active LOW |
| `PIN_SW_LEFT` | GPIO32 | Switch left contact (option 1) |
| `PIN_SW_RIGHT` | GPIO33 | Switch right contact (option 2) |
| `LENGTH_ON_LEFT` | true | Switch side of the Length option (false = Width on the left) |
| `SW_POLL_MS`, `SW_DEBOUNCE_MS` | 10, 20 | Switch polling and debounce time |
| `PIN_LED_R`, `PIN_LED_G`, `PIN_LED_B` | GPIO23, 19, 18 | RGB LED |
| `LED_COMMON_ANODE` | false | false = common cathode (common pin to GND), true = common anode (common pin to 3V3) |
| `LED_SCALE_R`, `LED_SCALE_G`, `LED_SCALE_B` | 0.4, 1.0, 1.0 | Brightness balance per colour |
| `LED_BLINK_SLOW_MS`, `LED_BLINK_FAST_MS` | 1600, 250 | Blink period at the start and at the end of an option |
| `LED_MANUAL_BLINK_MS`, `LED_FAULT_BLINK_MS` | 800, 200 | Blink periods for manual mode and for a wiring fault |
| `MICROSTEPS` | 8 | Must match the MS1/MS2 wiring |
| `STEPS_PER_REV` | 200 x MICROSTEPS | 1600 for a 1.8 degree motor at 1/8 (direct drive: one motor turn is one frame turn) |
| `MIN_RPM`, `MAX_RPM` | 5, 200 | Allowed speed range |
| `START_RPM` | 10 | Speed where the ramps start and end |
| `ACCEL_RPM_S`, `DECEL_RPM_S` | 60, 90 | Acceleration and braking in rpm per second |
| `MIN_MM`, `MAX_MM` | 1, 1000 | Allowed frame dimensions |
| `MIN_DIST_M`, `MAX_DIST_M` | 0.01, 100 | Allowed distance |
| `FRAME4_H_MM`, `FRAME4_L_MM`, `FRAME4_W_MM` | 10, 192, 95 | The fixed 4well frame |

If you change a range, also change the `min` and `max` values in the HTML so the page matches. If you add or remove a stored setting, change `SETTINGS_MAGIC`, so old data in flash is replaced by the defaults.

If the motor stalls or skips steps while accelerating, lower `ACCEL_RPM_S`, lower the speed, or raise the motor current slightly. A gearbox or belt is not supported. If you add one later, `STEPS_PER_REV` must be multiplied by the ratio and the turn length must be adapted.

## How it works

- **Tasks:** four FreeRTOS tasks share their state through atomic variables, and the settings are protected by a mutex.
  - `switch_task` reads and debounces the switch.
  - `led_task` sets the RGB LED colour and blink speed every 20 ms.
  - `motion_task` runs the options, manual mode and the motor every 10 ms.
  - The HTTP server only stores settings and sends commands to the motion task, so the web page never blocks the motor.
- **Distance:** the total steps of an option are `distance / turn length x STEPS_PER_REV`. The motion task subtracts the counted steps from the remaining steps and brakes so that the motor arrives at 0 at the start speed.
- **Step generation:** the LEDC peripheral generates the step signal in hardware as a 50 % duty square wave (10 bit, timer 0, channel 0). The TMC2209 steps on each rising edge.
- **Step counting:** the PCNT peripheral counts the rising edges on the same pad that LEDC drives (PCNT enables the input buffer itself, and `gpio_set_direction()` must not be called on that pad because it would detach the LEDC output). If PCNT sees no pulses for 0.5 s while the motor should step, the firmware switches to calculated steps and prints a warning. The counter wraps at 30000 and the difference between two reads is used, so the count never overflows. With `STEP_COUNT_USE_PCNT 0`, the steps are calculated from the step frequency instead, which is less exact (a fraction of a percent, but not exact).
- **RGB LED:** LEDC PWM (5 kHz, 8 bit) on its own timer (timer 1, channels 1 to 3).
- **Standstill:** the duty is set to 0, which holds STEP low. The driver stays enabled, so the motor holds its position.
- **Limitation:** changing the LEDC frequency while it runs can cause a very small timing glitch at each update, which is not noticeable on the motor.

## Wiring

The ESP32 uses **3.3 V logic and its pins are not 5 V tolerant**. VCC_IO must go to 3V3.

### Logic side (J1)

| BTT pin | Connect to |
|---|---|
| 1 EN | GPIO27 (LOW = enabled) |
| 2 MS1 | GND |
| 3 MS2 | GND |
| 4 / 5 PDN_UART | GND (required in standalone mode) |
| 6 CLK | GND |
| 7 STEP | GPIO25 |
| 8 DIR | GPIO26 |

### Power and motor (J2)

| BTT pin | Connect to |
|---|---|
| 1 VM | Motor supply + (12 V or 24 V) |
| 2 GND | Motor supply - and ESP32 GND |
| 3, 4 (A2, A1) | Motor coil A |
| 5, 6 (B1, B2) | Motor coil B |
| 7 VCC_IO | ESP32 3V3 |
| 8 GND | ESP32 GND |

### RGB LED

| LED leg | Connect to |
|---|---|
| Red | resistor, then GPIO23 |
| Green | resistor, then GPIO19 |
| Blue | resistor, then GPIO18 |
| Common | GND (common cathode) or 3V3 (common anode) |

- Use **one resistor per colour leg**, not one on the common pin, because the colours have different forward voltages.
- Recommended values at 3.3 V: **220 ohm for red, 100 ohm for green and blue** (about 3 to 6 mA each). With 220 ohm on all three, green and blue are much dimmer than red. The code dims red (`LED_SCALE_R`) to balance this, so adjust the three scale values to your LED.
- Set `LED_COMMON_ANODE` to match your LED. If the colours look inverted (the LED is on when it should be off), flip this setting.
- Never connect the LED legs directly to a GPIO without resistors.

**Finding the pins with a multimeter (diode mode):** the red probe is plus. If the black probe on the common pin gives readings on the other pins, it is a common cathode. If the red probe on the common pin gives readings, it is a common anode. Red reads the lowest forward voltage (about 1.6 to 2.0 V), green and blue read higher (about 2.5 to 3.1 V) and may show OL on meters with a low test voltage.

### Switch (SPDT ON-OFF-ON, 3 positions)

| Switch terminal | Connect to |
|---|---|
| Common | GND |
| Left contact | 220 ohm resistor, then GPIO32 |
| Right contact | 220 ohm resistor, then GPIO33 |

- No external resistors are needed besides the two 220 ohm series resistors. Both GPIOs use the internal pull-up (about 45 kohm) and active-low logic.
- With the switch closed, 220 ohm and the 45 kohm pull-up form a divider that gives about 16 mV on the pin, which reads as a clean LOW.
- The series resistors also protect the pins if a GPIO is ever accidentally configured as an output while the switch is closed.

| Position | GPIO32 | GPIO33 | Result |
|---|---|---|---|
| Center | HIGH | HIGH | nothing selected |
| Left | LOW | HIGH | option 1 |
| Right | HIGH | LOW | option 2 |
| (both LOW) | LOW | LOW | invalid, wiring fault, motor pauses |

**Why GPIO32 and GPIO33:** they are the remaining preferred pins on the classic ESP32. They have internal pull-ups and are RTC-capable (useful for deep-sleep wake-up later). GPIO25, 26 and 27 are used by STEP, DIR and EN. GPIO34 to 39 are input-only without pull-ups, GPIO6 to 11 are the flash, GPIO0, 2, 5, 12 and 15 are strapping pins, and GPIO1 and 3 are the UART. None of these are used.

### Pin overview

| GPIO | Function |
|---|---|
| 18 | RGB LED blue |
| 19 | RGB LED green |
| 23 | RGB LED red |
| 25 | STEP |
| 26 | DIR |
| 27 | EN |
| 32 | Switch left |
| 33 | Switch right |

GPIO4, GPIO21 and GPIO22 are still free.

### Microstepping

| MS2 | MS1 | Microsteps |
|---|---|---|
| GND | GND | 8 |
| GND | 3V3 | 32 |
| 3V3 | GND | 64 |
| 3V3 | 3V3 | 16 |

All modes interpolate to 256 microsteps internally. Connect MS1/MS2 to GND or 3V3 (VCC_IO), never to the motor supply. If you change the microstepping, change `MICROSTEPS` as well, otherwise the distances will be wrong.

## Setting the motor current (Vref)

- Measure the voltage between the pot and GND while the board is powered.
- RMS current is roughly `I = Vref x 0.71` (Vref max 2.5 V).
- Set about 70-80% of the motor's rated current.
- Check the exact relationship for your board revision in the BigTreeTech documentation.

## Safety and power-up order

1. Connect everything with all power off. Add a 100 uF capacitor across VM/GND close to the driver (35 V or higher for 24 V).
2. Power the ESP32 first (USB).
3. Switch on the motor supply.
4. To shut down, do it in reverse: motor supply off first, then USB.

Rules:
- Never connect or disconnect the motor while VM is powered.
- Do not hot-plug the DC connector into a live supply.
- Never connect the motor supply to VCC_IO or the ESP32 pins.
- A floating EN pin means the driver is enabled (internal pull-down). Keep EN connected to GPIO27 or tie it to GND.
- If the motor stalls, move the switch to center quickly, because a stalled energized motor heats up.
- Keep fingers and silk away from the rotating frame. The motor starts as soon as an option or manual mode is started.

Network security:
- The web page has **no login**. Anyone on the WiFi can start, pause and cancel options and change the settings.
- Change `AP_PASS` from the default before using it anywhere other than your desk.
- Do not expose the ESP32 to the internet.

## Building and flashing

```
idf.py build
idf.py flash monitor
```

- Target: ESP32 (ESP32-WROOM-32, for example the AZ-Delivery DevKitC V4).
- **ESP-IDF 5.x is recommended.** The step counter uses the PCNT driver of ESP-IDF 5 (`driver/pulse_cnt.h`). On older versions, set `STEP_COUNT_USE_PCNT` to 0.
- `main/CMakeLists.txt` registers `main.cpp` and lists the required components: `driver`, `esp_timer`, `esp_wifi`, `esp_event`, `esp_netif`, `esp_http_server`, `nvs_flash`. Keep these `PRIV_REQUIRES` if you use your own file.
- No special `sdkconfig` settings are needed.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Switch does nothing at power-up | The switch must be in center once first (see the serial output `WAIT:` / `READY:`) |
| Switch does nothing after a finished option | The switch must go back to center first |
| Switch does nothing on one side | The other option is still unfinished (running or paused). Finish or cancel it |
| Switch does nothing in manual mode | The switch must be in center once after power-up |
| Options cannot be started | Manual mode is selected, select a frame |
| Settings cannot be changed | The motor is turning or an option is unfinished. Finish or cancel it |
| Distance is wrong | `MICROSTEPS` does not match the MS1/MS2 wiring, wrong frame dimensions, or the motor skips steps |
| Motor does not turn at all, but the LED shows running | No step pulses reach the driver. Check the STEP wire on GPIO25 and VM/EN/PDN_UART. Test with `STEP_COUNT_USE_PCNT` set to 0 to rule out the step counter |
| Option never finishes | The step count is not advancing. Check the serial line `ERROR: PCNT ...` or `WARNING: PCNT sees no step pulses` or set `STEP_COUNT_USE_PCNT` to 0 |
| Serial shows `WARNING: PCNT sees no step pulses, using calculated steps` | PCNT cannot read the STEP pad on your ESP-IDF version. The options still finish, but the distance is calculated and less exact |
| Build error in the PCNT code | Older ESP-IDF, set `STEP_COUNT_USE_PCNT` to 0 |
| Switch always reports center | Common terminal not on GND, a series resistor missing, or the contacts are on the wrong GPIOs |
| Switch reports "both inputs LOW" | Both contacts are connected to the same side, or a wiring short |
| Left and right are swapped | Swap the two wires, or set `LENGTH_ON_LEFT` to false |
| Switch reports flickering positions | Loose contact, or increase `SW_DEBOUNCE_MS` |
| LED never turns on | Common pin not connected, resistors missing, or wrong GPIOs |
| LED is on when it should be off (colours inverted) | Wrong polarity, flip `LED_COMMON_ANODE` |
| Wrong colours | The colour legs are on the wrong GPIOs, swap them or change `PIN_LED_R`, `PIN_LED_G`, `PIN_LED_B` |
| One colour much brighter than the others | Adjust `LED_SCALE_R`, `LED_SCALE_G`, `LED_SCALE_B` or the resistor values |
| Network `TMC2209-Motor` not visible | Program not running, or `WIFI_USE_STA` is 1 |
| Page does not load | Not connected to the ESP32 network, or the wrong address (check the serial output) |
| Page shows "no connection" | WiFi dropped, or the ESP32 restarted |
| Motor buzzes but does not turn | Coil pairs mixed up, speed too high at start, or current too low |
| Motor does nothing | VM not powered, PDN_UART not on GND, grounds not common |
| Skips steps or stalls | Acceleration too high, speed too high, Vref too low |
| Driver very hot | Vref too high |
| No serial output | Wrong COM port, or monitor baud rate not 115200 |

## Possible extensions

- Gearbox or belt ratio as a setting.
- Correction for the silk build-up (growing turn length with the layers).
- Different speed or direction per option.
- Count and show the number of turns.
- Wake the ESP32 from deep sleep with the switch. GPIO32 and GPIO33 support ext1 wake-up on LOW, and the internal pull-ups must be kept active in the RTC domain.
- Add a login or token to the web interface.
- Add UART (TMCStepper library) for software current control, StealthChop/SpreadCycle selection and diagnostics.
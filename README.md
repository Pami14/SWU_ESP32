# TMC2209 Switch + Web Control (ESP32-WROOM-32, ESP-IDF, standalone mode)

C++ project for ESP-IDF that drives a stepper motor through a BigTreeTech TMC2209 board in **standalone STEP/DIR mode** (no UART).

A 3-position switch (left / center / right) starts two timed programs. The ESP32 also hosts a web page over WiFi where you set the speed, the direction and the run time of each program, and where you see how long the motor still has to run. All settings and states are sent over the serial port.

File: `main/main.cpp`

## Functionality

### Programs

| Switch position | Program | Default time |
|---|---|---|
| Right (option 2) | "right" | 5 s |
| Left (option 1) | "left" | 10 s |
| Center | nothing selected, pauses a running program | |

Both programs use the same speed and direction, which are set on the web page. The time of each program is set separately (1 to 120 s).

### Rules

1. **Start:** moving the switch to a side starts that program. The motor ramps up and runs until the program time is used up.
2. **Pause:** moving the switch back to center brakes the motor. The remaining time is kept.
3. **Continue:** moving the switch to the same side again continues the program with the remaining time. The motor starts with a new ramp up from the start speed after every pause. This is safer and avoids stalling, because starting at full speed can make the motor skip steps or not turn at all.
4. **Interlock:** while a program is unfinished (running or paused), the other side does nothing.
5. **Finish:** when the time is used up, the motor brakes and stops, and the program is finished.
6. **Re-arm:** after a finished program, the switch must go to center before any program can start again.
7. **Power-up:** after a reset, the switch must be in center once before any program can start, for safety. If it is on a side at power-up, nothing happens until it has been in center.
8. **Wiring fault:** if both switch inputs read LOW, the motor is treated as if the switch were in center (it pauses).

### Run time

The program time counts all the time the motor is turning, including the ramp up and the braking. A program of 5 s means 5 s from the first step to the last step. The speed profile is built so that the motor reaches the start speed exactly when the time ends:

- Ramp up: 1.5 s, from 10 rpm to the set speed.
- Braking: the last 1 s of the program, from the set speed down to 10 rpm.
- Short programs: the ramps overlap, so the motor may never reach the set speed.
- If the set speed is below 10 rpm, the ramps start at the set speed.

### Web page

- **Status:** state (READY, RUNNING, PAUSED, MOVE SWITCH TO CENTER), active program and its source (switch or web), **time remaining**, actual speed, switch position and the set values. It refreshes twice per second.
- **Settings:** speed (5 to 200 rpm), direction, time for the right option and time for the left option (1 to 120 s each), and an **Apply settings** button.
- **Programs:** one button per option (**Start right**, **Start left**). A web program behaves like the switch: the button changes to **Pause** while running and **Continue** while paused. A **Cancel program** button ends an unfinished program (the motor brakes first).
- Settings can only be changed while no program is running or paused. The page disables the controls, and the server rejects changes with HTTP 409.
- While a web program is active, the switch is ignored. While a switch program is active, its web button is disabled.

### LED

The LED on GPIO4 is on while the motor is turning and off when it is stopped, including during a pause.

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
| `SETTINGS: speed=100 rpm  dir=forward  time_right=5 s  time_left=10 s  state=idle  switch=center` | Every 5 s, and in a shorter form (`SETTINGS: speed=... time_right=... time_left=...`) when new values are applied |
| `READY: switch in center, programs armed` | The switch was in center, programs may start |
| `WAIT: move the switch to center to arm the next program` | At start-up, after a finished or cancelled program |
| `PROGRAM: right started (switch), time=5 s` | A program was started (source: switch or web) |
| `PROGRAM: right running  set=100 rpm  dir=forward  remaining=5.0 s` | The motor starts or continues |
| `RUNNING  program=right  set=100 rpm  dir=forward  actual=57 rpm  remaining=3.2 s` | Every second while the motor turns |
| `PROGRAM: right paused, remaining=2.3 s` | The motor stopped after a pause |
| `PROGRAM: right finished` | The time is used up |
| `PROGRAM: right cancelled` | Cancelled from the web page |
| `SWITCH: left (option 1)` / `right (option 2)` / `center (nothing selected)` | The switch position changed (stable for 20 ms) |
| `SWITCH: both inputs LOW, invalid (check wiring)` | Both inputs LOW, a wiring fault |
| `WIFI: ...` | WiFi events and connection info |

## HTTP interface

The web page uses this small API. You can also call it from scripts, for example with `curl`.

| Method | Path | Description |
|---|---|---|
| GET | `/` | Web page |
| GET | `/api/status` | JSON status (see below) |
| POST | `/api/set?rpm=100&dir=forward&right_s=5&left_s=10` | Set speed, direction and times (all parameters optional) |
| POST | `/api/prog?which=right` | Start the program, or pause/continue it if it was started from the web (`right` or `left`) |
| POST | `/api/cancel` | Cancel an unfinished program (the motor brakes first) |

Status fields: `state` (`idle`, `wait_center`, `running`, `paused`), `active` (`none`, `right`, `left`), `source` (`none`, `switch`, `web`), `set_rpm`, `dir`, `time_right_s`, `time_left_s`, `current_rpm`, `remaining_ms`, `switch` (`left`, `center`, `right`, `unknown`).

Example:
```
curl -X POST "http://192.168.4.1/api/set?rpm=120&dir=reverse&right_s=8&left_s=15"
curl -X POST "http://192.168.4.1/api/prog?which=right"
curl http://192.168.4.1/api/status
```

Status codes: 200 OK, 400 for a bad value or a value outside the allowed range, 409 if a program is already active (for `/api/set`, or for a program that conflicts with the active one or is controlled by the switch).

## Configuration (top of `main.cpp`)

| Constant | Default | Meaning |
|---|---|---|
| `WIFI_USE_STA` | 0 | 0 = access point, 1 = join your router |
| `AP_SSID`, `AP_PASS` | TMC2209-Motor, motor1234 | Access point name and password (at least 8 characters) |
| `STA_SSID`, `STA_PASS` | placeholders | Router credentials for station mode |
| `PIN_STEP` | GPIO25 | STEP output |
| `PIN_DIR` | GPIO26 | DIR output |
| `PIN_EN` | GPIO27 | Enable output, active LOW |
| `PIN_LED` | GPIO4 | Status LED (external LED + 330 ohm resistor) |
| `PIN_SW_LEFT` | GPIO32 | Switch left contact (option 1) |
| `PIN_SW_RIGHT` | GPIO33 | Switch right contact (option 2) |
| `SW_POLL_MS` | 10 | Switch polling interval |
| `SW_DEBOUNCE_MS` | 20 | A position must be stable this long before it is accepted |
| `MICROSTEPS` | 8 | Must match the MS1/MS2 wiring |
| `STEPS_PER_REV` | 200 x MICROSTEPS | 1600 for a 1.8 degree motor at 1/8 |
| `MIN_RPM`, `MAX_RPM` | 5, 200 | Allowed speed range |
| `START_RPM` | 10 | Speed where the ramps start and end |
| `RAMP_UP_MS` | 1500 | Acceleration time, also after every pause |
| `RAMP_DOWN_MS` | 1000 | Braking time |
| `MIN_TIME_S`, `MAX_TIME_S` | 1, 120 | Allowed program time (2 minutes maximum) |
| `DEFAULT_TIME_RIGHT_S` | 5 | Default time of the right program |
| `DEFAULT_TIME_LEFT_S` | 10 | Default time of the left program |

If you change `MAX_RPM`, `MIN_TIME_S` or `MAX_TIME_S`, also change the `min` and `max` values in the HTML so the page matches.

If the motor stalls or skips steps while accelerating, increase `RAMP_UP_MS` (for example to 3000), lower the speed, or raise the motor current slightly.

## How it works

- **Tasks:** three FreeRTOS tasks share their state through atomic variables.
  - `switch_task` reads and debounces the switch.
  - `motion_task` runs the program logic and the motor every 10 ms.
  - The HTTP server only stores settings and sends a command (start/pause, cancel) to the motion task, so the web page never blocks the motor.
- **Switch:** `switch_task` polls both inputs every 10 ms. A new position is only accepted after it has been stable for 20 ms (debouncing). Both inputs HIGH means center, and both LOW is a wiring fault.
- **Program logic:** the motion task keeps the remaining time of the active program. It counts down while the motor turns. It decides every 10 ms whether the motor should run (the switch is on the side of the active program, or the web program is running) and ramps the speed up or down accordingly.
- **Step generation:** the LEDC peripheral generates the step signal in hardware as a 50 % duty square wave (10 bit resolution, timer 0). The TMC2209 steps on each rising edge.
- **Step frequency:** `f = rpm x STEPS_PER_REV / 60`. At 100 rpm and 1/8 microstepping that is 2667 Hz.
- **Standstill:** the duty is set to 0, which holds STEP low. The driver stays enabled, so the motor holds its position.
- **Limitation:** the sequence is time-based, not step-counted, so the number of turns can vary slightly. Changing the LEDC frequency while it runs can also cause a very small timing glitch at each update, which is not noticeable on the motor. For exact turn counting, use the RMT peripheral or a hardware timer and count steps.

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

### LED

GPIO4, through a 330 ohm resistor, to an LED, to GND. If your board has a user LED on another GPIO, change `PIN_LED`.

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
| Left | LOW | HIGH | option 1 ("left" program) |
| Right | HIGH | LOW | option 2 ("right" program) |
| (both LOW) | LOW | LOW | invalid, wiring fault, motor pauses |

**Why GPIO32 and GPIO33:** they are the remaining preferred pins on the classic ESP32. They have internal pull-ups and are RTC-capable (useful for deep-sleep wake-up later). GPIO25, 26 and 27 are already used by STEP, DIR and EN. GPIO34 to 39 are input-only without pull-ups, GPIO6 to 11 are the flash, GPIO0, 2, 5, 12 and 15 are strapping pins, and GPIO1 and 3 are the UART. None of these are used.

If you use another ESP32 variant (S3, C3, and so on), check that variant's pin restrictions and change `PIN_SW_LEFT` and `PIN_SW_RIGHT`.

### Pin overview

| GPIO | Function |
|---|---|
| 4 | Status LED |
| 25 | STEP |
| 26 | DIR |
| 27 | EN |
| 32 | Switch left |
| 33 | Switch right |

### Microstepping

| MS2 | MS1 | Microsteps |
|---|---|---|
| GND | GND | 8 |
| GND | 3V3 | 32 |
| 3V3 | GND | 64 |
| 3V3 | 3V3 | 16 |

All modes interpolate to 256 microsteps internally. Connect MS1/MS2 to GND or 3V3 (VCC_IO), never to the motor supply.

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

Network security:
- The web page has **no login**. Anyone on the WiFi can start, pause and cancel programs and change the settings.
- Change `AP_PASS` from the default before using it anywhere other than your desk.
- Do not expose the ESP32 to the internet.

## Building and flashing

```
idf.py build
idf.py flash monitor
```

- Target: ESP32 (ESP32-WROOM-32, for example the AZ-Delivery DevKitC V4).
- `main/CMakeLists.txt` registers `main.cpp` and lists the required components: `driver`, `esp_timer`, `esp_wifi`, `esp_event`, `esp_netif`, `esp_http_server`, `nvs_flash`. Keep these `PRIV_REQUIRES` if you use your own file.
- No special `sdkconfig` settings are needed.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Switch does nothing at power-up | The switch must be in center once first (see the serial output `WAIT:` / `READY:`) |
| Switch does nothing after a finished program | The switch must go back to center first |
| Switch does nothing on one side | The other program is still unfinished (running or paused). Finish or cancel it |
| Switch always reports center | Common terminal not on GND, a series resistor missing, or the contacts are on the wrong GPIOs |
| Switch reports "both inputs LOW" | Both contacts are connected to the same side, or a wiring short |
| Left and right are swapped | Swap the two wires, or swap `PIN_SW_LEFT` and `PIN_SW_RIGHT` |
| Switch reports flickering positions | Loose contact, or increase `SW_DEBOUNCE_MS` |
| Network `TMC2209-Motor` not visible | Program not running, or `WIFI_USE_STA` is 1 |
| Page does not load | Not connected to the ESP32 network, or the wrong address (check the serial output) |
| Page shows "no connection" | WiFi dropped, or the ESP32 restarted |
| Settings cannot be changed | A program is running or paused. Finish or cancel it |
| Motor buzzes but does not turn | Coil pairs mixed up, speed too high at start, or current too low |
| Motor does nothing | VM not powered, PDN_UART not on GND, grounds not common |
| Skips steps or stalls | Ramp too short, speed too high, Vref too low |
| Driver very hot | Vref too high |
| LED never turns on | LED wired the wrong way round, wrong GPIO, or program not running |
| No serial output | Wrong COM port, or monitor baud rate not 115200 |

## Possible extensions

- Count steps for exact positioning and turn counting (RMT peripheral or hardware timer), for example to wind a set number of turns.
- Different speed and direction per option.
- Change the speed while the motor is running.
- Wake the ESP32 from deep sleep with the switch. GPIO32 and GPIO33 support ext1 wake-up on LOW, and the internal pull-ups must be kept active in the RTC domain.
- Add a login or token to the web interface.
- Add UART (TMCStepper library) for software current control, StealthChop/SpreadCycle selection and diagnostics.
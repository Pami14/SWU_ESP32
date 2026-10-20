# TMC2209 Web Control (ESP32-WROOM-32, ESP-IDF, standalone mode)

C++ project for ESP-IDF that drives a stepper motor through a BigTreeTech TMC2209 board in **standalone STEP/DIR mode** (no UART). The ESP32 hosts a web page over WiFi where you set the speed and direction and start a 20 s run. The current settings and the motor state are sent over the serial port.

File: `main/main.cpp`

## Functionality

- Web page for speed (5 to 200 rpm), direction (forward/reverse), start and stop.
- **Start (20 s)** runs one sequence:

| Phase | Duration | Speed |
|---|---|---|
| Ramp up | 1.5 s | 10 rpm up to the set speed (linear) |
| Constant speed | 20 s | set speed |
| Brake (ramp down) | 1 s | set speed down to 10 rpm, then stop |

- **Stop** brakes the motor immediately using the same braking ramp (1 s).
- Speed and direction can only be changed while the motor is stopped. The web page disables the controls while spinning, and the server rejects changes with HTTP 409.
- After a run the motor stays enabled and holds its position.
- The LED on GPIO4 is on while the motor is spinning and off when it is stopped.
- If the set speed is below 10 rpm, the ramp starts at the set speed.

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
| `SETTINGS: speed=100 rpm  dir=forward` | New values were applied from the web page |
| `SETTINGS: speed=100 rpm  dir=forward  state=stopped` | Every 5 s |
| `STATE: SPINNING  set=100 rpm  dir=forward  run=20 s` | At the start of a run |
| `SPINNING  set=100 rpm  dir=forward  actual=57 rpm  remaining=24 s` | Every second while spinning |
| `STATE: STOPPED` | When the run ends |
| `STATE: STOPPED  (stopped by user)` | When the run was ended with Stop |
| `WIFI: ...` | WiFi events and connection info |

The `remaining` value counts the whole run, including the ramps.

## HTTP interface

The web page uses this small API. You can also call it from scripts, for example with `curl`.

| Method | Path | Description |
|---|---|---|
| GET | `/` | Web page |
| GET | `/api/status` | JSON with `state`, `set_rpm`, `dir`, `current_rpm`, `remaining_s` |
| POST | `/api/set?rpm=100&dir=forward` | Set speed and direction (`dir` is `forward` or `reverse`) |
| POST | `/api/start` | Start a run |
| POST | `/api/stop` | Stop the run (braking ramp) |

Example:
```
curl -X POST "http://192.168.4.1/api/set?rpm=120&dir=reverse"
curl -X POST http://192.168.4.1/api/start
curl http://192.168.4.1/api/status
```

Status codes: 200 OK, 400 for a bad value or an rpm outside the allowed range, 409 if the motor is already spinning.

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
| `MICROSTEPS` | 8 | Must match the MS1/MS2 wiring |
| `STEPS_PER_REV` | 200 x MICROSTEPS | 1600 for a 1.8 degree motor at 1/8 |
| `MIN_RPM`, `MAX_RPM` | 5, 200 | Allowed speed range |
| `START_RPM` | 10 | Speed where the ramps start and end |
| `RAMP_UP_MS` | 1500 | Acceleration time |
| `RAMP_DOWN_MS` | 1000 | Braking time |
| `RUN_MS` | 20000 | Time at the set speed |

If you change `MAX_RPM`, also change `max="200"` in the HTML (the number field and the slider) so the page matches.

If the motor stalls or skips steps while accelerating, increase `RAMP_UP_MS` (for example to 3000), lower the speed, or raise the motor current slightly.

## How it works

- **Tasks:** the HTTP server only sets the shared settings and request flags. A separate FreeRTOS task (`motion_task`) runs the motion, so the web page never blocks the motor.
- **Step generation:** the LEDC peripheral generates the step signal in hardware as a 50 % duty square wave (10 bit resolution, timer 0). The TMC2209 steps on each rising edge.
- **Ramps:** `run_segment()` changes the LEDC frequency every 10 ms, linearly over time.
- **Step frequency:** `f = rpm x STEPS_PER_REV / 60`. At 100 rpm and 1/8 microstepping that is 2667 Hz.
- **Standstill:** the duty is set to 0, which holds STEP low. The driver stays enabled.
- **Limitation:** changing the LEDC frequency while it runs can cause a very small timing glitch at each update. This is not noticeable on the motor. For exact step counting, use the RMT peripheral or a hardware timer instead.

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
- If the motor stalls, press Stop quickly, because a stalled energized motor heats up.

Network security:
- The web page has **no login**. Anyone on the WiFi can start and stop the motor.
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
| Network `TMC2209-Motor` not visible | Program not running, or `WIFI_USE_STA` is 1 |
| Page does not load | Not connected to the ESP32 network, or the wrong address (check the serial output) |
| Page shows "no connection" | WiFi dropped, or the ESP32 restarted |
| Start button does nothing | Motor already spinning, or the page was not reloaded after a restart |
| Motor buzzes but does not turn | Coil pairs mixed up, speed too high at start, or current too low |
| Motor does nothing | VM not powered, PDN_UART not on GND, grounds not common |
| Skips steps or stalls | Ramp too short, speed too high, Vref too low |
| Driver very hot | Vref too high |
| LED never turns on | LED wired the wrong way round, wrong GPIO, or program not running |
| No serial output | Wrong COM port, or monitor baud rate not 115200 |

## Possible extensions

- Add a login or token to the web interface.
- Change the speed while the motor is running.
- Make the run time adjustable on the web page.
- Count steps for exact positioning (RMT peripheral or hardware timer).
- Add UART (TMCStepper library) for software current control, StealthChop/SpreadCycle selection and diagnostics.
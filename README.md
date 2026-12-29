# WIG Ekranoplan: Small-Scale Wing-in-Ground-Effect Craft

An RC-scale wing-in-ground-effect (WIG) craft, or ekranoplan, with an ESP32 flight controller. A pilot flies it from a phone web app over Wi-Fi while the firmware keeps the craft level in pitch and roll and holds its heading.

Third-year minor project for Control Systems, Department of Electronics and Communication Engineering, National Institute of Technology Goa.

DEMO VID:-https://youtu.be/YgxtHp3kTcw

![Flight prototype in a low-level test run](images/flight.jpg)

## Overview

A WIG craft flies within about one wingspan of a surface. The surface raises the pressure under the wing and cuts induced drag, but lift and pitching moment change quickly with height, so attitude control is the central problem.

| Parameter | Value |
|---|---|
| Length / span / mean chord | 0.60 m / 0.55 m / 0.15 m |
| Wing area | 0.081 m² (delta planform, aspect ratio about 3.75) |
| Design cruise | 73 mm above the surface (h/b = 0.133) at 7 m/s |
| Estimated induced-drag reduction at cruise | about 18 % (Wieselsberger) |
| Airframe | Foam board, delta wing with endplates, raised tail |
| Propulsion | Two motors on independent PWM channels (differential thrust) |
| Controller | ESP32 DevKit V1 and MPU6050 IMU |

All gains and ground-effect numbers are design estimates. Water trials are still to be done.

## Features

- **Attitude estimation:** MPU6050 gyro integration with a complementary filter (up to 200 Hz), gyro bias learned at start-up and re-learned while the board is still.
- **Pitch stabiliser:** PD law on the elevator servo (angle error plus filtered gyro rate), with a continuous deadband, output smoothing and slew limit.
- **Roll level and heading hold:** left/right motor differential added to the pilot's steering. Heading hold engages when the steer stick is centred.
- **Phone web app:** served by the ESP32 itself, with throttle, steering and elevator controls, an artificial-horizon ball, link/IMU status, and ARM and STOP buttons.
- **Safety:** arm only at zero throttle, 800 ms command-timeout failsafe, STOP button, motors cut at the start of an over-the-air update.
- **Live tuning:** nine pitch-loop parameters adjustable from sliders, printed as C constants.
- **Telemetry:** 40 Hz ring buffer served over HTTP (`/telem`).
- **Over-the-air updates:** via ArduinoOTA.

## Hardware

| Part | Notes |
|---|---|
| ESP32 DevKit V1 | Runs control, Wi-Fi access point and web server |
| MPU6050 IMU | I²C, address 0x68 |
| Elevator servo | Hobby servo, 50 Hz, 25° to 160° travel, neutral 65° |
| Two motors with drivers | Driven by 10 kHz, 8-bit PWM |

### Pinout

| Function | GPIO |
|---|---|
| Left motor PWM | 25 |
| Right motor PWM | 26 |
| Elevator servo | 27 |
| MPU6050 SDA | 21 |
| MPU6050 SCL | 22 |

## Getting started

### Build and flash

1. Install the Arduino IDE and the **ESP32 board package** (Espressif).
2. Select the board **ESP32 Dev Module** (DevKit V1).
3. Open the firmware sketch in `firmware/` and upload it. It uses only libraries bundled with the ESP32 core: `WiFi`, `WebServer`, `ArduinoOTA`, `Update`, `Wire`.
4. Open the Serial Monitor at 115200 baud. It should print `MPU OK` and the access-point IP address.

> Change the Wi-Fi SSID and password at the top of the sketch before using the craft in a shared area. The default credentials are in the source and the web app has no login, so anyone on the network can arm the craft.

### Fly (or bench test)

1. **Remove or secure the propellers for bench tests.**
2. Power the craft and leave it still on a level surface for the IMU calibration (a few seconds).
3. Join the craft's Wi-Fi network from your phone and open `http://192.168.4.1/`.
4. Press **ZERO LEVEL & HDG** with the craft in its flight attitude.
5. Set the throttle to zero and press **ARM**.
6. Raise the throttle. Move the steer stick to turn. Release it and the craft holds the new heading.
7. Press **STOP** to cut the motors at any time.

Keyboard controls on a laptop: `W`/`S` throttle, `A`/`D` steer, `Up`/`Down` elevator, `X` throttle cut, `Space` stop.

### Check the correction signs first

Before the first run, tilt and turn the craft by hand with the motors clear and confirm that each correction pushes the right way. If one does not, flip the matching constant at the top of the sketch:

`PITCH_SERVO_SIGN`, `ROLL_MOTOR_SIGN`, `YAW_MOTOR_SIGN`, `STEER_MOTOR_SIGN`

## How it works

```
phone web app --Wi-Fi/HTTP--> ESP32 --> mixing + stabilisation --> motors + elevator servo
MPU6050 --> attitude estimator (complementary filter) --> stabilisation
```

| Loop | Output | Default values |
|---|---|---|
| Pitch | Elevator correction about the pilot setting, limited to ±20° | Kp 0.6, Kd 0.08, deadband 1.0°, no integral |
| Roll level | L/R motor differential, 18–30 % of full scale | Deadband 1.8°, full authority at 25° |
| Heading hold | L/R motor differential, 14–24 % of full scale | Deadband 3°, full authority at 40° |
| Throttle | Both motors | Set by the pilot |

Complementary filter: α = 0.995 (about 1 s time constant, 0.16 Hz crossover at a 5 ms step). Heading comes from gyro integration only, so it drifts slowly. Zero it before each run.

### Failsafe triggers

- No control command for 800 ms while armed
- STOP pressed, or arm withdrawn
- Three missed heartbeats in the app
- Start of an over-the-air update

The failsafe sets both motors to zero and disarms. It is in firmware only. A hardware motor cut has not been added yet.

### Live-tunable parameters

| Parameter | Default | Meaning |
|---|---|---|
| `PITCH_KP` | 0.6 | Elevator degrees per degree of pitch error |
| `PITCH_KD` | 0.08 | Damping, per degree/s of pitch rate |
| `PITCH_RATE_LP` | 0.2 | Gyro-rate smoothing |
| `PITCH_OUT_LP` | 0.3 | Servo-output smoothing |
| `PITCH_DEADBAND` | 1.0 | Continuous deadband (deg) |
| `PITCH_MAX_CORR` | 20 | Maximum correction (deg) |
| `PITCH_TARGET` | 0 | Pitch target (deg) |
| `CORR_MAX_STEP` | 8 | Slew limit (deg per 20 ms) |
| `CF_ALPHA` | 0.995 | Complementary-filter gyro trust |

Changes made in the app are lost at reboot. Copy good values into the sketch.

### HTTP endpoints

| Endpoint | Purpose |
|---|---|
| `/` | Web app |
| `/ctl?t=&s=&arm=` | Heartbeat: throttle (0–255), steer (−100 to 100), arm. Returns state as JSON |
| `/servo?a=` | Pilot elevator angle |
| `/zero` | Zero pitch, roll and heading |
| `/tune` | Read or set pitch-loop parameters |
| `/telem?since=N` | New telemetry samples (up to 8 per reply) |
| `/ping` | Connection check |

## Known limitations

- No height sensor. Pitch and roll are stabilised, but height is judged by the pilot.
- Motor mixing and the roll/heading corrections run inside the `/ctl` handler, so they update at the app's heartbeat rate (about 10 Hz) rather than the 200 Hz of the estimator.
- The pitch output filter is advanced on every call of the stabiliser function, so its effective time constant depends on request traffic.
- The pitch law has no integral term.
- Heading has no absolute reference (no magnetometer).
- Failsafe is software only.

## Roadmap

- Complete VSPAERO and CFD sweeps for a plant model
- Water trials: taxi, low-speed hops, then cruise with a tether or chase boat
- Move motor mixing into the main loop
- Integral action on pitch, magnetometer or Kalman filter for heading
- Hardware motor cut
- Time-of-flight rangefinder and a cascaded height-hold loop
- More powerful brushless motors

## Project report

The minor project report covers the ground-effect theory, aerodynamic sizing, control design and the verification plan: [`docs/WIG_Ekranoplan_Minor_Project_Report.pdf`](docs/WIG_Ekranoplan_Minor_Project_Report.pdf)

| First prototype (aerodynamic test model) | Flight prototype |
|---|---|
| ![First prototype](images/model_a.png) | ![Flight prototype](images/proto_top.png) |

## Repository layout

```
.
├── README.md
├── firmware/        ESP32 sketch (.ino)
├── docs/            Project report (PDF) and LaTeX source
└── images/          Photos used in this README
```

## Authors

- Omprakash Jena (24ECE1029)
- Arpit Passi (24ECE1004)
- Akil Priyan (24ECE1001)

National Institute of Technology Goa, November 2026.

## License

Add a license of your choice (for example MIT) as a `LICENSE` file.

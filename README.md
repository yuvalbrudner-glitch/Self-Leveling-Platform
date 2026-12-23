# Self-Leveling Platform (FRDM-K64F)

A two-axis self-balancing platform. An IMU mounted on the platform reports its tilt to an NXP FRDM-K64F, and two servos adjust pitch and roll so the platform stays level while the base underneath it is moved or rotated. A PID controller does the balancing, and an optional machine-learning model (linear regression trained on logged PID data) can drive the servos instead, with the PID kept running as a fallback.

Final project for **EE 128** at UC Riverside.

**Demos:** [Demo 1](https://youtube.com/shorts/bLHCRikDO8U) · [Demo 2](https://youtube.com/shorts/kKUep5vzYmw)

**Team:** Derrick Do, Yuval Brudner, Brandon Renteria

---

## How it works

```
LSM6DSOX IMU ──I2C──► FRDM-K64F ──PWM (50 Hz)──► pitch servo
 (accel + gyro)        │                      └──► roll servo
                       └──UART (115200)──► PC: CSV logging / ML training
```

Every 10 ms (100 Hz) the K64F:

1. Reads accelerometer and gyro data from the IMU over I2C.
2. Estimates pitch and roll with a complementary filter (98% gyro, 2% accelerometer).
3. Computes the error from the reference pose and runs a PID per axis (or the ML model, if enabled).
4. Rate-limits the result and writes it to the servos as a pulse width.

The reference ("level") pose is whatever pose you hold the platform in during startup, not the IMU's own zero. That makes it easy to compensate for a platform that isn't mechanically level.

## Hardware

| Part | Notes |
|---|---|
| FRDM-K64F dev board | Runs the controller |
| LSM6DSOX IMU breakout | 6-axis accel + gyro, I2C. Soldered with 90° header pins to fit the platform |
| 2× MG90S metal-gear servos | Pitch and roll |
| DC power supply | Powers the servos (5 V). Ground is shared with the K64F |
| 2× 470 µF capacitors | On the servo supply, to absorb current spikes |
| 3D-printed platform | Designed in Fusion 360, about 12 h of print time |
| M6 threaded rod, jumper wires | Linkages and wiring |

### Wiring

| Signal | K64F pin | Connects to |
|---|---|---|
| I2C SCL | PTE24 | IMU SCL |
| I2C SDA | PTE25 | IMU SDA |
| 3.3 V / GND | 3V3 / GND | IMU power |
| Pitch servo PWM | PTC2 (FTM0_CH1) | Pitch servo signal |
| Roll servo PWM | PTC3 (FTM0_CH2) | Roll servo signal |
| Servo power | external 5 V supply | Servo V+ (K64F GND tied to supply GND) |

Do not power the servos from the K64F. Their current spikes will brown out the board and corrupt the I2C reads.

## Repository layout

> Adjust this to match your actual repository.

```
├── src/main.c            # K64F firmware (bare metal, Kinetis Design Studio)
├── ml/
│   ├── train.py          # trains the linear model, writes model.h
│   └── model.h           # generated weights, included by the firmware as MODEL.h
├── data/test2.csv        # example training log
└── docs/                 # report, schematic, CAD files
```

## Building and running the firmware

1. Open the project in **Kinetis Design Studio** and build.
2. Flash the board over the OpenSDA USB port.
3. Open a serial terminal (for example PuTTY) on the board's COM port at **115200 baud, 8N1**.
4. Reset the board and follow the startup sequence below.

### Startup sequence

| Step | What happens | What you do |
|---|---|---|
| 0 | Servos start released (no pulses) so nothing moves on reset | Remove any object from the platform |
| 1. Servo probe | Each servo is nudged ±5° and the IMU response is measured. This finds each servo's direction and gain, and detects swapped axes | Keep the base still |
| 2. Hand positioning | Servos are released again for 8 seconds | Move the platform to the pose you want to hold |
| 3. Capture | Gyro bias and the reference pose are measured. The servos wake up at that pose | Let go and keep it still for about 2 seconds, then place the object on the platform |

The IMU's mounting orientation is detected automatically at startup, and the axes are flipped in software if it is upside down.

### Serial output

Lines beginning with `#` are status messages. After the startup sequence the firmware prints a CSV stream at 50 Hz:

```
pitch,roll,gyro_p,gyro_r,ax,ay,az,pc_p,pc_r,wr_p,wr_r
```

| Column | Meaning |
|---|---|
| `pitch`, `roll` | Filtered platform angles (deg) |
| `gyro_p`, `gyro_r` | Bias-corrected rates (deg/s) |
| `ax`, `ay`, `az` | Acceleration (g) |
| `pc_p`, `pc_r` | Servo commands sent on the previous loop (deg from servo centre) |
| `wr_p`, `wr_r` | Servo commands sent on this loop |

## Configuration

The main options are `#define`s at the top of `main.c`.

| Setting | Default | Purpose |
|---|---|---|
| `LOOP_HZ` | 100 | Control loop rate |
| `ALPHA` | 0.98 | Complementary filter gyro weight |
| `KP`, `KI`, `KD` | 0.25, 0.8, 0.004 | PID gains (output in servo degrees) |
| `DEADBAND_DEG` | 0.3 | Errors smaller than this are ignored, which stops hunting at rest |
| `SERVO_HYST_DEG` | 0.25 | The pulse width only changes when the command moves this much |
| `SERVO_MAX_RATE_DPS` | 150 | Slew limit |
| `SERVO_LIMIT_DEG` | 15 | Correction travel on each side of the held pose |
| `SERVO_HARD_DEG` | 40 | Absolute travel each side of servo centre |
| `FAULT_DEG` | 40 | If tilt exceeds this (picked up or flipped), the servos go back to the startup pose |
| `AUTO_CAL` | 1 | Probe the servos at startup |
| `HAND_POSITION` | 1 | Set the reference pose by hand |
| `CAL_HOLD_MODE` | 0 | 1 = hold servos at centre and print angles, for mechanical setup |
| `USE_ML` | 0 | 1 = the learned model drives the servos |

## Machine-learning controller

Instead of hand-tuning the control law, the platform can learn it from example data.

**Approach.** While the PID runs, the firmware logs the IMU readings alongside the servo commands. A linear regression is trained offline to predict the servo command from the current state. The trained weights are pasted into the firmware as a C header.

| | |
|---|---|
| Inputs (9) | `pitch, roll, gyro_p, gyro_r, ax, ay, az`, plus the previous pitch and roll servo commands |
| Outputs (2) | pitch and roll servo commands (deg from centre) |
| Model | `sklearn.linear_model.LinearRegression`, 80/20 split by time |

**Safety.** The PID keeps running in the background. The model's output is used only if it is a valid number and is within 25° of the PID's output (`ML_MAX_DEV_DEG`). Otherwise the PID value is used. The model output is also limited to the servo travel window, and goes through the same slew limit and hysteresis as the PID.

### Training workflow

1. Build with `USE_ML 0`. The PID drives the servos and the firmware logs CSV.
2. Capture the serial output to a file (for example with PuTTY's session logging). Move the base through pitch and roll, slowly and quickly, for several minutes.
3. Clean the log so the first line is the CSV header and every other line is a CSV row. Delete the terminal banner and any `#` status lines.
4. Train:
   ```
   pip install numpy pandas scikit-learn
   python train.py test2.csv
   ```
   This writes `model.h`.
5. Copy `model.h` into the firmware project. Set `USE_ML 1`, rebuild, and flash.

## Design notes and issues we hit

- **IMU noise.** At rest the readings fluctuated enough to make the servos jitter. We added a dead band so the controller only reacts to larger changes, and a hysteresis on the servo pulse so 1-2 µs of noise doesn't buzz the servos.
- **Servo coupler slip.** The printed coupler between the servo spline and the threaded rod was a friction fit that wore loose with testing. We removed the couplers and bonded the joints to the rod with cyanoacrylate adhesive.
- **IMU header pins.** The straight pins made the board too tall for the design, so we resoldered 90° pins.
- **I2C reliability.** The firmware uses timeouts on every bus wait and, after repeated read failures, clocks out the bus to free a stuck slave and re-initializes the IMU.

## Limitations

- The platform's freedom of movement in pitch and roll is mechanically limited, so it balances within a range of tilt, not for arbitrary orientations.
- A servo cannot respond instantly, so sudden jolts will move the platform before the correction catches up.
- The model is only as good as its training data. It performs best on motions similar to what was logged, and the PID fallback covers the rest.

## Documentation

The full report, with the block diagram, schematic, CAD renders and complete source listing, is in `docs/`.

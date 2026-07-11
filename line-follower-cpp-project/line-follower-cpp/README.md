# Line Following Robot — Raspberry Pi (C++)

Originally built in March 2019 as a hobby/college project; published to GitHub now.

## Hardware

- Raspberry Pi (any model with 40-pin GPIO header)
- 3x IR line sensors (digital output), wired to GPIO 17 (left), 27 (center), 22 (right)
- L298N dual H-bridge motor driver
- 2x DC gear motors (left/right) + wheels + caster
- External battery pack for the motor driver (do not power motors from the Pi's 5V rail)

GPIO pin map (BCM numbering) is set in `LineFollowerRobot`'s constructor in
`LineFollower.cpp` and can be changed to match your wiring.

## How it works

Restructured with `Motor`, `IrSensorArray`, and `PidController` classes.
Computes a continuous error term from the sensor pattern and feeds it
through a PID loop for smoother steering than pure bang-bang control.

## Dependencies

Uses [pigpio](http://abyz.me.uk/rpi/pigpio/) for GPIO access:

```bash
sudo apt update
sudo apt install pigpio libpigpio-dev
```

## Build

```bash
make
# or directly:
g++ -std=c++17 LineFollower.cpp -o line_follower -lpigpio -lpthread
```

## Run

pigpio requires root for GPIO access:

```bash
sudo ./line_follower
```

Press `Ctrl+C` to stop; motors are cut cleanly on exit.

## Tuning

- `kBaseSpeed` controls overall speed.
- PID gains (`kp`, `ki`, `kd`) are set in `LineFollowerRobot`'s constructor
  and can be tuned for your track's curvature and surface.
- If your sensors are active-low (output LOW when the line is detected),
  flip `activeLevel` in the `IrSensorArray` constructor call.

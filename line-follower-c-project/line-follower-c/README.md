# Line Following Robot — Raspberry Pi (C)

Originally built in March 2019 as a hobby/college project; published to GitHub now.

## Hardware

- Raspberry Pi (any model with 40-pin GPIO header)
- 3x IR line sensors (digital output), wired to GPIO 17 (left), 27 (center), 22 (right)
- L298N dual H-bridge motor driver
- 2x DC gear motors (left/right) + wheels + caster
- External battery pack for the motor driver (do not power motors from the Pi's 5V rail)

GPIO pin map (BCM numbering) is defined at the top of `line_follower.c` and can
be changed to match your wiring.

## How it works

Straightforward bang-bang steering: reads the three IR sensors each loop
iteration and decides to drive straight, turn left, turn right, or stop
based on which sensors see the line.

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
gcc line_follower.c -o line_follower -lpigpio -lpthread
```

## Run

pigpio requires root for GPIO access:

```bash
sudo ./line_follower
```

Press `Ctrl+C` to stop; motors are cut cleanly on exit.

## Tuning

- `BASE_SPEED` / `TURN_SPEED` control overall speed.
- If your sensors are active-low (output LOW when the line is detected),
  flip `IR_ACTIVE`.

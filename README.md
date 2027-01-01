# Line Follower Robot — PID Simulation

A complete **PID-controlled line-follower robot simulation** in pure Python: track model, IR sensor model, PID controller with anti-windup, and differential-drive kinematics. The controller structure mirrors what you would port to an Arduino/ESP32 robot.

```
        sensor bar (lookahead)
           [o][o][o][o][o]
                |
   line  ~~~~~~~|~~~~~~~~~~~~~   <- sine track  y = A·sin(kx)
                |
             [ robot ]  -- steering = PID(error)
```

## How it works

1. **Track** — the black line is a sine curve `y = 0.6·sin(0.55x)`, 30 m long.
2. **Sensor model** — a sensor bar 0.18 m ahead of the robot measures the lateral offset from the line, quantised to 0.02 m steps like a real 5-sensor IR array.
3. **PID controller** — `output = kp·e + ki·∫e + kd·de/dt`, with integral anti-windup clamping and motor saturation (±2.5 rad/s).
4. **Robot kinematics** — heading integrates the steering yaw rate; position integrates speed along heading.
5. The robot starts **0.35 m off the line** and must recover, then track the curve to the end. If the error exceeds 0.45 m, the line is "lost" and the run fails.

## Usage

```python
from line_follower import PIDController, simulate

result = simulate(PIDController(kp=2.2, ki=0.05, kd=0.35))
print(result.completed, result.time, result.rms_error)
```

Run the gain-comparison demo:

```bash
python3 line_follower.py
```

```
PID line follower — 30 m sine track, start 0.35 m off the line

gains (kp, ki, kd)        done   time    max err   rms err
(1.2, 0.0, 0.0)           True   56.7    0.300     0.097
(2.2, 0.05, 0.35)         True   56.3    0.300     0.051
(3.5, 0.1, 0.6)           True   56.2    0.300     0.036
(6.0, 0.0, 0.0)           True   56.2    0.300     0.031
```

The tuned PID cuts RMS tracking error by ~47% versus proportional-only control — the derivative term damps the oscillation a P-only robot shows on curves.

## Tests

```bash
python3 -m unittest discover -s tests -v
```

11 tests: PID terms individually (P, integral clamp, derivative, reset), sensor sign/quantisation, full-track completion, line-loss with no control, and PID-vs-P performance.

## Requirements

Python 3.10+ · standard library only

## License

MIT

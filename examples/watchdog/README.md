# Watchdog polling and motor cutoff

How much time can a fault spend waiting for the next poll? This headless
MuJoCo example tries every whole-microsecond fault offset in a 1 kHz cycle.
It measures the interval from fault onset to the first zero motor force.

From this directory, in a Python 3.12 virtual environment, run

```sh
python -m pip install -r requirements.txt
python watchdog_sweep.py
python -m unittest -v
```

The motor applies 1 N to a frictionless 1 kg slider. A persistent fault
becomes visible at the first poll at or after onset. The watchdog then
commands zero force. MuJoCo models a 40 µs command delay using the motor's
[control history](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-general-delay).

| Poll interval | Worst latency | Offsets missing the strict < 1 ms target |
| ---: | ---: | ---: |
| 1,000 µs | 1,039 µs | 40 of 1,000 |
| 250 µs | 289 µs | 0 of 1,000 |

For example, a fault 1 µs after a 1 ms poll waits 999 µs for detection.
The 40 µs actuator delay takes the total to 1,039 µs. A fault 40 µs after
that poll takes exactly 1,000 µs, which also misses the target.

These are simulated times. The model assumes an immediately observable
fault and ideal periodic polling. It omits bus faults and scheduling jitter.
The slider coasts after cutoff, so the result measures loss of drive force
only. Mechanical stopping time would require a separate test.

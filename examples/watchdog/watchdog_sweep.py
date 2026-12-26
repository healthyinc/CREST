"""Measure fault-to-zero-force latency across one 1 kHz control cycle."""

from dataclasses import dataclass

import mujoco
import numpy as np

PERIOD_US = 1_000
LIMIT_US = 1_000  # Strict upper bound from fault onset to zero motor force.


@dataclass(frozen=True)
class Trial:
    fault_us: int
    detected_us: int
    cutoff_us: int
    speed_at_cutoff: float
    speed_after_100_us: float

    @property
    def latency_us(self):
        return self.cutoff_us - self.fault_us

    @property
    def missed(self):
        return self.latency_us >= LIMIT_US


def slider(delay_us):
    """One free 1 kg slider, with one control history sample per microsecond."""
    return mujoco.MjModel.from_xml_string(f"""
    <mujoco>
      <option timestep="1e-6" gravity="0 0 0"/>
      <worldbody>
        <body>
          <joint name="x" type="slide" axis="1 0 0"/>
          <geom type="box" size=".05 .05 .05" mass="1"/>
        </body>
      </worldbody>
      <actuator>
        <motor joint="x" nsample="{delay_us}" delay="{delay_us}e-6"/>
      </actuator>
    </mujoco>
    """)


def measure_cutoff(model, detected_us):
    """Issue a stop command and observe the first zero-force sample."""
    data = mujoco.MjData(model)
    data.ctrl[0] = 1
    # Start with a steady 1 N command, including the delayed inputs.
    samples = model.actuator_history[0, 0]
    if samples:
        mujoco.mj_initCtrlHistory(model, data, 0, None, np.ones((samples, 1)))
    mujoco.mj_step(model, data, nstep=detected_us)
    if data.actuator_force[0] != 1:
        raise RuntimeError("Expected a powered motor before fault detection")

    data.ctrl[0] = 0
    for _ in range(LIMIT_US + 1):
        # Refresh force at the current time, including a possible immediate stop.
        mujoco.mj_forward(model, data)
        if data.actuator_force[0] == 0:
            cutoff_us = round(data.time * 1_000_000)
            speed = float(data.qvel[0])
            mujoco.mj_step(model, data, nstep=100)
            return cutoff_us, speed, float(data.qvel[0])
        mujoco.mj_step(model, data)
    raise RuntimeError("Motor force remained nonzero for 1 ms after detection")


def sweep(poll_us: int, delay_us: int = 40) -> list[Trial]:
    """Poll from startup. A fault coincident with a poll is visible to that poll."""
    if type(poll_us) is not int or type(delay_us) is not int:
        raise TypeError("Use whole microseconds")
    if not 1 <= poll_us <= PERIOD_US or not 0 <= delay_us <= LIMIT_US:
        raise ValueError(
            "Expected a poll interval of 1..1000 us and a delay of 0..1000 us"
        )

    model = slider(delay_us)
    responses = {}
    trials = []
    for fault_us in range(PERIOD_US, 2 * PERIOD_US):
        detected_us = ((fault_us + poll_us - 1) // poll_us) * poll_us
        # Until detection the fault has no effect on the drive. All faults
        # seen at the same poll produce the same control history.
        if detected_us not in responses:
            responses[detected_us] = measure_cutoff(model, detected_us)
        trials.append(Trial(fault_us, detected_us, *responses[detected_us]))
    return trials


if __name__ == "__main__":
    for interval in (PERIOD_US, 250):
        cases = sweep(interval)
        worst = max(cases, key=lambda case: case.latency_us)
        misses = sum(case.missed for case in cases)
        print(
            f"Poll every {interval:4} us | worst {worst.latency_us:4} us | "
            f"missed {misses:2}/{len(cases)} | fault at {worst.fault_us} us"
        )
        print(
            f"  Speed at cutoff {worst.speed_at_cutoff:.6f} m/s, "
            f"100 us later {worst.speed_after_100_us:.6f} m/s"
        )

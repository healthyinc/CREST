# CREST: Cyber-Physical Real-Time Execution and Sim-to-Real Workflow Toolkit

CREST aims to let developers test a deterministic sense-compute-actuate workflow in simulation and deploy the same execution graph to a low-cost microcontroller. For example, a graph could read a joint angle over I2C or SPI, compute a correction, and send a motor command over CAN.

## Project status

This repository currently contains the project outline. It does not yet include the embedded runtime or the bridge between [Renode](https://renode.io/) and [MuJoCo](https://mujoco.org/).

The proposed 1 kHz control loop and sub-millisecond watchdog response are separate design targets. At 1 kHz, each control period lasts 1 ms. Verifying the watchdog requires measuring the time from a fault to the actuator reaching its safe state.

Planned integrations include [Zephyr RTOS](https://www.zephyrproject.org/), [micro-ROS](https://micro.vulcanexus.org/), [WATER](https://github.com/healthyinc/WATER), and [CONTROL-CORE](https://github.com/ControlCore-Project/).

## Community & Discussions

Use [CREST Discussions](https://github.com/healthyinc/CREST/discussions) to ask questions or discuss the architecture.

For Google Summer of Code (GSoC), see the CREST entry in [Alaska's project ideas](https://github.com/uaanchorage/GSoC#project-ideas) for the proposed scope and code challenge. Alaska's [pull request guidelines](https://github.com/uaanchorage/GSoC/blob/main/CONTRIBUTOR-GUIDE.md#pull-requests-prs-during-the-application-period) explain how to handle bug fixes and project prototypes during the application period.

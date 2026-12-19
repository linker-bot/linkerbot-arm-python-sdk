# LinkerBot Arm Python SDK

English | [简体中文](README_zh.md)

All four arm models use `CANTransport` by default. Set
`LINKERBOT_ARM_TRANSPORT=dispatcher` to explicitly use the low-level backend.
Both backends require Transport 1.0.1 or later within the 1.x series.
Failed connections require closing and recreating the arm. See the
[backend guide](docs/TRANSPORT.md) for installation, recovery and validation scope.

Python SDK for **A7, A7lite, P7 and H75** robotic arms, with joint control, feedback and
forward/inverse kinematics. Requires Python 3.10+. Install `linkerbot-arm` and import `linkerbot_arm`.

## Installation

After Arm 1.0.1 is published to PyPI, install the released SDK:

```bash
python -m pip install "linkerbot-arm[kinetix]==1.0.1"
python -m pip check
```

The base SDK requires NumPy >=1.24, SciPy >=1.10, Pydantic 2.x and
`linkerbot-transport[can]`. The source repository is
[linker-bot/linkerbot-arm-python-sdk](https://github.com/linker-bot/linkerbot-arm-python-sdk),
with `main` as its default branch. The distribution and import names remain
`linkerbot-arm` and `linkerbot_arm`. To obtain and install the source from GitHub, run:

```bash
git clone --branch main https://github.com/linker-bot/linkerbot-arm-python-sdk.git
cd linkerbot-arm-python-sdk
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[kinetix]'
```

See the [installation guide](docs/INSTALLATION.md) for environment configuration.

All four arm constructors require Pinocchio; the current validation baseline is 4.1.0.
The `kinetix` extra declares `pin>=4.1.0` for pip dependency installation. SDK kinematics
are available with the base package when compatible Pinocchio is already present;
install it with `python -m pip install -e .`.
ROS2 environments should install the base package and compatible system Pinocchio.
See the [ROS2 guide](docs/ROS2.md) for the validated Jazzy combination and deployment lock.

## Quick start

[Configure CAN](docs/zh/src/reference/can.md), connect and power the arm, then run:

```python
from linkerbot_arm import A7, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=100, temperature_hz=1))
    previous = arm.get_snapshot()
    sample = arm.wait_for_snapshot(previous, timeout=0.1)
    if sample.snapshot_sequence != previous.snapshot_sequence and sample.angles is not None:
        print(sample.angles, sample.measured_speeds, sample.torques)
```

Replace `A7` with `A7lite`, `P7` or `H75` for other models, and use `side="right"` for a right arm.
Construction opens CAN, checks the motors and reads their initial state. The context manager closes the connection.
P7 provides seven-axis joint position control. J1–J5 use Profile Position (PP).
J6–J7 use P-T-M internally to track position targets, with torque feedforward set to 0 N·m by default.
`get_torques()` returns drive-reported joint torque in N·m. The arm SDK does not expose joint torque control
or end-effector force control.

When creating a P7 instance, the SDK checks the P-T-M mode of J6–J7. If it needs to change the mode,
it enters Rest, writes and saves the Flash mode, then verifies the readback.
Set velocity and acceleration explicitly before moving. See the [P7 reference](docs/zh/src/reference/p7/README.md).

`set_angles()` submits a seven-joint target without SDK trajectory planning.
`move_j()` plans to a joint endpoint; `move_p()` plans to a Cartesian endpoint without
requiring a line; `move_l()` requires a straight TCP path. The example above only reads
feedback. If waiting times out, the returned snapshot sequence is unchanged.
After a software stop, use `resume()` explicitly; it does not replay targets or home the arm.
See [migration notes](docs/MIGRATION.md).

H75 supports PP/CSP and brakes on joints 1/2. Use `get_currents()` for amperes;
torque conversion is unavailable. Check the upstream scaling defaults against your motor and firmware.

## Documentation

- [Installation](docs/INSTALLATION.md)
- [A7 API](docs/zh/src/reference/a7/README.md)
- [A7lite API](docs/zh/src/reference/a7lite/README.md)
- [P7 API](docs/zh/src/reference/p7/README.md)
- [H75 API](docs/zh/src/reference/h75/README.md)
- [CAN](docs/zh/src/reference/can.md)
- [Feedback freshness and lightweight state reads](docs/FEEDBACK.md)
- [ROS2](docs/ROS2.md)
- [Migration from the legacy SDK](docs/MIGRATION.md)
- [Changelog](CHANGELOG.md)

See [Development checks](DEVELOPMENT.md) for project-specific development and testing.

## Contributing and license

English and Chinese contributions are welcome. Follow the
[Linkerbot contribution guide](https://github.com/linker-bot/.github/blob/main/CONTRIBUTING.md).
Report vulnerabilities privately using the
[organization security policy](https://github.com/linker-bot/.github/blob/main/SECURITY.md).

Licensed under the [MIT License](LICENSE).

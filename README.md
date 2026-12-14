# FR3-STACK

A simple, ROS-free tool for controlling the Franka Research 3 from Python.
You write a Python script on your workstation; a small real-time daemon on the
robot's NUC runs the controller at 1 kHz.

[Documentation](https://robot-dexterity-lab.github.io/fr3_stack/) ·
[Quickstart](https://robot-dexterity-lab.github.io/fr3_stack/quickstart.html) ·
[v0.1.0 preview](https://github.com/Robot-Dexterity-Lab/fr3_stack/releases/tag/v0.1.0)

## What you get

- Ready-to-use controllers: Cartesian impedance, joint impedance, admittance,
  and hybrid force/position.
- A small Python API: `Robot` for direct commands, `Arm` for pose operations,
  and `RobotAgent` for policy loops (`reset / observe / step`).
- Bota F/T sensor support and calibration tools.

## Quick start

Clone the repository on both the NUC and the workstation:

```bash
git clone https://github.com/Robot-Dexterity-Lab/fr3_stack.git
cd fr3_stack
```

**On the NUC**, finish the real-time kernel, network, and robot setup in the
[installation guide](https://robot-dexterity-lab.github.io/fr3_stack/quickstart.html),
then build and start the daemon from the repository root. `up cart` enables
Cartesian impedance at the robot's current pose.

```bash
./fr3-stack build
FR3_ROBOT_IP=192.168.1.11 ./fr3-stack up cart
./fr3-stack down    # stop the daemon
```

**On the workstation**, install the client (Python 3.10 or newer):

```bash
python3 -m pip install -e .
```

Connect to the **NUC's address**, not the robot's. This example only reads state:

```python
from fr3_stack import Robot

with Robot("192.168.1.8") as robot:
    state = robot.wait_for_state(timeout=5.0)
    print(state.pos)        # meters, robot base frame
    print(state.quat_xyzw)  # x, y, z, w
```

Closing the Python client does not stop the daemon or clear its last command.

## Learn more

| I want to... | Read |
| --- | --- |
| Send targets to one arm | [Single-arm control](https://robot-dexterity-lab.github.io/fr3_stack/single-arm.html) |
| Choose a controller, gains, or force conventions | [Controllers](https://robot-dexterity-lab.github.io/fr3_stack/controllers.html) |
| Fix a connection or launch problem | [Troubleshooting](docs/troubleshooting.md) |
| Run Docker commands directly | [Container instructions](containers/README.md) |
| Update the workstation and NUC together | [Synchronization](sync.md) |
| Contribute or understand the code | [AGENTS.md](AGENTS.md), [development guide](https://robot-dexterity-lab.github.io/fr3_stack/development.html) |

Dual-arm coordination is available but experimental; see the
[dual-arm guide](https://robot-dexterity-lab.github.io/fr3_stack/dual-arm.html).

## Utils

Optional helpers: [recording](docs/recording.md) ·
[VR teleoperation](docs/vr-teleop.md) ·
[joint-space identification](docs/joint-sysid.md)

## Status

`v0.1.0` is the first public preview; APIs may change. Changes since then are
in [CHANGELOG.md](CHANGELOG.md). Python tests (`python3 -m pip install -e '.[dev]'`,
then `python3 -m pytest`) use fake daemons and are not real-robot evaluation.
Dual-arm coordination has not been evaluated on real robots, and paired dispatch
does not synchronize execution on the NUCs.

## Citation

If you use fr3-stack in your research, please cite it:

```bibtex
@software{li_fr3stack_2026,
  author  = {Li, Jinzhou and Cheng, Xianyi},
  title   = {fr3-stack: A low-latency, ROS-free control suite for the Franka Research 3},
  year    = {2026},
  version = {0.1.0},
  url     = {https://github.com/Robot-Dexterity-Lab/fr3_stack}
}
```

Machine-readable metadata is in [CITATION.cff](CITATION.cff); GitHub renders it
as *Cite this repository* in the sidebar. Keep the two in step when the version
or the author list changes.

## License

[MIT](LICENSE)

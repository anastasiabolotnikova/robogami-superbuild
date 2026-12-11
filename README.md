robogami-superbuild
===================

An [mc-rtc-superbuild](https://github.com/mc-rtc/mc-rtc-superbuild) extension that clones, builds, installs and updates
the Robogami projects together with mc_rtc:

| Project | What | Cloned to (in the superbuild's source folder) |
| --- | --- | --- |
| [robogami_description](https://github.com/anastasiabolotnikova/robogami_description) | Robogami module URDFs | `catkin_data_ws/src/` |
| [person_description](https://github.com/anastasiabolotnikova/person_description) | human models (`male`, `male_torso_arms`, `male_torso`) | `catkin_data_ws/src/` |
| [mc_robogami](https://github.com/anastasiabolotnikova/mc_robogami) | robot module, arm workspaces, `find_package(mc_robogami)` | `robot_modules/` |
| [robogami_controller](https://github.com/anastasiabolotnikova/robogami_controller) | one module | `controllers/` |
| [multi_module_robogami_controller](https://github.com/anastasiabolotnikova/multi_module_robogami_controller) | several modules (as `mm_robogami_controller`) | `controllers/` |
| [pbvs_robogami_controller](https://github.com/anastasiabolotnikova/pbvs_robogami_controller) | torso-tilt compensation (Vicon) | `controllers/` |
| [trajectory_robogami_controller](https://github.com/anastasiabolotnikova/trajectory_robogami_controller) | end-effector trajectories (stirring) | `controllers/` |
| [workspace_robogami_controller](https://github.com/anastasiabolotnikova/workspace_robogami_controller) | checks mc_robogami's workspaces in mc_rtc | `controllers/` |
| [handover_robogami_controller](https://github.com/anastasiabolotnikova/handover_robogami_controller) | arm on the shin hands a ball to the person | `controllers/` |

The robot module and controllers install into the superbuild's install folder, next to mc_rtc, the descriptions into
its catkin/colcon data workspace (`catkin_data_ws/install`): no `sudo`.

## Install

Linux (Ubuntu) with ROS 2, as mc-rtc-superbuild's own instructions:

```bash
git clone https://github.com/mc-rtc/mc-rtc-superbuild
./mc-rtc-superbuild/utils/bootstrap-linux.sh        # CMake, git, a Python venv in ~/.mc-rtc-venv
git clone https://github.com/anastasiabolotnikova/robogami-superbuild mc-rtc-superbuild/extensions/robogami
cd mc-rtc-superbuild
source ~/.mc-rtc-venv/bin/activate                  # before every cmake call
cmake --preset relwithdebinfo                       # asks for sudo to install system packages
cmake --build --preset relwithdebinfo               # mc_rtc, then the Robogami projects
```

With the default preset the sources are in `../workspace/devel`, the install in `../workspace/install`. Then source
`../workspace/build/superbuild/setup_mc_rtc.sh` (or add it to your shell's startup file) to use them.

## Update

From `../workspace/build/superbuild`:

```bash
cmake --build . --target update                          # pull every project (mc_rtc included)
cmake --build . --target update-handover_robogami_controller   # one project (and what it depends on)
cmake --build . --target self-update                     # mc-rtc-superbuild and this extension
cmake --build .                                          # rebuild what changed
```

Projects with uncommitted changes are skipped by `update`. The superbuild rebuilds a project, and the
projects that depend on it, when its sources change.

## Run

Set the main robot and the controller in `~/.config/mc_rtc/mc_rtc.yaml`, e.g. for the handover:

```yaml
MainRobot: [env, <person_description share path>, male]  # $(ros2 pkg prefix person_description)/share/person_description
Enabled: HandoverRobogamiController
```

then `mc_rtc_ticker` (see each controller's README for its robot and options).

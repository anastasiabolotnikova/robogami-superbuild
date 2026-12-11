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
The Python packages of the analysis scripts (numpy, scipy, matplotlib, yaml) are installed with apt if missing.

## Install

On Ubuntu 22.04, 24.04 or 26.04 nothing needs to be installed beforehand: the superbuild installs mc_rtc's system
packages, ROS 2 included (humble, jazzy, lyrical).

```bash
mkdir -p ~/mc_rtc && cd ~/mc_rtc
git clone https://github.com/mc-rtc/mc-rtc-superbuild
git clone https://github.com/anastasiabolotnikova/robogami-superbuild mc-rtc-superbuild/extensions/robogami-superbuild
./mc-rtc-superbuild/utils/bootstrap-linux.sh        # git, compilers, recent CMake, a Python venv in ~/.mc-rtc-venv
cd mc-rtc-superbuild
source ~/.mc-rtc-venv/bin/activate                  # before every cmake call
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
cmake --preset relwithdebinfo                       # asks for sudo to install system packages
cmake --build --preset relwithdebinfo               # mc_rtc, then the Robogami projects
echo 'source ~/mc_rtc/workspace/build/superbuild/setup_mc_rtc.sh' >> ~/.bashrc
```

The extension must be cloned into `extensions/robogami-superbuild`. With the default preset, `~/mc_rtc/workspace/`
holds the sources (`devel/`, Robogami in `devel/controllers`, `devel/robot_modules` and `devel/catkin_data_ws/src`),
the build folders (`build/`) and the install (`install/`, no `sudo` needed after configuring). The first build takes
an hour or more.

- Run `bootstrap-linux.sh` with no venv active, and activate `~/.mc-rtc-venv` before every `cmake` call: a project
  configured without it keeps the system Python, and its Python bindings later fail with
  `cimported module has no attribute ...`. To fix, remove the `Python3_` lines from its
  `build/projects/<project>/CMakeCache.txt`.
- On another distribution, install and source ROS 2 first, or use the `relwithdebinfo-noros` preset.
- If ROS 2 was installed from `/etc/apt/sources.list.d/ros2.sources`, configuring asks for `sudo` every time:
  `sudo touch /etc/apt/sources.list.d/ros-latest.list` stops it.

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
MainRobot: [env, /home/<user>/mc_rtc/workspace/devel/catkin_data_ws/install/share/person_description, male]
Enabled: HandoverRobogamiController
```

then `mc_rtc_ticker`, and `ros2 launch mc_rtc_ticker display.launch` for RViz (see each controller's README for its
robot and options).

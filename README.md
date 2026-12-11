robogami-superbuild
===================

An [mc-rtc-superbuild](https://github.com/mc-rtc/mc-rtc-superbuild) extension that installs and updates
the Robogami projects together with [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/):

## How to install

**Step 1**: If `mc_rtc` is already installed on your system, skip this step, otherwise run:

```bash
mkdir -p ~/mc_rtc && cd ~/mc_rtc
git clone https://github.com/mc-rtc/mc-rtc-superbuild
```

**Step 2**: Once you have `mc-rtc-superbuild`, clone `robogami-superbuild` into `extensions` folder:

```bash
git clone https://github.com/anastasiabolotnikova/robogami-superbuild mc-rtc-superbuild/extensions/robogami-superbuild
```

**Step 3**: Run the bootstrap script to install the dependencies:

```bash
./mc-rtc-superbuild/utils/bootstrap-linux.sh        # git, compilers, recent CMake, a Python venv in ~/.mc-rtc-venv
```

**Step 4**: Configure the build:

```bash
cd mc-rtc-superbuild
source ~/.mc-rtc-venv/bin/activate                  # before every cmake call
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
cmake --preset relwithdebinfo                       # asks for sudo to install system packages
```

**Step 5**: Build and install the projects (this step will take some time, just let it run):

```bash
cmake --build --preset relwithdebinfo               # mc_rtc, then the Robogami projects
```

**Step 6**: Add the `setup_mc_rtc.sh` to your `~/.bashrc` 

```bash
echo 'source ~/mc_rtc/workspace/build/superbuild/setup_mc_rtc.sh' >> ~/.bashrc
```

**Step 7**: In case of installation errors, please report an Issue. Otherwise, enjoy the installed projects!

## How to update the installed mc_rtc and Robogami projects

From `../workspace/build/superbuild`:

```bash
cmake --build . --target update                          # pull every project (mc_rtc included)
cmake --build . --target update-handover_robogami_controller   # one project (and what it depends on)
cmake --build . --target self-update                     # mc-rtc-superbuild and this extension
cmake --build .                                          # rebuild what changed
```

## List of installed project for working with Robogami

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

## How to run a conroller

Set the main robot and the controller in `~/.config/mc_rtc/mc_rtc.yaml`, e.g. for the handover:

```yaml
MainRobot: [env, /home/<user>/mc_rtc/workspace/devel/catkin_data_ws/install/share/person_description, male]
Enabled: HandoverRobogamiController
```

then, for starting the controller, in one terminal run:

```bash
mc_rtc_ticker
```

and, for displaying the robot's state in RViz, in another terminal run:
```bash
ros2 launch mc_rtc_ticker display.launch
``` 
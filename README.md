robogami-superbuild
===================

[![Documentation](https://img.shields.io/badge/Documentation-1f6feb?style=for-the-badge)](https://anastasiabolotnikova.github.io/robogami-superbuild/)

An [mc-rtc-superbuild](https://github.com/mc-rtc/mc-rtc-superbuild) extension that installs and updates
the Robogami projects together with [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/)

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

**Step 6**: Add the Python venv and `setup_mc_rtc.sh` to your `~/.bashrc`

```bash
echo 'source ~/.mc-rtc-venv/bin/activate' >> ~/.bashrc    # activate Python virtual environment in every shell
echo 'source ~/mc_rtc/workspace/build/superbuild/setup_mc_rtc.sh' >> ~/.bashrc
```

**Step 7**: In case of installation errors, please report an Issue. Otherwise, enjoy the installed projects!

## How to update the installed Robogami projects

**Step 1**: Pull this extension and re-configure:

```bash
cd ~/mc_rtc/mc-rtc-superbuild
source ~/.mc-rtc-venv/bin/activate
git -C extensions/robogami-superbuild pull
cmake --preset relwithdebinfo
```

**Step 2**: Pull the Robogami projects (a project with local changes is skipped with a `[SKIP]` message):

```bash
cmake --build --preset relwithdebinfo --target update-robogami
```

**Step 3**: Build and install what changed:

```bash
cmake --build --preset relwithdebinfo
```

### Optional: how to update only some specific projects

```bash
cmake --build --preset relwithdebinfo --target update-mc_person update-handover_robogami_controller   # pull
cmake --build --preset relwithdebinfo --target mc_person handover_robogami_controller                 # build and install
```

### Optional: how to update mc_rtc and all of its related projects too

```bash
cmake --build --preset relwithdebinfo --target self-update   # pull mc-rtc-superbuild and this extension
cmake --build --preset relwithdebinfo --target update        # pull every project, mc_rtc included
cmake --build --preset relwithdebinfo                        # build and install what changed
```

## List of installed projects for working with Robogami

| Project | What | Cloned to (in the superbuild's source folder) |
| --- | --- | --- |
| [robogami_description](https://github.com/anastasiabolotnikova/robogami_description) | Robogami module URDFs | `catkin_data_ws/src/` |
| [person_description](https://github.com/anastasiabolotnikova/person_description) | human models (`male`, `female`, 5th/50th/95th percentile `female_p5` ... `male_p95`; each also `_torso`, `_torso_arms`) | `catkin_data_ws/src/` |
| [mc_robogami](https://github.com/anastasiabolotnikova/mc_robogami) | robot module, arm workspaces and shapes fitted to them, `find_package(mc_robogami)` | `robot_modules/` |
| [mc_person](https://github.com/anastasiabolotnikova/mc_person) | robot module for person_description (`person_male`, `person_female_torso`, ...) | `robot_modules/` |
| [robogami_controller](https://github.com/anastasiabolotnikova/robogami_controller) | one module | `controllers/` |
| [multi_module_robogami_controller](https://github.com/anastasiabolotnikova/multi_module_robogami_controller) | several modules (as `mm_robogami_controller`) | `controllers/` |
| [pbvs_robogami_controller](https://github.com/anastasiabolotnikova/pbvs_robogami_controller) | torso-tilt compensation (Vicon) | `controllers/` |
| [trajectory_robogami_controller](https://github.com/anastasiabolotnikova/trajectory_robogami_controller) | end-effector trajectories (stirring) | `controllers/` |
| [workspace_robogami_controller](https://github.com/anastasiabolotnikova/workspace_robogami_controller) | checks mc_robogami's workspaces in mc_rtc | `controllers/` |
| [handover_robogami_controller](https://github.com/anastasiabolotnikova/handover_robogami_controller) | arm on the shin hands a ball to the person | `controllers/` |

## How to run a controller

**Step 1**: Set the main robot and the controller in `~/.config/mc_rtc/mc_rtc.yaml`:

```bash
mkdir -p ~/.config/mc_rtc
[ -e ~/.config/mc_rtc/mc_rtc.yaml ] && echo "mc_rtc.yaml exists: edit it instead" || cat > ~/.config/mc_rtc/mc_rtc.yaml <<EOF
MainRobot: person_male_fixed
Enabled: HandoverRobogamiController
EOF
```

**Step 2**: Start the controller in one terminal by running:

```bash
mc_rtc_ticker
```
**Step 3**: In another terminal, start RViz for controller state visualization:
```bash
ros2 launch mc_rtc_ticker display.launch
``` 
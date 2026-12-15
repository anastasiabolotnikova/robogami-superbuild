# How to control a single Robogami module

Suppose you want to see how one Robogami module moves when you turn its three motors, `l1`, `l2` and `l3`. In this
tutorial we'll go over how to run `RobogamiController`, a controller for a single big module, step through its
states, move the motors one by one from the GUI, and change the postures it goes to.

A module has three legs. Each leg is driven by one motor at its base (`l1`, `l2`, `l3`, from 0 to 1.4 rad); all the
other joints of the legs and of the top plate are passive: they follow, because each leg's chain is closed. The
controller keeps these chains closed with contacts and keeps every joint within its limits.

**Step 1**: First, tell mc_rtc to use the big module and its controller in `~/.config/mc_rtc/mc_rtc.yaml`:

```yaml
MainRobot: robogami_big
Enabled: RobogamiController
```

**Step 2**: Then start the controller and RViz in two terminals:

```bash
mc_rtc_ticker                               # terminal 1
ros2 launch mc_rtc_ticker display.launch    # terminal 2
```

RViz shows the module standing on the ground, and the mc_rtc panel on its left shows the controller's GUI.

**Step 3**: Now let's go through the controller's states. They don't start on their own: in the panel's `FSM` tab,
click `Start next state` to go to the next one:

| State | What the module does |
|---|---|
| `DefaultPosture` | all three motors to 0.17 rad (10°): a low, compact pose |
| `StretchOut` | all three motors to 1.0 rad (57°): the top plate rises |
| `WorkspaceSweep` | visits a 5 × 5 × 5 grid of motor angles and writes the end-effector positions it reached to `/tmp/robogami_workspace.csv`; then goes back to `DefaultPosture` on its own |

You can also jump to any state with the `Force transition` form of the same tab.

![The module in three postures](../img/single_module_poses.png)
*The big module in `DefaultPosture`, in `StretchOut`, and with the tilted `StretchOut` of step 5.*

**Step 4**: Next, move the motors yourself. In `DefaultPosture` or `StretchOut`, open the `Tasks` tab, then
`FSM_posture_robogami_big` → `Target`. There is a slider for every joint: move the `l1`, `l2` and `l3` sliders, and
the module follows. Try `l1` alone to 1.2 rad: the top plate tilts.

Leave the sliders of the other joints alone: they are passive, and the closed chains decide where they go.

**Step 5**: Finally, you can change the postures the states go to without rebuilding the controller. mc_rtc reads
`~/.config/mc_rtc/controllers/RobogamiController.yaml` over the controller's installed configuration. For example, to
make `StretchOut` a tilted pose:

```bash
mkdir -p ~/.config/mc_rtc/controllers
nano ~/.config/mc_rtc/controllers/RobogamiController.yaml
```

```yaml
states:
  StretchOut:
    postureTask:
      target:
        l1: [1.2]
        l2: [0.3]
        l3: [0.3]
```

Restart `mc_rtc_ticker` and go to `StretchOut` again. All the settings of the controller are in its configuration
file, `etc/RobogamiController.in.yaml` in `~/mc_rtc/workspace/devel/controllers/robogami_controller`. When you're done,
delete your `RobogamiController.yaml` to go back to the defaults.

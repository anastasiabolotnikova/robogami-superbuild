# How to compute and visualize a Robogami workspace

Suppose you want to know where the tip of a Robogami arm can go before you build it: say, an arm of just a big and a
small module. In this tutorial we'll go over how to compute the arm's workspace, look at it as a picture and in 3D,
and check it in mc_rtc by driving the arm to points just inside and just outside of it.

The workspace of an arm is the set of positions its end-effector (the last module's `topCenter`) can reach, in the
frame of its first module's base. A position counts when some configuration reaches it with every leg chain closed,
every joint within its limits and every motor's static torque below 30 % of its stall torque. mc_robogami ships the
workspaces of a few arms (B, B-M, B-M-S, B-M-M-S, ...: B big, M medium, S small); the details are in
`workspace/README.md` of mc_robogami.

**Step 1**: First, add the new arm to the list of arms:

```bash
cd ~/mc_rtc/workspace/devel/robot_modules/mc_robogami
nano workspace/workspaces.yaml
```

At the end of `arms`, add:

```yaml
  B-S:     {modules: [big, small], samples: 400000, voxel: 0.005}
```

The name has to be the modules' initials, base to tip. `samples` is the number of random configurations to try, and
`voxel` the size of the workspace's cells: 5 mm.

**Step 2**: Next, compute it:

```bash
python3 workspace/scripts/robogami_workspace.py build --arms B-S
```

It takes about 20 s and prints the volume: 3286 cm³ (3.3 L). It writes `B-S.ws` (for C++), `B-S.npz` (for Python),
`B-S.json` (a summary) and a picture, `B-S.png`, to `workspace/data`.

**Step 3**: Let's look at the picture, `workspace/data/B-S.png`. There is one column per case, the gravity direction
in the arm's base frame (`x_up` is the arm worn on an upright chest, `z_up` the arm standing on its base). For two
modules all four are the same: no motor gets close to the torque limit.

![Workspace of the B-S arm](../img/workspace_B-S.png)

You can also ask whether a point is in it (in m, in the arm's base frame):

```bash
python3 workspace/scripts/robogami_workspace.py query --arm B-S --case x_up --position 0.0 0.0 0.15
```

```text
B-S, x_up: REACHABLE; distance to boundary -47.2 mm (negative: inside)
```

**Step 4**: For an interactive 3D view, fit simple shapes to the workspace and write a standalone web page:

```bash
python3 workspace/scripts/fit_shapes.py --arms B-S --html
xdg-open workspace/results/B-S_geometric_shapes.html
```

It takes about a minute. In the page you can turn the workspace around, show or hide each fitted shape and cut a
section through it. The fits are also added to `workspace/data/workspace_shapes.json`, which is installed with the
workspaces: controllers can show a fitted shape next to the workspace in their GUI, as `HandoverRobogamiController`
does.

![Interactive 3D view of the workspace and its fitted shapes](../img/workspace_shapes_view.png)
*The B-S workspace (grey) with one of the fitted shapes (green).*

**Step 5**: Then install the new workspace and its shapes, so that controllers can find them:

```bash
ninja -C ~/mc_rtc/workspace/build/projects/mc_robogami install
```

**Step 6**: Now let's check the workspace in mc_rtc. `workspace_robogami_controller` puts the arm on a person's chest
and drives its end-effector to a list of targets. First make 15 targets just inside the workspace and 15 just
outside:

```bash
python3 scripts/check_targets.py targets --arm B-S --case x_up
```

This writes `results/B-S_x_up_targets.csv`. Then tell the controller to use the B-S arm and these targets, in
`~/.config/mc_rtc/controllers/WorkspaceRobogamiController.yaml` (read over the controller's own configuration):

```yaml
modules: [big, small]
states:
  CheckTargets:
    targetsFile: /home/<you>/mc_rtc/workspace/devel/controllers/workspace_robogami_controller/results/B-S_x_up_targets.csv
```

and set the person and the controller in `~/.config/mc_rtc/mc_rtc.yaml`:

```yaml
MainRobot: person_male_torso
Enabled: WorkspaceRobogamiController
```

YAML doesn't expand `~`: write your home folder in full.

**Step 7**: Start the controller and RViz in two terminals:

```bash
mc_rtc_ticker                               # terminal 1
ros2 launch mc_rtc_ticker display.launch    # terminal 2
```

The workspace appears as a transparent blue shape around the arm (`Workspace` in the mc_rtc panel), and the arm visits
the targets one by one, printing how close it got to each.

![The B-S arm on the chest with its workspace](../img/workspace_on_user.png){ width="400" }

*The B-S arm on the chest, reaching a target, and the boundary of its workspace (blue).*

 With the torque limits on, the controller runs slower than
real time: after about two minutes it prints `Workspace check done`.
Stop the controller and compare with the model:

```bash
python3 scripts/check_targets.py compare --results results/B-S_x_up_targets_results.csv
```

```text
kind       n  reached   error mm (median, max)  max torque/stall
inside    15       15          0.2        0.2              0.05
outside   15        0         12.7       16.0              0.05
```

The arm reaches every target inside the workspace and none outside: the computed workspace is the one mc_rtc gets.

When you're done, delete `WorkspaceRobogamiController.yaml` to go back to the controller's defaults.

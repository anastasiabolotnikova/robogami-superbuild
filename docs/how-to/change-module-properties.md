# How to change Robogami module properties

Suppose you want to try a Robogami module with a different shape, for example with longer legs, so that the module
stands taller. In this tutorial we'll go over how to change a module's dimensions, regenerate its
description, and look at the result in RViz and in mc_rtc.

Each module size (small, medium, big) is generated from its own config file in `robogami_description/etc`. All the
dimensions in these files are explained in
[doc/robogami_dimensions.png](https://github.com/anastasiabolotnikova/robogami_description/blob/main/doc/robogami_dimensions.png):

![Robogami dimensions](https://raw.githubusercontent.com/anastasiabolotnikova/robogami_description/main/doc/robogami_dimensions.png)

As an example, we'll make the big module's legs, `leg_length`, 1 cm longer.

**Step 1**: First, open the big module's config:

```bash
cd ~/mc_rtc/workspace/devel/catkin_data_ws/src/robogami_description
nano etc/robogami_config_big.yaml
```

Find `leg_length` and change it from 0.059 to 0.069:

```yaml
leg_length: 0.069 #m    # was 0.059
```

`leg_length` includes the leg's pointed tip, while `leg_side_length` (0.0385 m) is its parallel-sided part: we keep
that one, so the extra centimetre goes into the tip.

**Step 2**: Next, generate the module's description from the config. The script writes the big module's URDF, meshes
and collision shapes:

```bash
cd src
python3 generate_robot_description_detailed.py ../etc/robogami_config_big.yaml
```

It prints the angle of the leg tips it derived from the config: 51.2° now instead of 39.9°, so the tips get sharper.

**Step 3**: Then install the new description, so that RViz and mc_rtc can find it:

```bash
cd ~/mc_rtc/workspace/devel/catkin_data_ws
colcon build --merge-install --packages-select robogami_description
```

**Step 4**: Now let's look at the module in RViz:

```bash
ros2 launch robogami_description show_urdf.py variant:=B
```

RViz starts empty: set `Fixed Frame` to `base`, click `Add` → `RobotModel` and set its `Description Topic` to
`/robot_description`. You can move the joints with the sliders in the window that opens next to RViz.

![Big module before and after](../img/big_leg_length.png)
*Before and after, rendered from the two URDFs: the joints at the leg tips move outward, so with the motors at the same
angle the top plate is 11 mm higher.*

**Step 5**: mc_rtc uses the new module too: it reads the installed URDF, so there is nothing to rebuild. To see it,
set the big module and its controller in `~/.config/mc_rtc/mc_rtc.yaml`:

```yaml
MainRobot: robogami_big
Enabled: RobogamiController
```

and start the controller and RViz in two terminals:

```bash
mc_rtc_ticker                               # terminal 1
ros2 launch mc_rtc_ticker display.launch    # terminal 2
```

The precomputed arm workspaces in mc_robogami are for the original dimensions: if you need them for the new module,
see [How to compute a workspace](compute-workspace.md).

**Step 6**: When you're done, you can go back to the original module:

```bash
cd ~/mc_rtc/workspace/devel/catkin_data_ws/src/robogami_description
git restore etc/robogami_config_big.yaml urdf meshes convex
cd ../.. && colcon build --merge-install --packages-select robogami_description
```

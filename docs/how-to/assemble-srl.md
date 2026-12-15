# How to assemble an SRL of several modules and control its end-effector

Suppose you want to build a supernumerary robotic limb (SRL) by stacking Robogami modules, and move its tip around.
In this tutorial we'll go over how `MMRobogamiController` assembles a big, a medium and a small module into one arm,
and how to drive the arm's end-effector, on its own and from the GUI.

**Step 1**: First, let's look at how the arm is put together. Open the controller's configuration:

```bash
cd ~/mc_rtc/workspace/devel/controllers/mm_robogami_controller
nano etc/MMRobogamiController.in.yaml
```

Each module is a robot of its own, loaded from its robot module:

```yaml
robots:
  ground:
    module: env/ground
  robogami_big:
    module: robogami_big
  robogami_medium:
    module: robogami_medium
  robogami_small:
    module: robogami_small
```

Name each module robot after its module: mc_rtc looks up a robot's configuration by its module name, and stops if
no robot has that name. So an arm can use each module size at most once.

The modules are held together by contacts, under `contacts`:

- `robogami_big`'s `Base` on the ground,
- each module's `Top` plate under the next module's `Base`: this stacks them,
- inside each module, `Leg2`/`TopLeg2` and `Leg3`/`TopLeg3`: these close its leg chains.

The end-effector is the `topCenter` frame of the last module, `robogami_small`. A box hangs in the air above the arm, as
an obstacle.

![Three modules stacked into an arm, under a box](../img/srl_assembled.png){ width="360" }

*The assembled arm at start: big, medium and small module, base to tip, and the box.*

**Step 2**: Now set the main robot and the controller in `~/.config/mc_rtc/mc_rtc.yaml`:

```yaml
MainRobot: object/box
Enabled: MMRobogamiController
```

The box is the main robot of this controller; the modules and the ground are added by the controller itself.

**Step 3**: Then start the controller and RViz in two terminals:

```bash
mc_rtc_ticker                               # terminal 1
ros2 launch mc_rtc_ticker display.launch    # terminal 2
```

**Step 4**: Next, go through the states: click `Start next state` in the `FSM` tab of the mc_rtc panel.

| State | What the arm does |
|---|---|
| `DefaultPosture`, `StretchOut` | every module's motors to 0.17 rad, then 1.0 rad |
| `WaypointTour` | the end-effector visits a small square of waypoints on its own |
| `CircleTrajectory` | the end-effector traces a circle on its own |
| `BoxCollisionUnprotected` | you drive the end-effector (step 5): nothing stops it going through the box |
| `AvoidBoxCollision` | the same, with a distance constraint: the top module stays at least 1 cm away from the box |
| `EndEffectorControl` | you drive the end-effector freely |

The three last states never finish on their own, so `Start next state` doesn't leave them: pick the next state in the
`Force transition` form of the same tab instead.

**Step 5**: In the three last states you control the end-effector. Open the `Tasks` tab: the task
`transform_robogami_small_topCenter` shows a marker at the end-effector in RViz. Drag the marker's arrows, and the arm
follows, moving all three modules together. In the two box states only the position is controlled: the arm picks the
orientation. In `EndEffectorControl` the orientation is controlled too: turn the marker's rings to tilt the top plate.

Move it gently: if the target goes more than 0.5 m away, or the end-effector faster than 0.5 m/s, the state rejects the
target and holds the arm where it is (a `Target rejected` warning in terminal 1). In `AvoidBoxCollision`, try to push
the end-effector into the box: the top module stops 1 cm before it.

In [How to attach a Robogami SRL on a user](attach-srl-on-user.md) we'll use this controller as the base of a new one,
with the arm on a person's chest.

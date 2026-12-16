# How to run sample user SRL scenario controllers

Finally, let's see what a Robogami arm can do for the person wearing it. We'll run three sample scenarios, each a
controller of its own:

| Controller | Scenario |
|---|---|
| `PBVSRobogamiController` | an arm on the chest holds a cup level while the person sways |
| `TrajectoryRobogamiController` | an arm on the back stirs a pot |
| `HandoverRobogamiController` | an arm on the shin picks a ball up from the ground and hands it to the person |

All three use a person from `person_description` as the main robot, through its robot module mc_person:
`person_male_torso` (a torso that moves with the measured one) or `person_male_fixed` (a full body fixed in place).

Every scenario runs like the other controllers: set it in `~/.config/mc_rtc/mc_rtc.yaml`, then start the controller
and RViz in two terminals:

```bash
mc_rtc_ticker                               # terminal 1
ros2 launch mc_rtc_ticker display.launch    # terminal 2
```

## Holding a cup level

The arm, three modules on the chest, holds a cup. As the person tilts their torso, the controller tilts the
end-effector back, so that the cup stays level. On the real system, the torso and end-effector poses come from a
Vicon motion capture system; in simulation, a script plays a swaying torso instead.

![Arm on the chest holding a cup](../img/scenario_cup.png){ width="340" }

**Step 1**: First, set the torso and the controller in `~/.config/mc_rtc/mc_rtc.yaml`:

```yaml
MainRobot: person_male_torso
Enabled: PBVSRobogamiController
```

**Step 2**: Start the controller and RViz (terminals 1 and 2, above), then the simulated Vicon in a third terminal:

```bash
cd ~/mc_rtc/workspace/devel/controllers/pbvs_robogami_controller
python3 scripts/simulate_vicon_publisher.py    # terminal 3
```

**Step 3**: In the `FSM` tab of the mc_rtc panel, click `Start next state`: the arm stretches out. Click it again to
start `TorsoTiltPBVS`: the torso starts swaying and the arm keeps the cup level.

If the Vicon data stops for more than 0.5 s (stop the script with Ctrl+C to try it), the controller goes back to
`StretchOut` and holds the arm still. A few `Ignoring torso Vicon update` warnings at the peaks of the sway are
expected: the controller ignores tilts above 45°.

## Stirring a pot

The arm, two modules on the back, stirs a pot: its tip follows a circle or a figure-eight in a horizontal plane.

![Arm on the back stirring](../img/scenario_stirring.png){ width="240" }

*The arm on the back, and the circles its tip stirred (blue).*

**Step 1**: Set the torso and the controller in `~/.config/mc_rtc/mc_rtc.yaml`:

```yaml
MainRobot: person_male_torso
Enabled: TrajectoryRobogamiController
```

**Step 2**: Start the controller and RViz. This one runs on its own: the arm goes to its start posture, then stirs 5
circles and prints how accurately it followed them.

**Step 3**: Then try other patterns from the GUI, under `Stir` → `Control`: pick `circle` or `eight` in `Shape`,
change `Period [s]` or `Cycles`, and click `Start / restart`. `Return to center` stops the stirring.

**Step 4**: You can also change the arm. In `~/.config/mc_rtc/controllers/TrajectoryRobogamiController.yaml` (read
over the controller's own configuration), for example, three modules on the chest:

```yaml
numModules: 3
placement: chest
```

Restart `mc_rtc_ticker` to use it, and delete the file to go back to the defaults.

## Handing a ball over

A standing person wears the arm, three modules, on the outer side of their left shin. The arm picks a small ball up
from the ground and brings it close to the person's left hand. Then the person leans over, takes the ball and
straightens up.

![Handover: the arm lifts the ball, the person touches it](../img/scenario_handover.png)

**Step 1**: Set the person and the controller in `~/.config/mc_rtc/mc_rtc.yaml`. Here it's the whole body, `male`,
fixed at the hips (`_fixed`):

```yaml
MainRobot: person_male_fixed
Enabled: HandoverRobogamiController
```

**Step 2**: Start the controller and RViz. The scenario runs on its own, one state after another, in about 21 s:

| State | What happens |
|---|---|
| `AboveBall` | the end-effector goes 8 cm above the ball |
| `PickUp` | it goes down to the top of the ball and grasps it |
| `Lift` | it lifts the ball 15 cm |
| `Handover` | it brings the ball as close to the left palm as it can |
| `TouchBall` | the person leans left and forward and touches the ball with the left hand |
| `TakeBall` | the person takes the ball: it now moves with the left hand, the arm lets go |
| `StandUp` | the person straightens the waist and the head, holding the ball |

The person's head follows the ball until `StandUp`. In the `Handover` category of the mc_rtc panel you can show the arm's
workspace and each state's target.

# How to attach a Robogami SRL on a user

Suppose you want to see a Robogami arm worn by a person: mounted on their chest, with its end-effector moving in front
of them. In this tutorial we'll go over how to create a new controller, `UserSRLController`, from the multi-module
controller of [How to assemble an SRL](assemble-srl.md), put its arm on a person's torso, and control the arm's
end-effector.

The person is `male_torso` from `person_description`: a torso with a `Front` surface on its chest, where the arm's
first module will sit.

**Step 1**: First, make a copy of `mm_robogami_controller` under a new name. `git archive` copies only the files of the
repository, not its build folder or git history:

```bash
cd ~/mc_rtc/workspace/devel/controllers
git -C mm_robogami_controller archive --prefix=user_srl_controller/ HEAD | tar -x
cd user_srl_controller
```

**Step 2**: Then rename the controller: replace `MMRobogamiController` with `UserSRLController` in the files and in the
file names:

```bash
grep -rl MMRobogamiController . | xargs sed -i 's/MMRobogamiController/UserSRLController/g'
for f in $(find . -name '*MMRobogamiController*'); do mv "$f" "${f//MMRobogamiController/UserSRLController}"; done
```

**Step 3**: Next, move the arm from the ground to the person. Open the configuration:

```bash
nano etc/UserSRLController.in.yaml
```

and make these changes:

- Delete the main robot block: the person will be the main robot, set in `mc_rtc.yaml` (step 6).

    ```yaml
    MainRobot:
      name: box
    ```

- Under `robots`, delete the ground:

    ```yaml
      ground:
        module: env/ground
    ```

- Under `contacts`, put the first module on the chest instead of the ground. Replace

    ```yaml
    - r1: robogami_big
      r2: ground
      r1Surface: Base
      r2Surface: AllGround
    ```

    with

    ```yaml
    - r1: robogami_big
      r2: male_torso
      r1Surface: Base
      r2Surface: Front
    ```

- There is no box any more: delete the ground-box contact at the end of `contacts`

    ```yaml
    - r1: ground
      r2: box
      r1Surface: AllGround
      r2Surface: Bottom
    ```

    and, under `states`, the `BoxCollisionUnprotected` and `AvoidBoxCollision` states.

- At the end, under `transitions`, go from `CircleTrajectory` straight to `EndEffectorControl`. Replace

    ```yaml
    - [CircleTrajectory, OK, BoxCollisionUnprotected, Strict]
    - [BoxCollisionUnprotected, OK, AvoidBoxCollision, Strict]
    - [AvoidBoxCollision, OK, EndEffectorControl, Strict]
    ```

    with

    ```yaml
    - [CircleTrajectory, OK, EndEffectorControl, Strict]
    ```

**Step 4**: The contacts hold the modules together, but the controller also has to place them there when it starts.
That's done in `reset()` in the source:

```bash
nano src/UserSRLController.cpp
```

In `UserSRLController::reset`, replace everything from `// Position each module's Base surface...` to the line that
places the box, `robots().robot("box").posW(...);`, with:

```cpp
  // Place the Base surface of robot "top" on the given surface of robot "bottom"
  auto placeOn = [this](const std::string & bottom, const std::string & surface, const std::string & top)
  {
    auto & bottomRobot = robots().robot(bottom);
    auto & topRobot = robots().robot(top);
    sva::PTransformd X_0_s1 = bottomRobot.surface(surface).X_0_s(bottomRobot);
    sva::PTransformd X_s2_b = topRobot.surface("Base").X_b_s().inv();
    sva::PTransformd X_b_r2 = topRobot.X_b1_b2(topRobot.surface("Base").bodyName(), "base");
    topRobot.posW(X_b_r2 * X_s2_b * X_0_s1);
  };
  placeOn("male_torso", "Front", "robogami_big"); // the user's chest
  placeOn("robogami_big", "Top", "robogami_medium");
  placeOn("robogami_medium", "Top", "robogami_small");
  const auto mods = modules(); // used below, for the posture weights
```

The torso is named here, not taken from `robot()`: for mc_rtc, `robot()` is the first robot that can move, and the
torso is fixed in place (step 6), so `robot()` would be `robogami_big`.

**Step 5**: Now build the controller and install it next to the others:

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
ninja -C build install
```

**Step 6**: Set the person as the main robot and enable the new controller in `~/.config/mc_rtc/mc_rtc.yaml`.
`person_male_torso_fixed` is mc_person's torso, fixed in place:

```yaml
MainRobot: person_male_torso_fixed
Enabled: UserSRLController
```

**Step 7**: Finally, start the controller and RViz in two terminals:

```bash
mc_rtc_ticker                               # terminal 1
ros2 launch mc_rtc_ticker display.launch    # terminal 2
```

The arm now sticks out of the person's chest:

![The arm mounted on the chest of the torso](../img/srl_on_user.png){ width="360" }

Click `Start next state` in the `FSM` tab to go through `DefaultPosture`,
`StretchOut`, `WaypointTour` and `CircleTrajectory`, or jump straight to `EndEffectorControl` with `Force transition`.
In `EndEffectorControl`, drag the marker of the `transform_robogami_small_topCenter` task (`Tasks` tab) to move the
end-effector in front of the person.

From here the controller is yours: add states for your own task in `etc/UserSRLController.in.yaml` and
`src/states`, and rebuild with `ninja -C build install`. `pbvs_robogami_controller` and
`trajectory_robogami_controller` are worn the same way: see [How to run sample user SRL scenario
controllers](run-scenario-controllers.md).

---
hide:
  - toc
---

# Robogami model, design and control { .bold }

![Robogami modules assembled into an SRL, worn on the chest, back and leg](img/robogami_story_v_female.gif)

In this documentation, you will learn how to model, design and control Robogami modules in
[mc_rtc](https://jrl-umi3218.github.io/mc_rtc/).

Each tutorial will walk you through one task related to Robogami model, design, or control, step by step.

mc_rtc environment with Robogami support can be set up by following the installation steps of
[robogami-superbuild](https://github.com/anastasiabolotnikova/robogami-superbuild#how-to-install).


## How to... { .bold }

- [Change Robogami module properties, like leg link length](how-to/change-module-properties.md)

    [![A big module with shorter and longer legs](img/card_change_module.png){ .howto }](how-to/change-module-properties.md)

- [Control a single Robogami module and visualize it](how-to/control-single-module.md)

    [![A module in three postures](img/card_single_module.png){ .howto }](how-to/control-single-module.md)

- [Connect multiple modules and control end-effector](how-to/assemble-srl.md)

    [![Three modules stacked into an arm, under a box](img/card_assemble_srl.png){ .howto }](how-to/assemble-srl.md)

- [Attach a multi-module Robogami SRL on a user](how-to/attach-srl-on-user.md)

    [![An arm on a person's chest](img/card_srl_on_user.png){ .howto }](how-to/attach-srl-on-user.md)

- [Compute and visualize a Robogami workspace](how-to/compute-workspace.md)

    [![An arm on the chest with the boundary of its workspace](img/card_workspace.png){ .howto }](how-to/compute-workspace.md)

- [Run sample user SRL scenario controllers](how-to/run-scenario-controllers.md)

    [![Holding a cup, stirring, handing a ball over](img/card_scenarios.png){ .howto }](how-to/run-scenario-controllers.md)


<!--
## Where is what

A Robogami module reaches mc_rtc in three layers. Each builds on the one before it:

```text
robogami_description  →  mc_robogami  →  robogami_controller (and the other controllers)
   what it looks like     how mc_rtc       what it does
                          loads it
```

**robogami_description**: the module's shape. A ROS package, in `devel/catkin_data_ws/src/robogami_description`.

- `etc/robogami_config_<size>.yaml`: the dimensions of each module size (small, medium, big), explained in
  `doc/robogami_dimensions.png`.
- `src/generate_robot_description_detailed.py` turns a config into the module's URDF (`urdf/`), meshes (`meshes/`)
  and collision shapes (`convex/`). The URDF also has the frames controllers use, e.g. `topCenter` and `endEffector`
  on the top plate.
- `rsdf/`: the contact surfaces, e.g. `Base` and `Top` to stack modules and `Leg2`/`TopLeg2`, `Leg3`/`TopLeg3` to close
  the legs.
- `show_urdf.py` shows a module in RViz, without mc_rtc.

Change it when you want a module of another shape: see [How to change module properties](how-to/change-module-properties.md).

**mc_robogami**: the robot module, which turns the description into robots mc_rtc can control: `robogami_big`,
`robogami_medium` and `robogami_small`. In `devel/robot_modules/mc_robogami`.

- Loads the installed URDF at start, so a regenerated description needs no rebuild here.
- Adds what the URDF can't say: the default stance computed from the URDF, joint limits for the closed leg chains,
  distance limits that keep the leg halves and the top plate from folding onto each other, and self-collisions.
- Ships helpers for controllers: named postures (`compact`, `mid-compact`, `middle`, `mid-stretched`, `stretched`),
  the precomputed workspaces of arms of several modules and simple shapes fitted to them (`workspace/`).

Change it when the limits or the stance should change, or to add an arm's workspace: see
[How to compute and visualize a workspace](how-to/compute-workspace.md).

**robogami_controller**: an mc_rtc controller for one module. In `devel/controllers/robogami_controller`.

- Holds the module on the ground, closes its legs with contacts and keeps it within mc_robogami's limits.
- Moves it between postures (states in `etc/RobogamiController.in.yaml`), and lets you move its motors from the GUI.

It is the simplest example to start from: see [How to control a single module](how-to/control-single-module.md). The
other controllers in `devel/controllers` use mc_robogami the same way with more modules: `mm_robogami_controller`
stacks them into an arm, and the scenario controllers (`pbvs_`, `trajectory_`, `handover_robogami_controller`) put the
arm on a person.

All paths are relative to `~/mc_rtc/workspace`.
-->
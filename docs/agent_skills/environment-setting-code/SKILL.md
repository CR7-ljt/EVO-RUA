---
name: environment-setting-code
description: Use a candidate entry from taskname_subtasks.json, its verified successful reference trajectory segment, and the official RoboDojo layout JSON to define reinforcement learning stages, sample boundary states, and prepare taskname_subname_RLSetting.json with taskname_subname_adapter.py.
---

# EnvironmentSettingCode

Use this skill in the Coding Agent that prepares RoboDojo training inputs.
Take one selected candidate from `taskname_subtasks.json` (produced by
[SubtaskRLDetection](../subtask-rl-detection/SKILL.md)), its referenced
successful trajectory segment (`success_reference.{trajectory_file, start_step,
end_step}`), the official RoboDojo layout JSON
(`native/Assets/Eval_Layout/RoboDojo/arx_x5/{seed}/{task}_{seed}.json`), and
the requested sample counts.

## Define the stages

- Map the subtask handoff directly into stage boundaries:
  - `entry_state` defines the entry condition of the first stage (`stages[0]`).
  - `done_state` defines the success condition of the final stage
    (`stages[-1]`).
  - `goal_description` guides splitting the referenced trajectory segment
    (`start_step` to `end_step`) into complete, ordered atomic actions; each
    action becomes a stage with a standalone success condition.
  - Preserve `action_primitive` and the official simulator `objects` names in
    the resulting setting so trained policies remain reusable across tasks.
- Define entry, success, and failure conditions using relative geometry,
  grasp, or contact relationships. Use explicit numeric thresholds only for
  stage acceptance and failure checks, and express them relative to the target
  object, gripper, or support surface (such as lift clearance or alignment
  tolerance) rather than copying absolute world coordinates, workspace bounds,
  or object-specific sizes from a single reference trajectory.
- Prefer sparse rewards. Award +1 once when the stage succeeds and −1 once
  when it explicitly fails. Give 0 on other steps. A dense reward can use
  reduction in a measured geometric error.

## Sample states in RoboDojo

Stratify the randomization of relevant object poses across the task's full
allowed ranges from the official layout JSON (never narrow sampling to one
reference run's coordinates). Record each layout under `environment.scenes`
with a `scene_id`. In `environment.sampling`, set `scene_count` to at least 20
distinct layouts, and under `per_scene_per_stage`, set `start_states` and
`terminal_states` to at least 50 valid points each for every layout and stage.

Run sampling in two passes:
1. First run a small `draft` smoke pass (for example, 2 scenes × 5 start and 5
   terminal states per stage) and validate `taskname_subname_adapter.py`
   (`restore`, `signals`, and `step`) end-to-end.
2. Once the adapter and boundary predicates pass without errors, scale up to
   the full `>= 20 × 50` sampling run before marking the setting `ready`.

Write and run a RoboDojo sampling script. For each layout and stage, sample
the start and terminal sets separately. Stratify the reachable task space by
end-effector position and orientation relative to the relevant objects.
Prioritize uncovered or sparse regions. Use the stage's position and angle
tolerances to set a minimum separation between poses. Record points with
valid contacts in `start_states` when they meet the entry condition, or in
`terminal_states` when they meet the success condition. Each sample stores
numeric robot joint angles and gripper opening, plus its `scene_id`.

For a sample used to reset to a stage boundary, set `reset_ref` to the path
of a lightweight state snapshot file (JSON or NPZ) relative to the setting
JSON directory. The snapshot records the relevant rigid-body 7D world poses,
both arms' joint angles, commanded and measured actual gripper openings, and
(when holding an object) the target object's pose relative to the active
grasp frame (`target_rel_to_ee`). To restore a mid-grasp boundary without
dropping suspended objects under gravity, initialize the gripper directly near
its measured holding opening (for example `actual_opening + 0.01`, never wide
open `1.0`), place the object at `target_rel_to_ee` with zero velocity, and
run a few closed-gripper settle steps until contact stabilizes. Keep sampling
and state restoration uniform across tasks—do not write dynamic-scene-specific
snapshot scripts (such as conveyor belt velocity or phase replay), because
reactive closed-loop local policies are expected to adapt to slow target
motion. Reuse a terminal sample as the next stage's start when it meets that
stage's entry condition in the same scene and its boundary state can be
restored. Check sample counts for each scene and stage; report any shortfall
and its main rejection reasons, and mark the setting `draft`.

## Prepare the training adapter

Write `taskname_subname_adapter.py` beside the setting and record its relative
path in `training.adapter`. Start from the verified reference template
[robodojo_grasp_adapter_template.py](assets/robodojo_grasp_adapter_template.py)
and implement `make_environment(setting)` following the
[RoboDojo training binding](../../benchmarks.md#robodojo-training) with
train–deploy consistent interfaces so trained weights can be invoked directly
by the online agent:

- **Observation space (anchor-relative, zero privileged simulator internals)**:
  Use the target object's 3D position `anchor_pos` as the local origin (read
  from `scene_manager.get_objects()` during training with small localization
  jitter to mirror online `locate` noise, and supplied online by `locate`).
  Assemble `[ee_pos - anchor_pos, ee_rpy, gripper_opening, joint_pos]` as a
  flat `float32` `Box` (the trainer rollout wrapper appends `stage_one_hot`).
- **Action space (single-arm relative EEF delta + gripper)**: Use a 7D
  `float32` `Box` `[dx, dy, dz, droll, dpitch, dyaw, gripper_target]` mapped
  through the underlying IK/cuRobo controller, matching EvoAB's `PoseCommand`
  contract.
- **RoboDojo runtime hygiene**: Resolve the simulator root via `native_root` or
  `ROBODOJO_NATIVE_ROOT` (never hardcode machine paths), clear task-level
  `end_flag` / `take_action_cnt` around subtask `take_action()` steps so
  full-task termination rules do not silently halt subtask rollouts on custom
  layouts, keep `MetaControl` / articulation raw gripper joint meters separate
  from `take_action()` normalized `[0, 1]` fractions, and flush `env.render()`
  before capturing verification RGB frames after teleportation.
- Implement `restore(scene, sample, snapshot, seed)`, `step(action)`,
  `signals(stage)`, and `close()`, and verify every start and terminal sample
  with the same predicates the trainer will use.

## Write the setting

Save the setting as `taskname_subname_RLSetting.json`.
The [RLSetting template](assets/stack_bowls_place_bowl_RLSetting.json) shows
the output structure with synthetic data marked `draft`. Its `reset_ref` and
`training.adapter` values are `null`. Use a JSON parser to inspect its
metadata and a few sample points.

- `task`, `subtask`, `action_primitive`, and `status` identify the task,
  reusable motor skill category, and readiness.
- `environment` holds the RoboDojo scene, sampling counts, and object layouts.
- Top-level `state_format` defines joint order, gripper scale, pose
  components, coordinate frames, and units.
- `stages` lists actions in execution order. Each stage includes `stage_name`,
  `entry_condition`, `success_condition`, `failure_condition`, explicit
  `start_states` and `terminal_states` arrays, and a short `reward_rule`.
- `training.rounds` lists each round's `start_stage` and `end_stage`. Start
  from the final stage. Each round starts one stage earlier and trains
  through the same final success condition. `training.adapter` names the
  relative path to `taskname_subname_adapter.py`.

Read the JSON back and check counts, scene IDs, sample values, pose coverage,
boundary conditions, and adjacent-stage handoffs. Mark the setting `ready`
only after validating the full `>= 20 × 50` dataset with the adapter. Mark
illustrative sample data `synthetic_example` and its setting `draft`.

---
name: subtask-rl-detection
description: Use a verified full-episode successful RoboDojo demonstration and failed runs of the same task scene to identify slow or failure-prone local control subtasks worth training as reactive policies. Produce a structured taskname_subtasks.json handoff for EnvironmentSettingCode.
---

# SubtaskRLDetection

Read a verified full-episode successful demonstration (`task_success = true`)
and multiple failed `trajectory.jsonl` runs from the same RoboDojo task scene,
along with their referenced images. Include other successful runs when
available to compare segment durations.

Also read each run's `env.json` (or `preflight.json`) and the corresponding
official RoboDojo layout JSON
(`native/Assets/Eval_Layout/RoboDojo/arx_x5/{seed}/{task}_{seed}.json`) to
obtain `agent_revision`, `seed`, and the simulator's exact object identifiers
rather than model-invented aliases from `locate`.

## Identify candidate subtasks

1. Split the verified full-episode successful demonstration into coherent
   subtasks. Give each a clear entry state, local goal, and observable
   completion condition. Keep actions serving the same local goal together.
2. Apply the same entry and completion conditions to every run. Prefer
   comparing runs from the same `agent_revision`. Use timestamps and images to
   identify where failed runs stop or retry. Keep retries within their subtask.
   Compare elapsed times in successful runs to find the longest segments.
3. Filter out non-control failures and delays before scoring bottlenecks.
   Exclude failures, retries, and elapsed time caused by planner or IK
   rejections (`planning_rejected`, `ik_failed`), model/API errors, or runtime
   timeouts. Keep only physical interaction and local control bottlenecks (such
   as missed grasps, slips, misalignment, or contact/tracking retries).
4. Assess whether a local reactive policy could improve each slow or
   failure-prone subtask. Favor reusable local motor primitives (for example,
   `grasp_object`, `place_object`, `open_lid`) with a reproducible entry state,
   a measurable outcome, and evidence that closed-loop local actions can
   improve the result without scene-specific dynamic scripting.

## Write the subtask handoff

Save the selected candidates as a JSON array in `taskname_subtasks.json`,
ordered by priority. Each candidate includes these fields.

- `task_scene` and `subtask_name` identify the RoboDojo scene and subtask.
- `action_primitive` names the reusable local motor skill category (for
  example, `grasp_object`, `place_object`, `open_lid`).
- `objects` lists the relevant simulated object identifiers from the official
  RoboDojo layout JSON.
- `entry_state`, `done_state`, and `goal_description` separately specify the
  subtask's start state, observable completion state, and local goal using
  qualitative relative geometry, grasp, and contact relationships. Do not
  hardcode absolute world coordinates, single-run workspace bounds, or
  object-specific numeric thresholds here; keep numbers restricted to
  `evidence` and `success_reference`.
- `evidence` records quantitative metrics across the compared runs for
  prioritization: `runs_analyzed`, `failed_runs_stopped_here`,
  `success_retries`, `duration_share`, and `failure_modes` (physical
  interaction failure modes only, excluding planner/API errors).
- `success_reference` records `trajectory_file`, `start_step` and `end_step`
  (`native_step` indices as the primary physical anchors), and `start_frame`
  and `end_frame` (`observation_sampled` frame indices) for the same subtask in
  a verified full-episode successful reference.

Pass `taskname_subtasks.json` and the referenced successful trajectory segments
to [EnvironmentSettingCode](../environment-setting-code/SKILL.md).

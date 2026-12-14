<div align="center">

<h1>EVO-RUA</h1>

<b>Robot-Use Agent: One General-Purpose Reasoning Model Across Diverse Embodied Tasks</b>

[![Model: GPT-6.3-Astra](https://img.shields.io/badge/model-GPT--6.3--Astra%20%28gpt--6.3--astra%29-0A66C2)](docs/RoboDojo-40-Prompts.md)
[![Reasoning Effort: medium](https://img.shields.io/badge/reasoning__effort-medium-2EA043)](docs/architecture.md)
[![Prompts: RoboDojo 40 Tasks](https://img.shields.io/badge/prompts-RoboDojo%2040%20Tasks-8A2BE2)](docs/RoboDojo-40-Prompts.md)
[![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776AB)](pyproject.toml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue)](LICENSE)

</div>

**EVO-RUA** runs a single frozen general-purpose reasoning model — **`GPT-6.3-Astra` (`gpt-6.3-astra`)** configured at **`medium` reasoning effort** — inside a unified **System 2 / System 1 / System 0** embodied agent harness. Without task-specific fine-tuning or task-scripted control loops, one agent perceives through calibrated multi-camera RGB-D views, localizes 3D geometry, coordinates bimanual manipulation and tool use, tracks moving targets, and verifies physical outcomes in closed loop before declaring completion.

---

## RoboDojo Bimanual Showcase (`GPT-6.3-Astra` · `medium` Reasoning Effort)

Every replay below is generated end-to-end by the same agent configuration and evaluated by RoboDojo's official native task scorer (**`1.0 / 1.0`** on all ten tasks; the agent never sees the evaluator's verdict during an episode).

| Setting | Configuration |
|---|---|
| **System 2 Decision Model** | **`GPT-6.3-Astra`** (`--model gpt-6.3-astra`) |
| **Reasoning Effort** | **`medium`** (`--reasoning-effort medium`) |
| **Embodiment & Sensors** | Dual 6-DoF ARX-X5 arms (`25 Hz`), calibrated `head` + `left_wrist` + `right_wrist` RGB-D cameras |
| **System 1 Tool Set** | `locate` (calibrated pixel-depth 3D back-projection), `move`, `set_gripper`, `finish` |
| **Task Prompts & System Prompt** | Archived in [`docs/RoboDojo-40-Prompts.md`](docs/RoboDojo-40-Prompts.md) |

Select any animated preview to open the full synchronized three-camera MP4 replay (`head`, `left_wrist`, `right_wrist`):

<table>
<tr>
<td width="50%" valign="top"><a href="docs/media/pour_by_language.mp4"><img src="docs/media/pour_by_language.gif" width="100%" alt="Pour into the right bowls"></a><br><strong>1. Language-Conditioned Sequential Pouring</strong> (<code>pour_by_language</code>)<br>Match three bottles to their designated target bowls in order, tilt to pour, and verify transfer.</td>
<td width="50%" valign="top"><a href="docs/media/match_and_pick_from_conveyor.mp4"><img src="docs/media/match_and_pick_from_conveyor.gif" width="100%" alt="Catch the matching object"></a><br><strong>2. Dynamic Conveyor Memory &amp; Interception</strong> (<code>match_and_pick_from_conveyor</code>)<br>Observe and memorize the first moving object without grasping it, estimate belt motion, and intercept its later match.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/fill_pen_holder.mp4"><img src="docs/media/fill_pen_holder.gif" width="100%" alt="Fill the pen holder"></a><br><strong>3. Bimanual Stabilization &amp; Oriented Insertion</strong> (<code>fill_pen_holder</code>)<br>Stabilize the cup with one hand while inserting four pens tip-down or tail-down per visual cues with the other.</td>
<td width="50%" valign="top"><a href="docs/media/align_blocks.mp4"><img src="docs/media/align_blocks.gif" width="100%" alt="Line up three blocks"></a><br><strong>4. Non-Prehensile Tool Use</strong> (<code>align_blocks</code>)<br>Grasp a set square and push three scattered blocks into a flush row without ever lifting the blocks.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/plug_in_charger.mp4"><img src="docs/media/plug_in_charger.gif" width="100%" alt="Plug in a charger"></a><br><strong>5. Tight-Clearance Plug Insertion</strong> (<code>plug_in_charger</code>)<br>Align the charger prongs with the target socket on the power strip and seat the plug fully.</td>
<td width="50%" valign="top"><a href="docs/media/insert_tubes.mp4"><img src="docs/media/insert_tubes.gif" width="100%" alt="Rack three tubes"></a><br><strong>6. Precision Multi-Slot Tube Racking</strong> (<code>insert_tubes</code>)<br>Pick up three test tubes one by one, align vertically over the rack holes, and confirm upright seating.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/arrange_largest_number.mp4"><img src="docs/media/arrange_largest_number.gif" width="100%" alt="Make the largest number"></a><br><strong>7. Symbolic Reasoning &amp; Spatial Rearrangement</strong> (<code>arrange_largest_number</code>)<br>Read digit blocks, determine the largest possible multi-digit number, and place them in descending order with upright orientation.</td>
<td width="50%" valign="top"><a href="docs/media/classify_objects_by_language.mp4"><img src="docs/media/classify_objects_by_language.gif" width="100%" alt="Sort objects by category"></a><br><strong>8. Grounded Multi-Category Sorting</strong> (<code>classify_objects_by_language</code>)<br>Follow the episode's language mapping to sort cars, watches, and wooden toys into left, middle, and right baskets.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/stack_bowls.mp4"><img src="docs/media/stack_bowls.gif" width="100%" alt="Nest three bowls"></a><br><strong>9. Curved-Object Nesting</strong> (<code>stack_bowls</code>)<br>Center and lower three bowls into a stable upright stack resting flat on the tabletop.</td>
<td width="50%" valign="top"><a href="docs/media/pack_objects_into_box_random.mp4"><img src="docs/media/pack_objects_into_box_random.gif" width="100%" alt="Pack the box"></a><br><strong>10. Orientation-Constrained Box Packing</strong> (<code>pack_objects_into_box_random</code>)<br>Fit four randomized objects inside a container while satisfying each object's 3D facing constraint.</td>
</tr>
</table>

---

## Architecture: System 2 · System 1 · System 0

EVO-RUA separates high-level multimodal reasoning from composable spatial skills and deterministic hardware/simulation execution:

```mermaid
flowchart LR
    S2["<b>System 2 · Reasoning Loop</b><br/>GPT-6.3-Astra (gpt-6.3-astra)<br/>reasoning_effort = medium<br/>Intent / Result turn memory"]
    S1["<b>System 1 · Embodied Skills</b><br/>locate (pixel-depth 3D)<br/>move · set_gripper · body motion<br/>check_move_feasibility · finish"]
    S0["<b>System 0 · Robot Runtime</b><br/>HTTP v4 episode protocol<br/>stepwise IK / cuRobo 2.0 wholepath<br/>immutable RGB-D snapshots &amp; receipts"]

    S2 -- "batched tool calls" --> S1
    S1 -- "verified commands" --> S0
    S0 -- "synchronized cameras + robot_state" --> S2
```

- **System 2 — Closed-Loop Multimodal Reasoning (`evoab/agent/`)**
  - Driven by **`GPT-6.3-Astra` (`gpt-6.3-astra`)** at **`medium` reasoning effort**, balancing multi-step spatial planning, 3D coordinate frame composition, and responsive closed-loop execution.
  - Uses a prefix-cache-friendly sliding context window: an immutable static prefix (`system` + task prompt), an append-only `Turn history` of concise `Result` and `Intent` reflections (`<= 100 words` per turn), the latest tool-call receipts, and one trailing dynamic observation carrying fresh multi-camera RGB frames (`current_observation`), monotonic `robot_state` (`initial_pose` and `now_pose`), and accumulated `located_objects`.
- **System 1 — Composable Embodied Skills (`evoab/tools/`)**
  - **3D Grounding (`locate`)**: Back-projects 2D pixel queries through calibrated depth maps on frozen `snapshot_id` captures (supporting multi-target batches in one call) so the model never guesses 3D metric coordinates from RGB alone.
  - **Manipulation & Whole-Body Control**: Decoupled arm pose control (`move` in metres + XYZ `rpy_rad`), stationary gripper gap control (`set_gripper`), kinematic preflight (`check_move_feasibility`), mobile-base / torso actuation (`base_motion`, `torso_motion` where supported), and explicit completion (`finish`).
  - **Skill Evolution (`docs/agent_skills/`)**: Structured pipeline for mining recurring manipulation bottlenecks (`subtask-rl-detection`) and building anchor-relative RL training bindings (`environment-setting-code`).
- **System 0 — Uniform Robot & Simulation Runtime (`evoab/embody/`, `evoab/envs/protocol/`)**
  - Every benchmark container and physical/simulated robot speaks one **HTTP v4 episode protocol** with immutable state-versioned snapshots and idempotent action receipts (lost acknowledgements reconcile state rather than replaying physical motion).
  - Supports both `stepwise` Cartesian interpolation and GPU-accelerated **cuRobo 2.0 `wholepath`** collision-free trajectory generation.

---

## Supported Benchmarks & Robot Embodiments

| Target | Embodiment | Backend & Motion Planning |
|---|---|---|
| **RoboDojo** | Dual 6-DoF ARX-X5 | Isaac Sim HTTP v4 service; `stepwise` IK & GPU **cuRobo 2.0 `wholepath`** |
| **LIBERO · LIBERO-PRO** | 7-DoF Franka Panda | Managed Docker (MuJoCo); standard & robustness suites |
| **CALVIN** | 7-DoF Franka Panda | Managed Docker (PyBullet); language-conditioned manipulation |
| **OpenArm 2.0** (`openarm`) | Dual 7-DoF OpenArm | Dora hardware & Gazebo simulation; capsule self-collision & **cuRobo 2.0 `wholepath`** |
| **Galaxea R1 Lite** (`r1_lite`) | Dual 6-DoF R1 Lite | ROS 2 hardware & standalone MuJoCo; capsule self-collision & **cuRobo 2.0 `wholepath`** |
| **Zerith H1 Pro** (`zerith_h1`) | Wheeled chassis + 3-DoF torso + Dual 7-DoF arms | Standalone MuJoCo; `base_motion`, `torso_motion` & dynamic-world **cuRobo 2.0 `wholepath`** |

---

## Quickstart

### 1. Install

Requires Python 3.11+ (Linux with Docker + NVIDIA Container Toolkit for local benchmark containers; macOS or Linux for driving remote episode services):

```bash
git clone https://github.com/Ru-hulu/EVO-RUA.git && cd EVO-RUA
uv venv -p 3.11 && source .venv/bin/activate
uv pip install -e '.[agent]'
evoab doctor
```

### 2. Run with `GPT-6.3-Astra` (`medium` reasoning effort)

Connect any OpenAI-compatible endpoint providing `gpt-6.3-astra` and pass `--reasoning-effort medium`:

```bash
export OPENAI_API_KEY=...
export OPENAI_BASE_URL=https://your-openai-compatible-endpoint/v1

# Run against a prepared RoboDojo or robot episode service (--env-url)
evoab run --benchmark robodojo --task pour_by_language \
  --env-url http://127.0.0.1:18790 \
  --model gpt-6.3-astra \
  --reasoning-effort medium

# Or run a managed Docker benchmark (e.g. LIBERO / CALVIN)
evoab images pull libero
evoab run --benchmark libero \
  --task libero_spatial/pick_up_the_black_bowl_between_the_plate_and_the_ramekin_and_place_it_on_the_plate \
  --model gpt-6.3-astra \
  --reasoning-effort medium

# Or drive a standalone MuJoCo / hardware robot backend (e.g. Galaxea R1 Lite / Zerith H1 Pro)
evoab robots probe --robot r1_lite --backend mujoco --env-url http://127.0.0.1:18790
evoab run --robot r1_lite --backend mujoco --env-url http://127.0.0.1:18790 \
  --instruction "Pick up the red cube and place it into the tray." \
  --model gpt-6.3-astra \
  --reasoning-effort medium
```

Each run writes structured telemetry, camera snapshots, token/reasoning usage, and `trajectory.jsonl` under `${EVOAB_RUNS_ROOT:-~/evoab-runs}`.

---

## Documentation

- **[RoboDojo 40-Task Evaluation Prompts](docs/RoboDojo-40-Prompts.md)** — Exact task instructions, scoring criteria, shared robot system prompt, and evaluation adapter prefix across 40 RoboDojo tasks.
- **[User Guide](docs/guide.md)** — Installation, CLI options, connecting physical and simulated robots, and inspecting run artifacts.
- **[Architecture](docs/architecture.md)** — System 2 / 1 / 0 layer boundaries, context window design, HTTP v4 episode protocol, and cuRobo 2.0 integration.
- **[Benchmarks & RL Training](docs/benchmarks.md)** — Preparing simulation containers, custom benchmark manifests, and RoboDojo RL training bindings.
- **[License](LICENSE)** — MIT License (built upon [`Ru-hulu/EvoAB`](https://github.com/Ru-hulu/EvoAB/tree/stable)).

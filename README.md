<div align="center">

<h1>EVO-RUA</h1>

<b>Robot-Use Agent: One General-Purpose Reasoning Model Across Diverse Embodied Tasks</b>

[![Model: GPT-6.3-Astra](https://img.shields.io/badge/model-GPT--6.3--Astra%20%28gpt--6.3--astra%29-0A66C2)](docs/RoboDojo-40-Prompts.md)
[![Reasoning Effort: medium](https://img.shields.io/badge/reasoning__effort-medium-2EA043)](docs/architecture.md)
[![Results: result/ (40 Tasks · 81.1%)](https://img.shields.io/badge/results-result%2F%20%2840%20Tasks%20%C2%B7%2081.1%25%29-E05D44)](result/)
[![Prompts: RoboDojo 40 Tasks](https://img.shields.io/badge/prompts-RoboDojo%2040%20Tasks-8A2BE2)](docs/RoboDojo-40-Prompts.md)
[![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776AB)](pyproject.toml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue)](LICENSE)

</div>

**EVO-RUA** runs a single frozen general-purpose reasoning model — **`GPT-6.3-Astra` (`gpt-6.3-astra`)** configured at **`medium` reasoning effort** — inside a unified **System 2 / System 1 / System 0** embodied agent harness. Without task-specific fine-tuning or task-scripted control loops, one agent perceives through calibrated multi-camera RGB-D views, localizes 3D geometry, coordinates bimanual manipulation and tool use, tracks moving targets, and verifies physical outcomes in closed loop before declaring completion.

> [!IMPORTANT]
> **Full Experimental Results, Embedded Video Replays & Per-Turn Tool / Latency Logs ([`result/`](result/))**  
> All **40 RoboDojo evaluation episodes** driven by **`GPT-6.3-Astra` (`gpt-6.3-astra`, `reasoning_effort = medium`)** are published in the **[`result/`](result/)** directory (**`30 / 40` full `1.00` native score**, **`0.811` mean score**, `3,778` model turns, `4,417` robot tool calls):
> - **Every `result/<task>.html` report is 100% self-contained with an embedded playable three-camera MP4 video**, turn-by-turn model `Result` / `Intent` reflections, **every model call's invoked tools (`locate`, `move`, `set_gripper`, `finish`) with JSON arguments & execution receipts**, and **per-turn / cumulative model inference vs. tool execution timing charts**.
> - Download any `result/<task>.html` (or `git clone` this repository and open **[`result/index.html`](result/index.html)** locally in Chrome / Safari / Edge) to play the synchronized videos and inspect every tool call offline.

---

## RoboDojo Bimanual Showcase (`GPT-6.3-Astra` · `medium` Reasoning Effort)

Every replay below is generated end-to-end by the same agent configuration and evaluated by RoboDojo's official native task scorer (**`1.0 / 1.0`** on all ten showcase tasks; the agent never sees the evaluator's verdict during an episode).

| Setting | Configuration |
|---|---|
| **System 2 Decision Model** | **`GPT-6.3-Astra`** (`--model gpt-6.3-astra`) |
| **Reasoning Effort** | **`medium`** (`--reasoning-effort medium`, `100k` context window) |
| **Embodiment & Sensors** | Dual 6-DoF ARX-X5 arms (`25 Hz`), calibrated `head` + `left_wrist` + `right_wrist` RGB-D cameras |
| **System 1 Tool Set** | `locate` (calibrated pixel-depth 3D back-projection), `move`, `set_gripper`, `finish` |
| **Full Results & Prompts** | [`result/`](result/) (40 self-contained HTML reports with embedded video, tool calls & latency) · [`docs/RoboDojo-40-Prompts.md`](docs/RoboDojo-40-Prompts.md) |

Select any animated preview to open its full three-camera MP4 replay, or download its interactive report from [`result/`](result/):

<table>
<tr>
<td width="50%" valign="top"><a href="docs/media/pour_by_language.mp4"><img src="docs/media/pour_by_language.gif" width="100%" alt="Pour into the right bowls"></a><br><strong>1. Language-Conditioned Sequential Pouring</strong> (<code>pour_by_language</code> · <a href="result/pour_by_language.html">report</a>)<br>Match three bottles to their designated target bowls in order, tilt to pour, and verify transfer.</td>
<td width="50%" valign="top"><a href="docs/media/match_and_pick_from_conveyor.mp4"><img src="docs/media/match_and_pick_from_conveyor.gif" width="100%" alt="Catch the matching object"></a><br><strong>2. Dynamic Conveyor Memory &amp; Interception</strong> (<code>match_and_pick_from_conveyor</code> · <a href="result/match_and_pick_from_conveyor.html">report</a>)<br>Observe and memorize the first moving object without grasping it, estimate belt motion, and intercept its later match.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/fill_pen_holder.mp4"><img src="docs/media/fill_pen_holder.gif" width="100%" alt="Fill the pen holder"></a><br><strong>3. Bimanual Stabilization &amp; Oriented Insertion</strong> (<code>fill_pen_holder</code> · <a href="result/fill_pen_holder.html">report</a>)<br>Stabilize the cup with one hand while inserting four pens tip-down or tail-down per visual cues with the other.</td>
<td width="50%" valign="top"><a href="docs/media/align_blocks.mp4"><img src="docs/media/align_blocks.gif" width="100%" alt="Line up three blocks"></a><br><strong>4. Non-Prehensile Tool Use</strong> (<code>align_blocks</code> · <a href="result/align_blocks.html">report</a>)<br>Grasp a set square and push three scattered blocks into a flush row without ever lifting the blocks.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/plug_in_charger.mp4"><img src="docs/media/plug_in_charger.gif" width="100%" alt="Plug in a charger"></a><br><strong>5. Tight-Clearance Plug Insertion</strong> (<code>plug_in_charger</code> · <a href="result/plug_in_charger.html">report</a>)<br>Align the charger prongs with the target socket on the power strip and seat the plug fully.</td>
<td width="50%" valign="top"><a href="docs/media/insert_tubes.mp4"><img src="docs/media/insert_tubes.gif" width="100%" alt="Rack three tubes"></a><br><strong>6. Precision Multi-Slot Tube Racking</strong> (<code>insert_tubes</code> · <a href="result/insert_tubes.html">report</a>)<br>Pick up three test tubes one by one, align vertically over the rack holes, and confirm upright seating.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/arrange_largest_number.mp4"><img src="docs/media/arrange_largest_number.gif" width="100%" alt="Make the largest number"></a><br><strong>7. Symbolic Reasoning &amp; Spatial Rearrangement</strong> (<code>arrange_largest_number</code> · <a href="result/arrange_largest_number.html">report</a>)<br>Read digit blocks, determine the largest possible multi-digit number, and place them in descending order with upright orientation.</td>
<td width="50%" valign="top"><a href="docs/media/classify_objects_by_language.mp4"><img src="docs/media/classify_objects_by_language.gif" width="100%" alt="Sort objects by category"></a><br><strong>8. Grounded Multi-Category Sorting</strong> (<code>classify_objects_by_language</code> · <a href="result/classify_objects_by_language.html">report</a>)<br>Follow the episode's language mapping to sort cars, watches, and wooden toys into left, middle, and right baskets.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/stack_bowls.mp4"><img src="docs/media/stack_bowls.gif" width="100%" alt="Nest three bowls"></a><br><strong>9. Curved-Object Nesting</strong> (<code>stack_bowls</code> · <a href="result/stack_bowls.html">report</a>)<br>Center and lower three bowls into a stable upright stack resting flat on the tabletop.</td>
<td width="50%" valign="top"><a href="docs/media/pack_objects_into_box_random.mp4"><img src="docs/media/pack_objects_into_box_random.gif" width="100%" alt="Pack the box"></a><br><strong>10. Orientation-Constrained Box Packing</strong> (<code>pack_objects_into_box_random</code> · <a href="result/pack_objects_into_box_random.html">report</a>)<br>Fit four randomized objects inside a container while satisfying each object's 3D facing constraint.</td>
</tr>
</table>

---

## Full 40-Task RoboDojo Results & Timing Breakdown ([`result/`](result/))

All 40 tasks were evaluated with **`GPT-6.3-Astra` (`gpt-6.3-astra`)** at **`medium` reasoning effort**. For each episode, the table below reports the native RoboDojo score, turn/tool counts, and the active task execution time decomposed into **Model Inference Time + Tool Execution Time = Total Active Task Time**:

| # | Task (`task_id`) | Native Score | Turns / Tool Calls | Time: Inference + Tool = Total (s) | Interactive Report (Embedded Video) |
|---:|---|---:|---:|---:|---|
| 01 | **Align Blocks with Set Square** (`align_blocks`) | **1.00** | 21 / 30 | `349.1s + 79.5s = 428.6s` | [`result/align_blocks.html`](result/align_blocks.html) |
| 02 | **Stack Three Blocks into Single Tower** (`stack_blocks`) | **1.00** | 26 / 29 | `450.7s + 54.8s = 505.5s` | [`result/stack_blocks.html`](result/stack_blocks.html) |
| 03 | **Align & Plug Charger into Power Strip** (`plug_in_charger`) | **1.00** | 26 / 30 | `439.8s + 96.8s = 536.6s` | [`result/plug_in_charger.html`](result/plug_in_charger.html) |
| 04 | **Memorize & Pick Match from Moving Conveyor** (`match_and_pick_from_conveyor`) | **1.00** | 19 / 25 | `306.0s + 265.9s = 571.9s` | [`result/match_and_pick_from_conveyor.html`](result/match_and_pick_from_conveyor.html) |
| 05 | **Swap Two T-Blocks & Orientations** (`swap_T`) | **1.00** | 29 / 31 | `515.1s + 277.3s = 792.4s` | [`result/swap_T.html`](result/swap_T.html) |
| 06 | **Fold Shirt Sleeves & Body** (`fold_clothes`) | **1.00** | 32 / 32 | `542.4s + 259.1s = 801.5s` | [`result/fold_clothes.html`](result/fold_clothes.html) |
| 07 | **Stack Three Blocks (Random Layout)** (`stack_blocks_random`) | **1.00** | 37 / 40 | `581.1s + 276.4s = 857.5s` | [`result/stack_blocks_random.html`](result/stack_blocks_random.html) |
| 08 | **Complete Arithmetic Equation Tiles** (`solve_equation`) | **1.00** | 23 / 28 | `431.7s + 476.2s = 907.9s` | [`result/solve_equation.html`](result/solve_equation.html) |
| 09 | **Pour Liquid into Cup & Restore Bottle** (`pour_liquid_into_cup`) | **1.00** | 26 / 27 | `449.7s + 474.6s = 924.3s` | [`result/pour_liquid_into_cup.html`](result/pour_liquid_into_cup.html) |
| 10 | **Pour Seven Balls into Vase** (`pour_balls_into_vase`) | **1.00** | 40 / 43 | `708.0s + 296.0s = 1004.0s` | [`result/pour_balls_into_vase.html`](result/pour_balls_into_vase.html) |
| 11 | **Insert Three Test Tubes into Rack** (`insert_tubes`) | **1.00** | 42 / 54 | `754.7s + 280.6s = 1035.3s` | [`result/insert_tubes.html`](result/insert_tubes.html) |
| 12 | **Classify Objects by Language** (`classify_objects_by_language`) | **1.00** | 56 / 66 | `906.0s + 288.0s = 1194.0s` | [`result/classify_objects_by_language.html`](result/classify_objects_by_language.html) |
| 13 | **Put Four Bottles into Dustbin** (`put_bottles_into_dustbin`) | **1.00** | 58 / 63 | `986.5s + 246.1s = 1232.6s` | [`result/put_bottles_into_dustbin.html`](result/put_bottles_into_dustbin.html) |
| 14 | **Three-Way Block Swap with Button Confirm** (`swap_blocks`) | **1.00** | 49 / 57 | `829.9s + 467.9s = 1297.8s` | [`result/swap_blocks.html`](result/swap_blocks.html) |
| 15 | **Arrange Largest Number** (`arrange_largest_number`) | **1.00** | 57 / 68 | `956.8s + 363.6s = 1320.4s` | [`result/arrange_largest_number.html`](result/arrange_largest_number.html) |
| 16 | **Pick Up & Deposit Coin into Slot** (`deposit_coin`) | **1.00** | 53 / 62 | `934.6s + 613.6s = 1548.2s` | [`result/deposit_coin.html`](result/deposit_coin.html) |
| 17 | **Mahjong Kong Tile Matching** (`make_kong`) | **1.00** | 47 / 53 | `899.4s + 744.1s = 1643.5s` | [`result/make_kong.html`](result/make_kong.html) |
| 18 | **Pour Liquids by Language Order** (`pour_by_language`) | **1.00** | 53 / 75 | `884.5s + 780.5s = 1665.0s` | [`result/pour_by_language.html`](result/pour_by_language.html) |
| 19 | **Nest Three Bowls Upright** (`stack_bowls`) | **1.00** | 77 / 111 | `1388.0s + 476.0s = 1864.0s` | [`result/stack_bowls.html`](result/stack_bowls.html) |
| 20 | **Sequentially Cover & Uncover Blocks** (`cover_blocks`) | **1.00** | 66 / 66 | `1157.8s + 761.6s = 1919.4s` | [`result/cover_blocks.html`](result/cover_blocks.html) |
| 21 | **Sort Five Nesting Dolls by Size** (`sort_nesting_dolls_by_size`) | **1.00** | 69 / 87 | `1785.4s + 709.6s = 2495.0s` | [`result/sort_nesting_dolls_by_size.html`](result/sort_nesting_dolls_by_size.html) |
| 22 | **Arrange Largest Number (Random)** (`arrange_largest_number_random`) | **1.00** | 110 / 113 | `1894.5s + 856.7s = 2751.2s` | [`result/arrange_largest_number_random.html`](result/arrange_largest_number_random.html) |
| 23 | **Interactive Tic-Tac-Toe** (`play_tic_tac_toe`) | **1.00** | 71 / 80 | `1730.1s + 1333.7s = 3063.8s` | [`result/play_tic_tac_toe.html`](result/play_tic_tac_toe.html) |
| 24 | **Bimanual Handover & Sweep Blocks into Dustpan** (`sweep_blocks`) | **1.00** | 110 / 120 | `1965.8s + 1365.7s = 3331.5s` | [`result/sweep_blocks.html`](result/sweep_blocks.html) |
| 25 | **Build Multi-Layer Plank & Pillar Tower** (`build_tower`) | **1.00** | 110 / 137 | `2554.6s + 810.4s = 3365.0s` | [`result/build_tower.html`](result/build_tower.html) |
| 26 | **Match & Fasten Color-Coded Nuts** (`fasten_screws`) | **1.00** | 119 / 147 | `2088.5s + 2317.8s = 4406.3s` | [`result/fasten_screws.html`](result/fasten_screws.html) |
| 27 | **Stabilize Holder & Insert Four Pens** (`fill_pen_holder`) | **1.00** | 162 / 175 | `3237.1s + 1322.5s = 4559.6s` | [`result/fill_pen_holder.html`](result/fill_pen_holder.html) |
| 28 | **Imitate Demonstrated Basket Sequence** (`imitate_sorting_sequence`) | **1.00** | 106 / 110 | `1827.4s + 3036.9s = 4864.3s` | [`result/imitate_sorting_sequence.html`](result/imitate_sorting_sequence.html) |
| 29 | **Hang Three Mugs by Handle** (`hang_mugs`) | **1.00** | 166 / 207 | `3758.7s + 1273.0s = 5031.7s` | [`result/hang_mugs.html`](result/hang_mugs.html) |
| 30 | **Orientation-Constrained Box Packing (Random)** (`pack_objects_into_box_random`) | **1.00** | 298 / 348 | `5721.3s + 1730.7s = 7452.0s` | [`result/pack_objects_into_box_random.html`](result/pack_objects_into_box_random.html) |
| 31 | **Fit Four Tools & Close Toolbox Lid** (`store_tools_in_toolbox`) | 0.75 | 237 / 309 | `4775.2s + 1484.9s = 6260.1s` | [`result/store_tools_in_toolbox.html`](result/store_tools_in_toolbox.html) |
| 32 | **Organize Four Tabletop Items** (`organize_table`) | 0.75 | 226 / 285 | `4688.9s + 1844.0s = 6532.9s` | [`result/organize_table.html`](result/organize_table.html) |
| 33 | **Sort & Stack Four Peg Groups** (`play_stacking_toy`) | 0.60 | 174 / 200 | `3371.8s + 1134.9s = 4506.7s` | [`result/play_stacking_toy.html`](result/play_stacking_toy.html) |
| 34 | **Hang Headphones & Rack Closed Laptop** (`store_laptop_and_headphones`) | 0.20 | 221 / 281 | `4072.9s + 2385.0s = 6457.9s` | [`result/store_laptop_and_headphones.html`](result/store_laptop_and_headphones.html) |
| 35 | **Handover, Insert & Turn Key in Lock** (`insert_key`) | 0.15 | 109 / 120 | `2013.7s + 1202.2s = 3215.9s` | [`result/insert_key.html`](result/insert_key.html) |
| 36 | **Place Four Eggs & Close Egg Carton** (`fill_egg_holder`) | 0.00 | 30 / 34 | `515.4s + 143.7s = 659.1s` | [`result/fill_egg_holder.html`](result/fill_egg_holder.html) |
| 37 | **Non-Prehensile T-Block Alignment** (`push_T`) | 0.00 | 60 / 64 | `1043.2s + 83.6s = 1126.8s` | [`result/push_T.html`](result/push_T.html) |
| 38 | **Press Buttons by Digit Card Counts** (`press_by_number`) | 0.00 | 53 / 55 | `868.0s + 304.2s = 1172.2s` | [`result/press_by_number.html`](result/press_by_number.html) |
| 39 | **Strike Xylophone Keys Left to Right** (`play_Xylophone`) | 0.00 | 62 / 63 | `1017.7s + 200.5s = 1218.2s` | [`result/play_Xylophone.html`](result/play_Xylophone.html) |
| 40 | **Insert Bread Slices & Press Toaster Lever** (`make_toast`) | 0.00 | 448 / 492 | `7718.9s + 2557.7s = 10276.6s` | [`result/make_toast.html`](result/make_toast.html) |
| — | **Total / Mean (40 Tasks)** | **0.811** *(30/40 = 1.00)* | **3,778 / 4,417** | **`71,120.9s + 33,676.3s = 104,797.2s`** | **[`result/index.html`](result/index.html)** · **[`manifest.csv`](result/manifest.csv)** |

<sub>*Note: `Inference` (`∑ llm_s`) and `Tool` (`∑ tool_s`) sum per-turn model request latency and robot tool execution time across all turns in each report (`104,797.2s` active total across 40 tasks). End-to-end wall-clock elapsed time recorded in [`result/manifest.csv`](result/manifest.csv) (`110,079.6s` total) additionally includes ~4.8% inter-turn camera snapshot capture and context serialization overhead.</sub>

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

- **[Experimental Results & Per-Turn Tool / Timing Reports (`result/`)](result/)** — Full 40-task evaluation dashboard (`result/index.html`), summary metrics (`result/manifest.csv`), and self-contained HTML reports with embedded video replays (`result/<task>.html`).
- **[RoboDojo 40-Task Evaluation Prompts](docs/RoboDojo-40-Prompts.md)** — Exact task instructions, scoring criteria, shared robot system prompt, and evaluation adapter prefix across 40 RoboDojo tasks.
- **[User Guide](docs/guide.md)** — Installation, CLI options, connecting physical and simulated robots, and inspecting run artifacts.
- **[Architecture](docs/architecture.md)** — System 2 / 1 / 0 layer boundaries, context window design, HTTP v4 episode protocol, and cuRobo 2.0 integration.
- **[Benchmarks & RL Training](docs/benchmarks.md)** — Preparing simulation containers, custom benchmark manifests, and RoboDojo RL training bindings.
- **[License](LICENSE)** — MIT License (built upon [`Ru-hulu/EvoAB`](https://github.com/Ru-hulu/EvoAB/tree/stable)).

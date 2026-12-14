# EVO-RUA

**One agent for many embodied tasks.** EVO-RUA combines robot control (System 0), reusable skills (System 1) and reasoning (System 2). The same agent can catch a moving object, pour liquid into a bowl or hold a pen cup steady while filling it.

## Ten tasks in RoboDojo

Select a preview for the full MP4 with the main camera and both wrist views. These are turn-by-turn replays from simulation. Each selected run earned **1.0 / 1.0** from RoboDojo.

<table>
<tr>
<td width="50%" valign="top"><a href="docs/media/pour_by_language.mp4"><img src="docs/media/pour_by_language.gif" width="100%" alt="Pour into the right bowls"></a><br><strong>Follow a pouring order</strong><br>Match each bottle to its bowl in the requested order.</td>
<td width="50%" valign="top"><a href="docs/media/match_and_pick_from_conveyor.mp4"><img src="docs/media/match_and_pick_from_conveyor.gif" width="100%" alt="Catch the matching object"></a><br><strong>Remember a moving target</strong><br>Watch the first object, then pick its match when it comes back.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/fill_pen_holder.mp4"><img src="docs/media/fill_pen_holder.gif" width="100%" alt="Fill the pen holder"></a><br><strong>Coordinate both hands</strong><br>Hold the cup steady with one hand while the other puts the pens in.</td>
<td width="50%" valign="top"><a href="docs/media/align_blocks.mp4"><img src="docs/media/align_blocks.gif" width="100%" alt="Line up three blocks"></a><br><strong>Use a tool</strong><br>Push three blocks into a straight row with a set square.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/plug_in_charger.mp4"><img src="docs/media/plug_in_charger.gif" width="100%" alt="Plug in a charger"></a><br><strong>Fit a plug</strong><br>Line up the charger with the socket and push it in.</td>
<td width="50%" valign="top"><a href="docs/media/insert_tubes.mp4"><img src="docs/media/insert_tubes.gif" width="100%" alt="Rack three tubes"></a><br><strong>Place pieces precisely</strong><br>Slide three tubes into the rack one at a time.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/arrange_largest_number.mp4"><img src="docs/media/arrange_largest_number.gif" width="100%" alt="Make the largest number"></a><br><strong>Reason about numbers</strong><br>Arrange the digits on the pad to make the largest number.</td>
<td width="50%" valign="top"><a href="docs/media/classify_objects_by_language.mp4"><img src="docs/media/classify_objects_by_language.gif" width="100%" alt="Sort objects by category"></a><br><strong>Sort by category</strong><br>Send cars, watches and wooden toys to separate baskets.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/media/stack_bowls.mp4"><img src="docs/media/stack_bowls.gif" width="100%" alt="Nest three bowls"></a><br><strong>Nest curved objects</strong><br>Lower each bowl into the one beneath it.</td>
<td width="50%" valign="top"><a href="docs/media/pack_objects_into_box_random.mp4"><img src="docs/media/pack_objects_into_box_random.gif" width="100%" alt="Pack the box"></a><br><strong>Pack a box</strong><br>Fit four objects in a box with their fronts facing left.</td>
</tr>
</table>

## How the agent works

Take the first replay. The instruction says to pour from the violet bottle into the black bowl before moving on to the red bottle.

- **System 2 decides what comes next.** It keeps track of which bottle goes where and checks the result before moving on.
- **System 1 supplies the skills.** The agent locates the bottle, grips it and tilts it over the bowl. It reuses the same tools to pick up a pen.
- **System 0 moves the robot.** It carries out motion commands and returns camera views and robot state so the agent can see what changed.

[Get started](docs/guide.md#install) · [Explore the architecture](docs/architecture.md) · [Set up benchmarks](docs/benchmarks.md) · [MIT license](LICENSE)

Based on [Ru-hulu/EvoAB](https://github.com/Ru-hulu/EvoAB/tree/stable).

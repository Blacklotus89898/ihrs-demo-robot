# Findings about InHouseROS

What was awkward when using InHouseROS from outside its own repository, and what came of it.
The first four, found with v0.3.0, are fixed in v0.4.0, and their workarounds are gone.

| Problem in v0.3.0 | Workaround here | Now |
| :--- | :--- | :--- |
| A source threw if its publisher was not running yet. These programs need each other in a circle, so no start order worked. | Retry on a timer | It waits ([#19](https://github.com/Blacklotus89898/InHouseROS/pull/19)) |
| A late subscriber did not get the last sample. | Repeat the goal every second | `Start::Latest`; the goal is sent once ([#20](https://github.com/Blacklotus89898/InHouseROS/pull/20)) |
| `spin(200)` ran at about 196 Hz: each late wake-up delayed all later cycles. | None | 200.0 Hz measured ([#17](https://github.com/Blacklotus89898/InHouseROS/pull/17)) |
| `stop()` was not allowed in a signal handler, and timers ran once per cycle, so a 1 Hz program could take a second to stop. | Check a flag on a timer | The handler calls `stop()`; `planner` ends in a few ms ([#18](https://github.com/Blacklotus89898/InHouseROS/pull/18)) |

What worked without trouble: `find_package`, typed topics, recovery after `kill -9`, and
`ihrs topic` for debugging.

## Found while building the 3D rover

| Problem | Workaround here | Now |
| :--- | :--- | :--- |
| A program could stop at start-up with "segment smaller than expected" when it attached while its publisher was starting. Seen once in CI, as a `mux` that would not start. | None | Fixed in v0.12.1 ([#47](https://github.com/Blacklotus89898/InHouseROS/pull/47)) |
| Only sizes were checked, so two message types of the same size could read each other's bytes. | One struct per topic, shared through `messages.hpp` | Type tags with versions, on rings and UDP, in v0.12.0 ([#45](https://github.com/Blacklotus89898/InHouseROS/pull/45)) |
| A program that hung (alive, but its executor stuck) looked the same as a quiet one. | None | Heartbeats: `ihrs topic list` and `top` show `stalled 3.2s` ([#49](https://github.com/Blacklotus89898/InHouseROS/pull/49), merged, not yet released) |

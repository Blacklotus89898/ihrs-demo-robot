# Findings about InHouseROS

What was awkward when using v0.3.0 from outside its own repository, and what came of it. All
four are fixed on its `main` branch, and the workarounds are gone from this repository.

| Problem in v0.3.0 | Workaround here | Now |
| :--- | :--- | :--- |
| A source threw if its publisher was not running yet. These programs need each other in a circle, so no start order worked. | Retry on a timer | It waits ([#19](https://github.com/Blacklotus89898/InHouseROS/pull/19)) |
| A late subscriber did not get the last sample. | Repeat the goal every second | `Start::Latest`; the goal is sent once ([#20](https://github.com/Blacklotus89898/InHouseROS/pull/20)) |
| `spin(200)` ran at about 196 Hz: each late wake-up delayed all later cycles. | None | 200.0 Hz measured ([#17](https://github.com/Blacklotus89898/InHouseROS/pull/17)) |
| `stop()` was not allowed in a signal handler, and timers ran once per cycle, so a 1 Hz program could take a second to stop. | Check a flag on a timer | The handler calls `stop()`; `planner` ends in a few ms ([#18](https://github.com/Blacklotus89898/InHouseROS/pull/18)) |

What worked without trouble: `find_package`, typed topics, recovery after `kill -9`, and
`ihrs topic` for debugging.

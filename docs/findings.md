# Findings about InHouseROS v0.3.0

What was awkward when using the library from outside its own repository.

1. **A source throws if its publisher is not running yet.** These programs need each other in
   a circle, so no start order works. `Input` in `src/link.hpp` retries on a timer. The
   library already waits for a publisher that *restarts*; it should do the same at the start.
2. **A late subscriber does not get the last sample.** `planner` repeats the goal every second
   so that a restarted `controller` has one. An option for "give me the last one" would do.
3. **Loops run slower than asked.** `spin(200)` gives about 196 Hz. The executor plans the next
   cycle from the moment it woke up, so every late wake-up adds delay that is never made up.
4. **Ctrl+C takes too much code, and can be slow.** `stop()` must not be called from a signal
   handler, so `run()` polls a flag with a timer. Timers are only checked once per cycle, so
   `planner`, at 1 Hz, can take a second to stop. The same limit slows down its connecting.

What worked without trouble: `find_package`, typed topics, recovery after `kill -9`, and
`ihrs topic` for debugging.

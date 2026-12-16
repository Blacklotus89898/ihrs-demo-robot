# ihrs demo robot

A simulated two-wheeled robot that drives around a square. Its parts are separate programs
that talk through shared memory with [InHouseROS](https://github.com/Blacklotus89898/InHouseROS).

![The viewer: the robot, its trail and four waypoints](docs/viewer.png)

| Program | Reads | Publishes | Rate |
| :--- | :--- | :--- | --: |
| `sim` | `/cmd_vel` | `/odom`, `/imu` | 200 Hz |
| `controller` | `/odom`, `/goal` | `/cmd_vel` | 50 Hz |
| `planner` | `/odom` | `/goal` | at each waypoint |
| `viewer` (needs SDL2) | `/odom`, `/goal` | | 60 Hz |

Start them in any order. Kill any of them, start it again, and the robot carries on; without
the controller it stops after 0.3 s.

## Run it

You need Linux, GCC 11+ or Clang 14+, CMake 3.21+, and SDL2 for the viewer.

```bash
scripts/get_inhouseros.sh       # builds InHouseROS v0.5.0 into .deps/
cmake -B build && cmake --build build -j
./run.sh                        # Ctrl+C to stop
```

`./watch.sh` does the same inside tmux and also shows the latest values of every topic.

In another terminal:

```bash
export PATH=$PWD/.deps/install/bin:$PATH
ihrs topic top --as /odom=f64x6    # all topics, live
ihrs topic hz /odom --for 2
ihrs topic echo /odom --as f64x6   # time, x, y, heading, speed, turn rate
```

`ctest --test-dir build` checks the steering, then drives a lap while the controller and the
simulator are killed with `kill -9` and restarted.

What building this showed about InHouseROS: [docs/findings.md](docs/findings.md).

## License

[MIT](LICENSE)

# ihrs demo robot

A simulated two-wheeled robot that drives around a square in a room, and maps the room with its lidar. Its parts are separate programs
that talk through shared memory with [InHouseROS](https://github.com/Blacklotus89898/InHouseROS).

![The viewer: the map (light walls), the lidar hits (red), the robot, its trail and its waypoints](docs/viewer.png)

| Program | Reads | Publishes | Rate |
| :--- | :--- | :--- | --: |
| `sim` | `/cmd_vel` | `/odom`, `/imu`; `/scan` (360 beams, 4 m) | 200 Hz; 10 Hz |
| `mapper` | `/scan` | `/map` (occupancy grid, 5 cm cells, from `ihrs::algo`) | 2 Hz |
| `controller` | `/odom`, `/goal` | `/cmd_vel_auto` | 50 Hz |
| `mux` | `/cmd_vel_auto`, `/teleop` | `/cmd_vel` | 50 Hz |
| `teleop` | the keyboard | `/teleop` | 20 Hz while driving |
| `planner` | `/odom` | `/goal` | at each waypoint |
| `viewer` (needs SDL2) | `/odom`, `/goal`, `/map`, `/scan` | | 60 Hz |

Start them in any order. Kill any of them, start it again, and the robot carries on; without
the controller it stops after 0.3 s.

`mux` follows the keyboard while `teleop` keeps sending, and the controller otherwise. In
`build/teleop`, press `t` to take control, `w`/`s`/`a`/`d` or the arrow keys to drive, space
to stop, and `t` again to give control back.

## Run it

You need Linux, GCC 11+ or Clang 14+, CMake 3.21+, and SDL2 for the viewer.

```bash
scripts/get_inhouseros.sh       # builds InHouseROS v0.7.0 into .deps/
cmake -B build && cmake --build build -j
./run.sh                        # Ctrl+C to stop
```

`./watch.sh` does the same inside tmux, shows the latest values of every topic, and has a
`teleop` pane at the bottom.

In another terminal:

```bash
export PATH=$PWD/.deps/install/bin:$PATH
ihrs topic top --as /odom=f64x6    # all topics, live
ihrs topic hz /odom --for 2
ihrs topic echo /odom --as f64x6   # time, x, y, heading, speed, turn rate
ihrs topic pub /teleop 0.3 0 --as f64x2 --segment /robot_teleop   # drive without teleop
```

`ctest --test-dir build` checks the steering, drives a lap while the controller, the mux and
the simulator are killed with `kill -9` and restarted, and drives with `teleop` through a pipe.

What building this showed about InHouseROS: [docs/findings.md](docs/findings.md).

## License

[MIT](LICENSE)

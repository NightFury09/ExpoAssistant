# Turn guard: dynamic clearance

The rover needs different room depending on what it is doing:

| motion | what moves | clearance |
|---|---|---|
| straight, forwards or back, and gentle arcs | the body slides along | **0.33 m circle** about the centre (the costmap footprint, unchanged) |
| turning | the inside wheel stays put, the outside wheel drives round it, the body swings about the **inside wheel** (right wheel for a right turn) | **0.60 m circle about that wheel** |

From `rover.urdf`, the far deck corners are 0.49 m from the pivot wheel, so a turn really
sweeps about half a metre. 0.60 m is that plus a margin, the figure you gave.

## How it works

```
controller ─► /cmd_vel_nav ─► velocity smoother ─┐
behaviour server (Spin, BackUp, DriveOnHeading) ─┴─► /cmd_vel_nav2 ─► turn_guard ─► /cmd_vel ─► ESP32
                                                                         ▲
                                     /scan, /front_cam/scan, local costmap (lethal cells)
console manual driving ──────────────────────────────────────────────────────────► /cmd_vel   (not guarded)
```

For every Nav2 command:
- **Straight or a gentle arc** (rotation under 0.05 rad/s, or a turning radius over 0.6 m):
  passed through untouched.
- **A turn**: it works out the pivot wheel and checks whether anything is inside the 0.60 m
  circle about it. Obstacles come from the lidar, the front camera scan and the local
  costmap's lethal cells, which hold what the depth camera saw. If the circle is clear, the
  command passes. If not, the guard sends a **stop** instead.

Returns from the rover's own body (corner bumpers, the mast) are ignored. If the lidar is
silent, turns are refused and straight commands still pass.

Watch it:
- `ros2 topic echo /turn_guard/state` shows the mode, pivot, radius, whether it is blocked and why, and the nearest point.
- `/turn_guard/clearance` (in Foxglove or RViz) draws the clearance in force: the 0.33 m circle when driving, and the 0.60 m circle around the wheel when turning.

## Why not just grow the costmap footprint while turning

Nav2 can swap the footprint at runtime (checked here: a `Polygon` on
`/local_costmap/footprint` is applied at once). It would be unsafe for two reasons:
1. **Footprint clearing erases obstacles inside the footprint.** The local costmap needs it
   to wipe the corner bumpers the lidar sees. A 0.60 m turn footprint would delete real
   obstacles in exactly the area the turn sweeps.
2. **Collision checks look only along the footprint's outline.** An obstacle already inside
   a footprint that suddenly grows is never on the outline, so it is never seen.

So the costmap keeps the body footprint and the turn clearance is enforced on the command.

## Routing

`guarded_nav2.launch.py` wraps the stock Nav2 bringup in two scoped remaps.
`cmd_vel_smoothed` (the smoother's output) and `behavior_server:cmd_vel` both go to
`/cmd_vel_nav2`, and `turn_guard` is then the only Nav2-side publisher of `/cmd_vel`.
`tools/test_turn_guard_routing.py` launches that file with the real Nav2 and checks the
graph:
- guard on: only `turn_guard` publishes `/cmd_vel`, and controller → smoother is untouched;
- guard off: Nav2 publishes `/cmd_vel` directly, as before.

If the guard node is not running, Nav2 cannot drive at all. That is deliberate.

**Off switch:** `ros2 launch my_robot_bringup master_navigation.launch.py use_turn_guard:=false`.

## What to expect on the rover

- **It will refuse turns it used to make**, anywhere something is within 0.60 m of the
  pivot wheel: next to a desk, in a doorway, beside a chair. Nav2's planner still plans with
  the 0.33 m body, so it can choose a path that needs a turn the guard will not allow. The
  rover then stands still; the goal times out, recoveries run (Spin is guarded too; BackUp is
  straight, so it passes), and the goal may abort. That is the trade: it does not swing into
  things. Free roam simply picks another spot.
- **The pivot assumption.** The firmware turns a pure rotation command into the wheels
  counter-rotating, which should spin the rover about its **centre**. You see it pivot on the
  inside wheel, which suggests the inside wheel is not reversing. That is worth checking
  (the drivetrain's direction history is in `docs/memory/project_direction_rootcause.md`).
  Either way the guard is safe: the 0.60 m circle about a wheel contains the 0.31 m
  centre-spin sweep. If the rover is fixed to spin about its centre, `pivot_mode: centre`
  in `config/turn_guard.yaml` gives it back the room.
- **It only sees what the sensors see.** Something below the lidar plane (27.5 cm) is
  invisible to the guard too, unless the depth camera or the front camera has it.
- **Manual driving is not guarded.** You are watching.

## Settings

`ros2_ws/src/my_robot_bringup/config/turn_guard.yaml`: `turn_radius_min` (0.60),
`pivot_mode` (`inside_wheel` / `kinematic` / `centre`), `arc_max` (arcs wider than this count
as driving), `body_margin` (self-hit filter), sources and staleness limits.

## Tests

```bash
cd ros2_ws/src/rover_core
python3 -m pytest test/test_turn_clearance.py test/test_turn_guard_config.py
# real node, fake sensors and commands
ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 python3 tools/test_turn_guard.py
# real Nav2 launch; needs: colcon build --packages-select rover_core my_robot_bringup
ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1 python3 tools/test_turn_guard_routing.py
```

Not tested: anything on the rover. Before relying on it, park the rover beside a chair and
try a turn towards it and away from it, rover stationary, with your hand on EMERGENCY STOP.

# Car C test session: final project (Option 2, corridor)

English version of `CHECKLIST_CARRO.md`. One session: each segment alone
first, then the full run. Coordinates are in metres, in the map frame
(`final/map`, from the 16_58_43 recording). The origin (0, 0) is where the
mapping drive started, in the bottom corridor.

## 0. Before going (on the PC)

Push the local commits so the car can pull them:

```bash
cd ~/lab3/team3/AutoSDV && git push
```

What to bring:
- a charged battery and the remote control;
- one person ready to take over the car with the remote on every test;
- a box of about 0.3 m;
- tape to mark the floor, and a tape measure.

## 1. Prepare the car (VNC)

```bash
cd <repo folder on the car>          # the same one used for Lab 3
git status                           # note any local changes
git pull                             # branch final-project
git log --oneline -1                 # must match the latest commit on the PC
source scripts/env.sh
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
    --packages-select autosdv_launch
```

Check, without starting anything, that our parameters are loaded:

```bash
play_launch dump -o tmp/dump.yaml launch autosdv_launch autosdv.launch.yaml \
    vehicle_id:=car_b planning_profile:=rc map_path:=$PWD/final/map
grep -c "planning_rc/stop_line.param.yaml" tmp/dump.yaml                  # >= 1
grep -c "planning_rc/static_obstacle_avoidance.param.yaml" tmp/dump.yaml  # >= 1
grep "max_speed_kmh" src/planning/autosdv_speed_limit/config/speed_limit.yaml   # 10
```

## 2. Start and localize

Shortcuts: `just final launch car_b` (or `car_c`: the car you are on) = `VEHICLE=car_b MAP=final/map lab3/run.sh`, `just final goal 2 --init`
= `python3 final/goal.py 2 --init`, `just final record` = `lab3/record_lap.sh`.

- **Terminal 1:** `just final launch car_b` (the car you are on)
- **Place the car** at the start of the segment you are testing, facing the
  direction in the table below.
- **Terminal 2:** `source scripts/env.sh`, then
  `python3 final/goal.py <segment> --init`. This sets the start pose and the
  route.
- **Check RViz:** the LiDAR cloud must line up with the map. If it doesn't,
  fix it with 2D Pose Estimate and rerun `goal.py <segment>` without `--init`.
- **Start the car yourself:** `goal.py` never does it. Press **Auto** once the
  route looks right in RViz.
- **Record every test:** in terminal 3, run `lab3/record_lap.sh` before
  starting. When the test ends, press **Ctrl-C in this terminal first**, then
  in `run.sh`. Write down the bag name (`lab3/bags/rosbag2_...`) next to the
  test number.

| Segment | Start (x, y), facing | Goal | Where |
|---|---|---|---|
| `1` parking | (15.0, -0.3), toward -x (the elevators) | (-1.5, -0.3) | bottom corridor, ~5 m before the corner to the right corridor |
| `2` uturn | (-4.85, -3.0), toward -y (the elevators) | same spot, facing +y | short elevator corridor, ~2 m in |
| `3` obstacle | (-4.85, -1.0), toward +y | (-5.95, 22.0) | exit of the elevator corridor, into the left corridor |
| `4` speed | (-3.0, 25.6), toward +x | (17.8, 25.6) | top corridor, ~3 m after the corner |
| `full` | as segment 1 | as segment 4 | complete demo |
| `home` | (17.8, 25.6) | (15.0, -0.3) | back to the start, no challenge |

## 3. Tests, in this order

For each one, note OK or FAIL, what you saw, and the bag name.

### T1: U-turn (`goal.py 2 --init`). The riskiest test, so it goes first.
- The car drives down the short corridor, turns inside the 4x4 m room with a
  **1.4 m radius**, and comes back up the same corridor.
- Watch:
  - whether the car turns **wider** than the route shown in RViz (car C's
    steering calibration is provisional);
  - the closest distance to the walls;
  - whether it stops by itself mid-turn.
- If it touches a wall or goes wide, take over with the remote and note
  **where** it happened and **by how much**.

### T2: Parking (`goal.py 1 --init`)
- The car slows to ~0.7 m/s, turns right **into the first recess** behind the
  corridor wall line, and **stops for about 3 s**. It should stop about 6 m
  after the start and about 2.4 m to the right of its approach line, fully
  inside the recess (the recess is ~0.85 m deep, so about 25 cm to each
  side). Then it leaves with a left turn, before the pillar.
- Watch the clearance to the recess wall and to the pillar.
- Mark on the floor where it stopped.

### T3: Obstacle (`goal.py 3 --init`)
1. **First without the box:** mark the line the car drives between ~11.5 and
   ~13.5 m after leaving the elevator corridor (the widest part of the left
   corridor).
2. **Then with the box** on that line at ~12.5 m. The car should slow down,
   **stop about 1 m before the box** and hold still.
3. Wait 3-5 s, then **remove the box**. The car should continue.
- If the car creeps toward the box, take over and note it.

### T4: Speed (`goal.py 4 --init`)
- First run at low speed: set `max_speed_kmh: 3.6` in
  `src/planning/autosdv_speed_limit/config/speed_limit.yaml` (it applies by
  itself within about 1 s). If that run is fine, set it back to **10** and
  repeat.
- The car should:
  - cross the bump (~x 4.2, ~7 m after the corner) at ~1 m/s;
  - accelerate to 10 km/h (2.78 m/s) after the bump;
  - brake and stop at x 17.8, just before the entrance to the right corridor.
- I check from the bag that it holds at least 2.5 m/s for at least 1 s.

### T5: Full run (`goal.py full --init`), recording
- Segments 1 -> 2 -> 3 -> 4 without touching the car; the only intervention is
  removing the box in segment 3.
- Afterwards, `goal.py home` and press **Auto** to drive back to the start.
- If it goes well, repeat it 2-3 times and film it for the presentation.

## 4. What to bring back

- The test list with OK/FAIL, what you saw, and each bag name.
- The bags, copied to `lab3/bags/` on the PC.
- Photos or video of the U-turn, and of where the car stopped at the parking
  spot and in front of the box.

With that we adjust whatever fails: the U-turn radius, the parking stop point,
the stopping distance before the box, and the time at 2.78 m/s.

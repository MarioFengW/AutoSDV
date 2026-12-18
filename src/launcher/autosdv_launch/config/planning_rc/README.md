# planning_profile:=rc

Autoware's planning files, changed where the RC car (and the classroom it drives in)
needs them. Loaded by `launch/components/autosdv_planning_component.launch.xml` when
`planning_profile:=rc`; the default `stock` loads `autoware_launch`'s files unchanged.
Each file here is a copy of upstream's (Autoware 1.5.0) with the changed lines marked
`AutoSDV rc:`. Re-copy after an Autoware upgrade.

| file | change | why |
|---|---|---|
| `start_planner.param.yaml` | `enable_back` false, freespace pull-out off | the car cannot reverse; a pull-out that backs up first leaves it parked at the start (Lab 3's second lap, from a stop 13 deg off the lane) |
| `goal_planner.param.yaml` | backward-arc and freespace parking off | both reverse; freespace parking also runs its own planning thread, and the behavior planner once crashed tearing the goal planner's threads down on a route change |
| `behavior_path_planner.param.yaml` | path interval 2.0 -> 0.5 m | a 2 m interval cuts a 1.5 m corner into straight chords |
| (module preset) | `launch_start_planner_module` false | from a stop a few degrees off the lane its pull-outs reverse, or with reversing off find no forward path and hold the car; a loop has nothing to pull out of. Set in the component, not a file |
| `mission_planner.param.yaml` | arrival overshoot 2.0 -> 0.2 m | a lap is one route whose goal sits about 0.5-1 m behind the start; with 2.0 the route counts as arrived the moment Auto is pressed |
| `behavior_path_planner.param.yaml` | `backward_path_length` 5.0 -> 0.2 m | the path behind the car reached the goal lanelet behind it and was cut at the goal, so the car never left |
| `path_optimizer.param.yaml` | `enable_outside_drivable_area_stop` true -> false | a lap's path wraps round the loop; the drivable-area check misjudges it and holds the car at 0 m/s at the start. The lanes, the speed limit and the transmitter remain |
| `trajectory_checker.param.yaml` | curvature 1.0 -> 1.2 | the car turns at 0.88 m radius (curvature 1.14); 1.0 rejects curves it can drive |
| `velocity_smoother.param.yaml` | `sparse_min_interval_distance` 4.0 -> 0.5 | far ahead of the car the smoother resamples the path every 4 m; on a 0.9 m-radius U-turn the chords meet at a corner the planning validator rejects (relative angle > 2.0 rad), and the MRM stops the car before the turn. 0.5 drives it (RC planning sim, final-project example map, 2026-12-08) |
| `goal_planner.param.yaml` | final project (team 3): `goal_search_interval` 0.5, `max_lateral_offset` 0.3, `lateral_offset_interval` 0.1, `margin_from_boundary` 0.05, `lane_departure_check_expansion_margin` 0.0, `parking_policy` right_side | with the stock margins no goal candidate fits in a 1 m lane (TA deck, Appendix A.3); the final's bay is entered with a slight right turn |
| `static_obstacle_avoidance.param.yaml` | final project (team 3): copy of `autoware_launch`'s; unknown `soft_margin` 0.1, `hard_margin` 0.05, drivable bound margins 0.05, `nominal_avoidance_speed` 1.0 | the stock margins leave no room to shift in a 1 m lane (TA deck, Appendix A.4); obstacle more than 20 m before the goal (`object_check_goal_distance`) |
| `obstacle_stop.param.yaml` | final project (team 3): `lateral_margin.nominal.unknown` 0.3 -> 0.02 | lets the shifted path pass the box instead of stopping |
| `obstacle_stop.param.yaml` | final project (team 3): `stop_margin` 1.0 -> 1.5 (`terminal_stop_margin` and `min_behavior_stop_margin` unchanged: the segment 4 goal and the parking line) | on the car the box's stop point arrived late and the car stopped 0.46 m past it, about 0.5 m from the box (bag `rosbag2_2026_12_17-12_54_43`); in the RC simulator 1.5 stops 0.47 m further back (1.80 -> 2.27 m from the box's centre), parking and goal unchanged |
| `common.param.yaml` | final project (team 3): copy of `autoware_launch`'s; `normal.max_acc` 1.0 -> 1.5, `normal.max_jerk` 1.0 -> 2.0, `normal.min_acc` -1.0 -> -1.5, `normal.min_jerk` -1.0 -> -1.5, `limit.max_acc` 1.0 -> 1.5, `limit.max_jerk` 1.5 -> 2.0, `limit.min_jerk` -1.5 -> -2.0. The RC simulator passes its own and does not read it | segment 4 must pass 3 m/s in the 13 m after the bump; at 1.0/1.0 the car needed 7.7 m to reach 2.78 m/s and began braking for the goal (bag `rosbag2_team3_2.86`, was `rosbag2_2026_12_18-16_15_57`). RC simulator with these values and 12 km/h: peak 3.02 m/s, 2.85 with braking left at -1.0; every stop plans 1.5x harder |
| `obstacle_stop.param.yaml` | final project (team 3): `min_off_duration` and `stop_obstacle_hold_time_threshold` 1.0 -> 2.5 s | perception lost the standing box for 1.45 s and the car moved off after ~1.0 s, 0.9 m closer to it (bag `rosbag2_2026_12_18-15_34_22`); the cost: after the box is taken away the car waits up to 2.5 s instead of 1.0 |
| `stop_line.param.yaml` | final project (team 3): copy of `autoware_launch`'s; `stop_duration_sec` 1.0 -> 3.0 | the parking challenge stops at a stop line in the bay and must "wait a few seconds" before continuing (handout slide 5) |

**Copies to tune.** `obstacle_stop.param.yaml` and `obstacle_slow_down.param.yaml`
are byte-for-byte copies of upstream's (Autoware 1.5.0, 2026-11-23), and
`velocity_smoother.param.yaml` is too apart from the one defect fix in the table above;
they are here so a team can tune them in its fork, since the stack reads `/opt`
otherwise, which is root-owned. Their values are upstream's on purpose: nothing was
pre-tuned. `docs/guides/lab3-tuning.md` says what each parameter does. Control's four
are in `../control_rc/`.

Used by Lab 3 (`lab3/run.sh`, `lab3_sim_lap`).

**One goal per lap.** With these, a single 2D Goal Pose just behind the start drives the whole
loop (RC simulator, 2026-11-16: 96.2 m in 122 s). The goal must lie in the lanelet *before* the
start's: with goal and start in one lanelet Autoware routes the 1 m behind the car, and Auto
never becomes available. Measured: start 0.1, 0.3 or 0.5 m past a lanelet boundary with the goal
1.0 m behind, all arrived; goal 0.5 m behind with the start 0.3 m past (goal 0.2 m before the
boundary) did not move. The car stops about 0.3 m short of its goal (the longitudinal PID's
smooth stop, `stopping_state_stop_dist` 0.49). Every other planning file
comes from `autoware_launch` unchanged.

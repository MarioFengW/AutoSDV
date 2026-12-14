# Final project (team 3, Option 2, corridor navigation) on car C: the stack on the
# final map, one route per challenge segment, the recording, the simulator.
#
#   just final launch car_b           the full stack on final/map (lab3/run.sh settings)
#   just final goal 2 --init          route for one segment (1 parking, 2 uturn,
#                                     3 obstacle, 4 speed, full, home); never engages
#   just final record                 record a run (second terminal; Ctrl-C here first)
#   just final psim                   planning simulator on final/map (RViz)
#   just final sim [ARGS]             one headless RC-simulator run, logged
#   just final lanelets               regenerate final/map/lanelet2_map.osm
#
# Steps for a car session: final/CHECKLIST_CAR.md (Spanish: CHECKLIST_CARRO.md).

set working-directory := '..'

[private]
default:
    @just --list final

#   just final launch car_b
# The full stack on the final map, on the car named: car_b or car_c (no default)
launch VEHICLE_ID:
    #!/usr/bin/env bash
    case "{{ VEHICLE_ID }}" in car_a|car_b|car_c) ;; *) echo "usage: just final launch car_a|car_b|car_c" >&2; exit 2 ;; esac
    VEHICLE={{ VEHICLE_ID }} MAP=final/map exec lab3/run.sh

#   just final goal 2 --init
# Set the route of one segment on the running stack; press Auto yourself
[positional-arguments]
goal SEGMENT *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec python3 final/goal.py "$@"

#   just final record
# Record a run beside the running stack (lab3/record_lap.sh)
record:
    lab3/record_lap.sh

#   just final psim
# Planning simulator on the final map (lab3/psim.sh with MAP=final/map)
psim:
    MAP=final/map lab3/psim.sh

#   just final sim --obstacle -5.51 12.5 0.3 --remove-after 5
# One headless RC-simulator run of the final route (final/sim_route.py)
[positional-arguments]
sim *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec python3 final/sim_route.py "$@"

#   just final lanelets
# Regenerate final/map/lanelet2_map.osm and its overview image
lanelets:
    python3 -I final/make_lanelet2.py --plot tmp/final-lanelets.png

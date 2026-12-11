#!/bin/bash
# Step 3: practise the lap in the planning simulator.
cd "$(git rev-parse --show-toplevel)"
# MAP=final/map lab3/psim.sh runs the final-project map; the default stays lab3/map.
play_launch launch autosdv_lab3 lab3_planning_sim.launch.xml map_path:=$PWD/${MAP:-lab3/map}

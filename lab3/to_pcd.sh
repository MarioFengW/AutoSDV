#!/bin/bash
# Step 2: the exported <dir>/map.ply to <dir>/map/pointcloud_map.pcd, 0.1 m voxels.
# <dir> is lab3 by default; MAP=final/map lab3/to_pcd.sh reads final/map.ply and writes final/map/.
set -e
cd "$(git rev-parse --show-toplevel)"
out=${MAP:-lab3/map}; dir=$(dirname "$out")
mkdir -p "$out" "$dir/glim"
pcl_ply2pcd "$dir/map.ply" "$dir/glim/raw.pcd"
pcl_voxel_grid "$dir/glim/raw.pcd" "$dir/glim/voxel.pcd" -leaf 0.1,0.1,0.1
pcl_convert_pcd_ascii_binary "$dir/glim/voxel.pcd" "$out/pointcloud_map.pcd" 1
echo "projector_type: Local" > "$out/map_projector_info.yaml"

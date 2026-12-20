#!/usr/bin/env bash
# step_to_stl.sh  Convert the CAD parts' STEP files into the URDF meshes.
#
#   bash step_to_stl.sh        (in WSL; needs gmsh: sudo apt install gmsh)
#
# Reads  03_Software/matlab_sim/<Part>_Default_sldprt.STEP (SolidWorks export, mm)
# Writes 03_Software/ros2_ws/src/eduarm_description/meshes/<part>.stl
#        binary STL in METRES, in the part's own frame (the URDF places each mesh).
# Run it again after every re-export from SolidWorks, then export_urdf and
# verify_urdf in MATLAB (Check 4 compares each mesh's volume and centroid with the CAD).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
src="$here/../matlab_sim"
dst="$here/src/eduarm_description/meshes"
mkdir -p "$dst"
for p in Base Base_joint Shoulder Elbow Wrist_roll Wrist_yaw Wrist_pitch; do
  out="$dst/$(echo "$p" | tr 'A-Z' 'a-z').stl"
  gmsh "$src/${p}_Default_sldprt.STEP" -2 -v 2 \
    -setstring Geometry.OCCTargetUnit M \
    -setnumber Mesh.MeshSizeFromCurvature 24 -setnumber Mesh.MeshSizeMax 0.03 \
    -setnumber Mesh.Binary 1 -format stl -o "$out" > /dev/null
  echo "$(basename "$out"): $(stat -c %s "$out") bytes"
done

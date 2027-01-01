#!/bin/bash
# AprilTag dock reference + custom tondo_dock node:
# - sharpen Kinect RGB (/kinect/rgb/image_sharp)
# - detect AprilTag 36h11 id 0 (frame dock_tag)
# - tondo_dock: publishes static TFs map->base_footprint_docked and map->dock_tag_ref,
#   and provides /tondo_dock/{dock,undock,cancel} + /tondo_dock/status
# - tag_relocalizer: AprilTag-based AMCL relocalization (/tondo_reloc/*)
# - dock_tag_bridge: legacy /detected_dock_pose publisher (opennav_docking unused)
source /opt/ros/jazzy/setup.bash
source /ros2_ws/install/setup.bash 2>/dev/null
export AMENT_PREFIX_PATH=/opt/apriltag:${AMENT_PREFIX_PATH}
export LD_LIBRARY_PATH=/opt/apriltag/lib:/opt/apriltag/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH}
export PYTHONPATH=/opt/apriltag/lib/python3.12/site-packages:${PYTHONPATH}
CFG=/apriltag_cfg

python3 $CFG/kinect_rgb_sharpen.py --ros-args -p amount:=1.0 -p sigma:=2.0 &
/opt/apriltag/lib/apriltag_ros/apriltag_node --ros-args -r __node:=apriltag \
  --params-file $CFG/apriltag_dock.yaml \
  -r image_rect:=/kinect/rgb/image_sharp \
  -r camera_info:=/kinect/rgb/camera_info \
  -r detections:=/detections &
python3 $CFG/tondo_dock.py --ros-args -p config_file:=$CFG/dock_tag.yaml &
python3 $CFG/dock_tag_bridge.py &
python3 $CFG/tag_relocalizer.py --ros-args -p config_file:=$CFG/dock_tag.yaml &
wait -n
echo "apriltag service: a child process exited, stopping"
kill 0

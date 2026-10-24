#!/bin/bash
# muto_stack_stop.sh -- stopt de stack-nodes in de container (mutod en de Jetson blijven draaien).
C="docker exec humble_run"
for pat in "[y]olo_snapshot_sender" "[e]kf_node" "[r]f2o_laser_odometry_node" "[s]can_timestamped" "[s]tatic_transform_publisher" \
           "[y]dlidar_ros2_driver_node" "[a]stra_camera_node" "[r]os2 launch astra_camera"; do
    $C pkill -f "$pat" 2>/dev/null
done
sleep 2
$C pkill -9 -f "[a]stra_camera_node" 2>/dev/null
$C pgrep -fa "[a]stra_camera|[y]dlidar|[r]f2o|[e]kf_node|[y]olo_snapshot|[s]can_timestamped" || echo "stack gestopt (container schoon)"

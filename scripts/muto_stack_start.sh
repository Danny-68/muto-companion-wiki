#!/bin/bash
# muto_stack_start.sh -- start de ROS2-stack in de humble_run-container (zie muto_stack_restart_bugs_2026-09-27).
# Start GEEN beweging: alleen camera, LiDAR, odometrie, EKF en de YOLO-sender. mutod (systemd) en de Jetson-YOLO-server
# moeten al draaien. Stoppen:  /home/pi/muto_stack_stop.sh
#   muto_stack_start.sh        volledig (camera + YOLO-sender)
#   muto_stack_start.sh min    alleen LiDAR + odometrie + EKF (genoeg om te lopen; geen camera/Jetson nodig)
set -u
MIN=0; [ "${1:-}" = "min" ] && MIN=1
SRC="source /opt/ros/humble/setup.bash && source /root/yahboomcar_ros2_ws/software/library_ws_humble/install/setup.bash && source /root/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash"
C="docker exec humble_run"

run() {   # run <logbestand> <commando>   (in de container, op de achtergrond)
    docker exec -d humble_run bash -c "$SRC && cd /root && exec $2 > /tmp/$1.log 2>&1"
}

systemctl is-active --quiet mutod || { echo "FOUT: mutod draait niet"; exit 1; }
if $C pgrep -f "[a]stra_camera_node|[y]dlidar_ros2_driver_node|[r]f2o_laser_odometry_node" >/dev/null; then
    echo "FOUT: er draaien al stack-nodes; eerst muto_stack_stop.sh"; exit 1
fi
[ $MIN = 1 ] || lsusb | grep -q 2bc5:060f || { echo "FOUT: camera-diepte (2bc5:060f) ontbreekt: camerakabel er even uit en weer in"; exit 1; }
[ -e /dev/rplidar ] || { echo "FOUT: /dev/rplidar ontbreekt"; exit 1; }
LIDAR_PORT=$(readlink -f /dev/rplidar)

echo "1/8 udev-database naar container"
$C mkdir -p /run/udev/data && docker cp /run/udev/data/. humble_run:/run/udev/data/

echo "2/8 camera (astra)"
[ $MIN = 1 ] && echo "   (overgeslagen: min)" || run stack_astra "ros2 launch astra_camera astro_pro_plus.launch.xml uvc_product_id:=0x050f depth_registration:=true"

echo "3/8 LiDAR op $LIDAR_PORT"
run stack_lidar "ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args -p port:=$LIDAR_PORT -p baudrate:=512000 -p lidar_type:=0 -p sample_rate:=20 -p range_max:=30.0 -p range_min:=0.05 -p frame_id:=laser -p auto_reconnect:=true"

echo "4/8 statische transform base_link -> laser"
run stack_tf "ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.02 --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id laser"

echo "5/8 scan-timestamps"
run stack_scan "python3 /root/scan_timestamped.py"

echo "6/8 rf2o-odometrie"
cat > /tmp/rf2o_params.yaml <<'EOF'
/**:
  ros__parameters:
    laser_scan_topic: /scan_fixed
    odom_topic: /odom
    publish_tf: true
    base_frame_id: base_link
    odom_frame_id: odom
    init_pose_from_topic: ''
    freq: 10.0
EOF
docker cp /tmp/rf2o_params.yaml humble_run:/tmp/rf2o_params.yaml
run stack_rf2o "ros2 run rf2o_laser_odometry rf2o_laser_odometry_node --ros-args --params-file /tmp/rf2o_params.yaml"

echo "7/8 EKF"
run stack_ekf "ros2 run robot_localization ekf_node --ros-args --params-file /root/ekf_config.yaml -r /odometry/filtered:=/odom_fused"

if [ $MIN = 1 ]; then sleep 6; echo "8/8 YOLO-sender: overgeslagen (min)"; else
echo "wacht 15 s tot de camera stroomt..."
sleep 15
echo "8/8 YOLO-sender (naar de Jetson)"
run stack_yolo "python3 yolo_snapshot_sender.py --interval 5"
fi
echo "klaar: logs in de container onder /tmp/stack_*.log"

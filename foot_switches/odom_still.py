import rclpy, time, math
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node('odom_still'); d = {'/odom': [], '/odom_fused': []}
for t in d: n.create_subscription(Odometry, t, lambda m, t=t: d[t].append((m.pose.pose.position.x, m.pose.pose.position.y)), 10)
end = time.time() + 15
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
for t, v in d.items():
    if v: print(f"{t} (robot staat stil, 15 s): verschuiving {math.hypot(v[-1][0]-v[0][0], v[-1][1]-v[0][1]):.3f} m, grootste uitslag {max(math.hypot(x-v[0][0], y-v[0][1]) for x, y in v):.3f} m, n={len(v)}")

std_msgs/Header header
string direction       # front, back, left, right (approximate IMU residual)
float32 intensity      # dimensionless, 1.0 means a threshold was reached
string kind            # impact or stall
bool expected_dock     # true only for enabled reverse docking contact
float32 acceleration   # residual magnitude after gravity removal, m/s^2
float32 jerk           # acceleration derivative magnitude, m/s^3
float32 gyro_delta     # gyro change between IMU samples, rad/s
float32 commanded_speed
float32 wheel_speed

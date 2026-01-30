'''
ROS 2 Node for Sensor Fusion between IMU and Depth Sensor Data using Kalman Filter

'''

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from std_msgs.msg import Float32 

def stamp_2_sec(stamp):
    ''' Convert ROS 2 time stamp to float seconds '''
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9

def depth_to_vz_meas(depth_curr: float, depth_prev: float, dt: float) -> float:
    ''' 
    Convert depth change to vertical velocity measurement (vz)

    Frames
      depth: positive down
      vz : positive up (body ENU z is +up)
    '''
    if dt <= 0.0:
        return 0.0
    return -(depth_curr - depth_prev) / dt






class FusedDataNode(Node):
    '''
    ROS 2 Node for Sensor Fusion between IMU and Depth Sensor Data using Kalman Filter
    Single-state Kalman filter on vertical motion

    Subscribers:
      /imu/data          - sensor_msgs/Imu
      /depth             - std_msgs/Float32
    
    Publisher:
      /vertical_velocity - std_msgs/Float32
    
    '''
    def __init__(self):
        super().__init__('fused_data_node')

        # --- Topics Parameters ---
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('depth_topic', '/depth')
        self.declare_parameter('fused_vz_topic', '/vertical_velocity')

        # --- Filter Parameters ---
        self.declare_parameter('x0', 0.0)  # Initial state
        self.declare_parameter('p0', 1.0)  # Initial estimation error covariance
        self.declare_parameter('accel_noise_var', 0.5) # Q Process noise variance (acceleration) in (m/s^2)^2
        self.declare_parameter('depth_noise_var', 0.25) # R vz meas variance in (m/s)^2

        # --- Robostness Parameters ---
        self.declare_parameter('min_dt', 1e-3) # minimum dt between measurements
        self.declare_parameter('max_dt', 1.0)  # maximum dt between measurements

        # ROS 2 Topic names, Subscribers and Publishers
        self.imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        self.depth_topic = self.get_parameter('depth_topic').get_parameter_value().string_value
        self.fused_vz_topic = self.get_parameter('fused_vz_topic').get_parameter_value().string_value   

        self.imu_subscriber = self.create_subscription(
            Imu,
            self.imu_topic,
            self.imu_callback,
            10
        ) # create imu data subscriber

        self.depth_subscriber = self.create_subscription(
            Float32,
            self.depth_topic,
            self.depth_callback,
            10
        ) # create depth data subscriber

        self.fused_vz_publisher = self.create_publisher(
            Float32,
            self.fused_vz_topic,
            10
        ) # create publisher for fused vertical velocity

        # --- KF state ---
        self.x = float(self.get_parameter('x0').value) # vz estimate
        self.P = float(self.get_parameter('p0').value) # estimation error covariance

        # --- timers and last values ---
        self.last_imu_t = None
        self.last_depth_t = None
        self.last_depth = None

        self.get_logger().info(f"running FusedDataNode: imu_topic={self.imu_topic}, depth_topic={self.depth_topic}, fused_vz_topic={self.fused_vz_topic}")

    def imu_callback(self, msg):
        ''' Kalman filter prediction step using IMU z-acceleration data '''
        t = stamp_2_sec(msg.header.stamp)

        if self.last_imu_t is None: # check for first message
            self.last_imu_t = t
            return  
        
        dt = t - self.last_imu_t
        self.last_imu_t = t

        min_dt = float(self.get_parameter('min_dt').value)
        max_dt = float(self.get_parameter('max_dt').value)
        if dt < min_dt or dt > max_dt:
            self.get_logger().warn(f"imu dt={dt} out of bounds [{min_dt}, {max_dt}], skipping prediction step")
            return
        
        az = float(msg.linear_acceleration.z) # z-axis acceleration

        Q = float(self.get_parameter('accel_noise_var').value)

        # Prediction step
        self.x = self.x + az * dt  # compute new vz esimate
        self.P = self.P + Q * dt * dt  # update estimation error covariance

        self.publish_vz(self.x) # publish updated vz estimate


    def depth_callback(self, msg):
        ''' Kalman filter step using depth sensor data vz measurement'''
        depth = float(msg.data)
        t = self.get_clock().now().nanoseconds * 1e-9 # receipt time

        if self.last_depth is None: # check for first message
            self.last_depth = depth
            self.last_depth_t = t
            return
        
        prev_depth = self.last_depth
        prev_t = self.last_depth_t
        dt = t - prev_t # calculate dt since last depth measurement

        min_dt = float(self.get_parameter('min_dt').value)
        max_dt = float(self.get_parameter('max_dt').value)
        if dt < min_dt or dt > max_dt:
            self.get_logger().warn(f"depth dt={dt} out of bounds [{min_dt}, {max_dt}], skipping update step")
            self.last_depth = depth
            self.last_depth_t = t
            return
        


        z_rate = depth_to_vz_meas(depth, prev_depth, dt) # compute vz measurement (vz +up ; depth sensor +down)

        # update stored variables
        self.last_depth = depth
        self.last_depth_t = t

        R = float(self.get_parameter('depth_noise_var').value)

        # Update step
        S = self.P + R # innovation covariance
        if S <= 0.0:
            return
        
        K = self.P / S # Kalman gain
        self.x = self.x + K * (z_rate -self.x)
        self.P = (1.0 - K) * self.P

        self.publish_vz(self.x) # publish updated vz estimate

    def publish_vz(self, vz: float):
        ''' Publish fused vertical velocity as Float32 message'''
        msg = Float32()
        msg.data = vz
        self.fused_vz_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)    
    fused_data = FusedDataNode()
    rclpy.spin(fused_data)
    fused_data.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
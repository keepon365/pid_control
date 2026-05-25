import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Float64
import time


class RobotModel:
    def __init__(self):
        self.m = 10.0
        self.kv = 1.0
        self.f = 1.0
        self.depth = 0.0
        self.velocity = 0.0
        self.acceleration = 0.0

    def update(self, force, dt):

        if self.velocity > 0:
            drag = self.kv * self.velocity + self.f
        elif self.velocity < 0:
            drag = self.kv * self.velocity - self.f
        else:
            drag = 0.0

        self.acceleration = (force - drag) / self.m
        self.velocity += self.acceleration * dt
        self.depth += self.velocity * dt


        return float(self.depth), float(self.velocity)



class PID:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, setpoint, measurement, dt):
        error = setpoint - measurement
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.prev_error = error


        output = max(-50.0, min(50.0, output))
        return output



class PIDSimulator(Node):
    def __init__(self):
        super().__init__('pid_simulator')
        self.sub_params = self.create_subscription(
            Float64MultiArray,
            '/pid_params',
            self.params_callback,
            10
        )
        self.pub_depth = self.create_publisher(Float64, '/current_depth', 10)

        self.robot = RobotModel()
        self.pid = PID(kp=0.0, ki=0.0, kd=0.0)
        self.target_depth = 0.0

        self.timer = self.create_timer(0.02, self.control_loop)
        self.last_time = self.get_clock().now()

        self.get_logger().info("PID Simulator started. Publish /pid_params to control.")

    def params_callback(self, msg):
        if len(msg.data) != 4:
            self.get_logger().warn("Expected 4 values: [kp, ki, kd, target]")
            return
        kp, ki, kd, target = msg.data
        self.pid.kp = kp
        self.pid.ki = ki
        self.pid.kd = kd
        self.target_depth = target
        self.get_logger().info(f"New params: Kp={kp:.2f}, Ki={ki:.3f}, Kd={kd:.2f}, Target={target:.1f}m")

                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           nmmmmmmmmmmmmmmmmmm变
        self.pid.integral = 0.0
        self.pid.prev_error = 0.0

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt <= 0 or dt > 0.1:
            return

        current_depth = self.robot.depth
        force = self.pid.compute(self.target_depth, current_depth, dt)
        new_depth, _ = self.robot.update(force, dt)

        
        depth_msg = Float64()
        depth_msg.data = float(new_depth)
        self.pub_depth.publish(depth_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PIDSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

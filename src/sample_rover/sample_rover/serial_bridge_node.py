import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import time

class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')

        # ROS 2 Parameters (configurable USB port and baud rate)
        self.declare_parameter('port', '/dev/ttyUSB0')
        
        self.declare_parameter('baudrate', 115200)

        port = self.get_parameter('port').get_parameter_value().string_value
        baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value

        # Open Serial Connection
        try:
            self.ser = serial.Serial(port, baudrate, timeout=1.0)
            time.sleep(2.0)  # Wait for Arduino auto-reset
            self.get_logger().info(f"Connected to Arduino on {port} at {baudrate} baud.")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to open serial port {port}: {e}")
            self.ser = None

        # Subscribe to /cmd_vel
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        # Rover physical specs (in meters)
        self.wheel_base = 0.20   # Distance between left and right wheels
        self.max_pwm = 255       # Maximum motor PWM value

    def cmd_vel_callback(self, msg: Twist):
        if self.ser is None or not self.ser.is_open:
            return

        linear_x = msg.linear.x    # m/s
        angular_z = msg.angular.z  # rad/s

        # Differential Drive Kinematics
        # Left and Right wheel velocities (m/s)
        v_left = linear_x - (angular_z * self.wheel_base / 2.0)
        v_right = linear_x + (angular_z * self.wheel_base / 2.0)

        # Map velocity to PWM (-255 to 255)
        # Assuming max speed of 0.5 m/s corresponds to max PWM (255)
        max_speed = 0.5
        pwm_left = int((v_left / max_speed) * self.max_pwm)
        pwm_right = int((v_right / max_speed) * self.max_pwm)

        # Clamp PWM to bounds [-255, 255]
        pwm_left = max(-self.max_pwm, min(self.max_pwm, pwm_left))
        pwm_right = max(-self.max_pwm, min(self.max_pwm, pwm_right))

        # Format command string: "L:,R:\n"
        command_str = f"L:{pwm_left},R:{pwm_right}\n"

        # Send over USB Serial
        try:
            self.ser.write(command_str.encode('utf-8'))
            self.get_logger().info(f"Sent: {command_str.strip()}")
        except serial.SerialException as e:
            self.get_logger().error(f"Serial write error: {e}")

    def destroy_node(self):
        if self.ser and self.ser.is_open:
            # Send stop command before shutting down
            self.ser.write(b"L:0,R:0\n")
            self.ser.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
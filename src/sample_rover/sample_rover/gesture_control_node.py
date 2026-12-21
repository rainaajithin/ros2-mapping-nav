import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

import cv2
import mediapipe as mp

class GestureControlNode(Node):
    def __init__(self):
        super().__init__('gesture_control_node')
        
        # Publisher to send velocity commands to the rover
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # MediaPipe Hand Detector Setup
        self.mp_hands = mp.solutions.hands
        self.mp_drawing = mp.solutions.drawing_utils
        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.7
        )

        # Webcam Setup
        self.cap = cv2.VideoCapture(0)
        self.tip_ids = [4, 8, 12, 16, 20]
        self.pip_ids = [2, 6, 10, 14, 18]

        # Timer running at ~30 FPS
        self.timer = self.create_timer(0.033, self.process_frame)
        self.get_logger().info("Gesture Control Node initialized. Publishing to /cmd_vel")

    def process_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            return

        frame = cv2.flip(frame, 1)
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = self.hands.process(rgb_frame)

        finger_count = 0

        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                self.mp_drawing.draw_landmarks(
                    frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS
                )

                landmarks = hand_landmarks.landmark
                fingers_open = []

                # Thumb detection
                if landmarks[self.tip_ids[0]].x < landmarks[self.tip_ids[0] - 1].x:
                    fingers_open.append(1)
                else:
                    fingers_open.append(0)

                # Four fingers detection
                for i in range(1, 5):
                    if landmarks[self.tip_ids[i]].y < landmarks[self.pip_ids[i]].y:
                        fingers_open.append(1)
                    else:
                        fingers_open.append(0)

                finger_count = sum(fingers_open)

        # Build ROS 2 Twist Message
        cmd = Twist()
        command_text = "STOP / IDLE"

        if finger_count == 1:
            cmd.linear.x = 0.2    # Move Forward at 0.2 m/s
            command_text = "MOVE FORWARD"
        elif finger_count == 2:
            cmd.linear.x = -0.2   # Move Backward at -0.2 m/s
            command_text = "MOVE BACKWARD"
        elif finger_count == 3:
            cmd.angular.z = 0.5   # Turn Left at 0.5 rad/s
            command_text = "TURN LEFT"
        elif finger_count == 4:
            cmd.angular.z = -0.5  # Turn Right at -0.5 rad/s
            command_text = "TURN RIGHT"
        elif finger_count == 5:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            command_text = "STOP"

        # Publish command to /cmd_vel
        self.cmd_vel_pub.publish(cmd)

        # Visual Overlay
        cv2.putText(frame, f"Fingers: {finger_count}", (30, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
        cv2.putText(frame, f"Command: {command_text}", (30, 110),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 0, 0), 2)

        cv2.imshow("ROS 2 Gesture Control", frame)
        cv2.waitKey(1)

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = GestureControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
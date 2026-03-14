import time
import cv2
import numpy as np
import RPi.GPIO as GPIO
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from irobot_create_msgs.action import NavigateToPosition, Undock
from irobot_create_msgs.srv import ResetPose

from PIL import Image, ImageOps
from picamera2 import Picamera2

try:
    from tensorflow.keras.models import load_model
except ImportError:
    from keras.models import load_model


# =========================================================
# SETTINGS
# =========================================================
SHOW_CAMERA_WINDOW = False
SCAN_FRAMES = 10

np.set_printoptions(suppress=True)

# =========================================================
# EDIT THESE ON DEMO DAY IF NEEDED
# Pose format: (x, y, qz, qw)
# =========================================================
PICKUP_LOCATIONS = {
    'L1': [(-1.10, 0.0, 0.0, 1.0), (-1.10, -0.70, -0.707, 0.707)],
    'L2': [(-2.05, 0.0, 0.0, 1.0), (-2.05, -0.70, -0.707, 0.707)],
}

DROPOFF_LOCATIONS = {
    'R1': [(-1.07, 0.0, 0.0, 1.0), (-1.07, 0.95, 0.707, 0.707)],
    'R2': [(-2.0, 0.0, 0.0, 1.0), (-2.0, 0.95, 0.707, 0.707)],
}

CHARACTER_TO_DROPOFF = {
    'dustin': 'R2',
    'will':   'R1',
}


# =========================================================
# GRIPPER PIN CONFIG
# =========================================================
ENA1 = 33
IN1_1 = 35
IN2_1 = 37

ENA2 = 32
IN1_2 = 36
IN2_2 = 38

PWM_FREQ = 35
ARM_SPEED = 35
CLAW_SPEED = 45

ARM_UP_TIME = 0.7
ARM_DOWN_TIME = 0.09
ARM_START_DOWN_TIME = 0.4
CLAW_TIME = 0.8


# =========================================================
# GRIPPER SETUP
# =========================================================
GPIO.setmode(GPIO.BOARD)
GPIO.setup(ENA1, GPIO.OUT)
GPIO.setup(IN1_1, GPIO.OUT)
GPIO.setup(IN2_1, GPIO.OUT)
GPIO.setup(ENA2, GPIO.OUT)
GPIO.setup(IN1_2, GPIO.OUT)
GPIO.setup(IN2_2, GPIO.OUT)

motor1 = GPIO.PWM(ENA1, PWM_FREQ)
motor2 = GPIO.PWM(ENA2, PWM_FREQ)
motor1.start(0)
motor2.start(0)


# =========================================================
# GRIPPER FUNCTIONS
# =========================================================
def close_claw():
    print("Closing claw...")
    GPIO.output(IN1_2, GPIO.LOW)
    GPIO.output(IN2_2, GPIO.HIGH)
    motor2.ChangeDutyCycle(CLAW_SPEED)
    time.sleep(CLAW_TIME)
    motor2.ChangeDutyCycle(0)
    print("Claw closed")


def open_claw():
    print("Opening claw...")
    GPIO.output(IN1_2, GPIO.HIGH)
    GPIO.output(IN2_2, GPIO.LOW)
    motor2.ChangeDutyCycle(CLAW_SPEED)
    time.sleep(CLAW_TIME)
    motor2.ChangeDutyCycle(0)
    print("Claw opened")


def arm_up():
    print("Raising arm...")
    GPIO.output(IN1_1, GPIO.LOW)
    GPIO.output(IN2_1, GPIO.HIGH)
    motor1.ChangeDutyCycle(ARM_SPEED)
    time.sleep(ARM_UP_TIME)
    motor1.ChangeDutyCycle(0)
    print("Arm raised")


def arm_down():
    print("Lowering arm...")
    GPIO.output(IN1_1, GPIO.HIGH)
    GPIO.output(IN2_1, GPIO.LOW)
    motor1.ChangeDutyCycle(ARM_SPEED)
    time.sleep(ARM_DOWN_TIME)
    motor1.ChangeDutyCycle(0)
    print("Arm lowered")


def arm_to_ground_start():
    print("Moving arm to ground at startup...")
    GPIO.output(IN1_1, GPIO.HIGH)
    GPIO.output(IN2_1, GPIO.LOW)
    motor1.ChangeDutyCycle(ARM_SPEED)
    time.sleep(ARM_START_DOWN_TIME)
    motor1.ChangeDutyCycle(0)
    print("Arm moved to startup ground position")


def arm_lower_for_pickup():
    print("Lowering arm for pickup...")
    GPIO.output(IN1_1, GPIO.HIGH)
    GPIO.output(IN2_1, GPIO.LOW)
    motor1.ChangeDutyCycle(min(100, ARM_SPEED * 2))
    time.sleep(ARM_DOWN_TIME * 2.5)
    motor1.ChangeDutyCycle(0)
    time.sleep(0.2)
    print("Arm lowered for pickup")


# =========================================================
# ROBOT NODE
# =========================================================
class RobotNode(Node):
    def __init__(self, first_pickup_label):
        super().__init__('robot_node')

        self.cleaned_up = False

        self.phase = 'pickup'          # 'pickup' or 'dropoff'
        self.goal_stage = None         # 'waypoint' or 'final'
        self.current_target_pair = None
        self.current_goal_name = None

        self.scanned_character = None
        self.dropoff_label = None

        self._undock_client = ActionClient(self, Undock, '/undock')
        self._nav_client = ActionClient(self, NavigateToPosition, '/navigate_to_position')
        self.reset_pose_client = self.create_client(ResetPose, '/reset_pose')

        # Multi-object task state
        self.remaining_pickups = ['L1', 'L2']
        self.remaining_dropoffs = ['R1', 'R2']
        self.delivery_count = 0
        self.current_pickup_label = first_pickup_label

        if self.current_pickup_label in self.remaining_pickups:
            pass
        else:
            self.get_logger().error(f"Invalid first pickup label: {self.current_pickup_label}")

        # Load model
        self.model = load_model("keras_model.h5", compile=False)
        with open("labels.txt", "r") as f:
            self.class_names = f.readlines()
        self.get_logger().info("Model loaded.")

        # Camera
        self.picam2 = Picamera2()
        config = self.picam2.create_preview_configuration(
            main={"size": (640, 480), "format": "RGB888"}
        )
        self.picam2.configure(config)
        self.picam2.start()
        time.sleep(1.0)
        self.get_logger().info("Camera ready.")

    # =====================================================
    # SCANNING
    # =====================================================
    def scan_character(self):
        self.get_logger().info("Scanning object...")
        votes = {}

        for i in range(SCAN_FRAMES):
            image = self.picam2.capture_array("main")

            if SHOW_CAMERA_WINDOW:
                cv2.imshow("Live Camera", image)
                cv2.waitKey(1)

            pil_image = Image.fromarray(image)
            pil_image = ImageOps.fit(
                pil_image, (224, 224), Image.Resampling.LANCZOS
            )

            input_image = np.asarray(pil_image, dtype=np.float32)
            input_image = (input_image / 127.5) - 1
            input_image = input_image.reshape(1, 224, 224, 3)

            prediction = self.model.predict(input_image, verbose=0)
            index = int(np.argmax(prediction))
            label = self.class_names[index][2:].strip()
            confidence = float(prediction[0][index])

            self.get_logger().info(
                f"Frame {i+1}: {label} ({confidence * 100:.1f}%)"
            )

            votes[label] = votes.get(label, 0) + 1
            time.sleep(0.1)

        result = max(votes, key=votes.get)
        self.get_logger().info(f"FINAL DETECTED: {result}")
        return result

    # =====================================================
    # RESET POSE
    # =====================================================
    def reset_pose(self):
        self.get_logger().info("Waiting for /reset_pose service...")
        if not self.reset_pose_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/reset_pose service not available.")
            self.cleanup_and_shutdown()
            return False

        request = ResetPose.Request()
        future = self.reset_pose_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is None:
            self.get_logger().error("Reset pose failed.")
            self.cleanup_and_shutdown()
            return False

        self.get_logger().info("Pose reset complete.")
        return True

    # =====================================================
    # UNDOCK
    # =====================================================
    def undock(self):
        self.get_logger().info("Waiting for undock server...")
        self._undock_client.wait_for_server()

        goal_msg = Undock.Goal()
        future = self._undock_client.send_goal_async(
            goal_msg,
            feedback_callback=self.undock_feedback_callback
        )
        future.add_done_callback(self.undock_goal_response_callback)

    def undock_feedback_callback(self, feedback_msg):
        self.get_logger().info(f"Undock feedback: {feedback_msg.feedback}")

    def undock_goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Undock goal rejected.")
            self.cleanup_and_shutdown()
            return

        self.get_logger().info("Undock goal accepted.")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.undock_result_callback)

    def undock_result_callback(self, future):
        self.get_logger().info("Undocking complete.")
        self.start_pickup_sequence(self.current_pickup_label)

    # =====================================================
    # NAVIGATION
    # =====================================================
    def start_pickup_sequence(self, pickup_label):
        self.phase = 'pickup'
        self.goal_stage = 'waypoint'
        self.current_pickup_label = pickup_label
        self.current_target_pair = PICKUP_LOCATIONS[pickup_label]
        self.current_goal_name = pickup_label
        self.get_logger().info(f"Starting pickup sequence for {pickup_label}")
        self.send_next_goal()

    def start_dropoff_sequence(self, dropoff_label):
        self.phase = 'dropoff'
        self.goal_stage = 'waypoint'
        self.dropoff_label = dropoff_label
        self.current_target_pair = DROPOFF_LOCATIONS[dropoff_label]
        self.current_goal_name = dropoff_label
        self.get_logger().info(f"Starting dropoff sequence for {dropoff_label}")
        self.send_next_goal()

    def send_next_goal(self):
        waypoint, final = self.current_target_pair
        self.get_logger().info(
            f"phase={self.phase}, goal_stage={self.goal_stage}, current_goal={self.current_goal_name}"
        )

        if self.goal_stage == 'waypoint':
            self.get_logger().info(
                f"Heading to {self.current_goal_name} waypoint at ({waypoint[0]}, {waypoint[1]})"
            )
            self.send_goal(*waypoint)

        elif self.goal_stage == 'final':
            self.get_logger().info(
                f"Heading to final {self.current_goal_name} position at ({final[0]}, {final[1]})"
            )
            self.send_goal(*final)

        else:
            self.get_logger().error(f"Invalid goal_stage: {self.goal_stage}")
            self.cleanup_and_shutdown()

    def send_goal(self, x, y, oz, ow):
        goal_msg = NavigateToPosition.Goal()
        goal_msg.goal_pose.header.frame_id = 'odom'
        goal_msg.goal_pose.pose.position.x = x
        goal_msg.goal_pose.pose.position.y = y
        goal_msg.goal_pose.pose.position.z = 0.0
        goal_msg.goal_pose.pose.orientation.x = 0.0
        goal_msg.goal_pose.pose.orientation.y = 0.0
        goal_msg.goal_pose.pose.orientation.z = oz
        goal_msg.goal_pose.pose.orientation.w = ow
        goal_msg.achieve_goal_heading = True

        self._nav_client.wait_for_server()

        future = self._nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Navigation goal rejected.")
            self.cleanup_and_shutdown()
            return

        self.get_logger().info("Navigation goal accepted.")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(
            f"Remaining distance: {feedback.remaining_travel_distance:.3f}"
        )

    def get_result_callback(self, future):
        self.get_logger().info(f"Navigation result: {future.result().result}")
        self.get_logger().info(
            f"Result callback with phase={self.phase}, goal_stage={self.goal_stage}"
        )

        if self.goal_stage == 'waypoint':
            self.get_logger().info("Reached waypoint. Now heading to final position.")
            self.goal_stage = 'final'
            self.send_next_goal()
            return

        if self.goal_stage == 'final':
            self.get_logger().info("Reached final position.")

            if self.phase == 'pickup':
                self.handle_pickup()
            elif self.phase == 'dropoff':
                self.handle_dropoff()
            return

        self.get_logger().error(
            f"Unexpected goal_stage in result callback: {self.goal_stage}"
        )
        self.cleanup_and_shutdown()

    # =====================================================
    # PICKUP / DROPOFF
    # =====================================================
    def handle_pickup(self):
        self.get_logger().info(f"Reached pickup location {self.current_pickup_label}.")

        detected = self.scan_character().strip().lower()
        self.scanned_character = detected

        if self.delivery_count == 0:
            if detected in CHARACTER_TO_DROPOFF:
                chosen_dropoff = CHARACTER_TO_DROPOFF[detected]
            else:
                self.get_logger().warn(
                    f"Unknown character '{detected}'. Defaulting first dropoff to R1."
                )
                chosen_dropoff = 'R1'
        else:
            # second toy goes to the only remaining dropoff
            if len(self.remaining_dropoffs) != 1:
                self.get_logger().error(
                    f"Expected exactly 1 remaining dropoff, found {self.remaining_dropoffs}"
                )
                self.cleanup_and_shutdown()
                return
            chosen_dropoff = self.remaining_dropoffs[0]

        self.dropoff_label = chosen_dropoff

        self.get_logger().info(
            f"Scanned: {detected} → dropping off at {self.dropoff_label}"
        )

        arm_lower_for_pickup()
        close_claw()
        arm_up()

        self.start_dropoff_sequence(self.dropoff_label)

    def handle_dropoff(self):
        just_finished_dropoff = self.dropoff_label
        just_finished_pickup = self.current_pickup_label

        self.get_logger().info(f"Reached dropoff location {just_finished_dropoff}.")

        arm_down()
        open_claw()
        time.sleep(0.2)
        print("Raising arm...")
        GPIO.output(IN1_1, GPIO.LOW)
        GPIO.output(IN2_1, GPIO.HIGH)
        motor1.ChangeDutyCycle(ARM_SPEED*0.85)
        time.sleep(ARM_UP_TIME*0.4)
        motor1.ChangeDutyCycle(0)
        print("Arm raised")
        

        self.delivery_count += 1

        if just_finished_pickup in self.remaining_pickups:
            self.remaining_pickups.remove(just_finished_pickup)

        if just_finished_dropoff in self.remaining_dropoffs:
            self.remaining_dropoffs.remove(just_finished_dropoff)

        self.get_logger().info(
            f"Delivery {self.delivery_count} complete. Remaining pickups: {self.remaining_pickups}, "
            f"remaining dropoffs: {self.remaining_dropoffs}"
        )

        if self.delivery_count >= 2:
            self.get_logger().info("Both toys delivered. Mission complete.")
            self.cleanup_and_shutdown()
            return

        if len(self.remaining_pickups) != 1:
            self.get_logger().error(
                f"Expected exactly 1 remaining pickup, found {self.remaining_pickups}"
            )
            self.cleanup_and_shutdown()
            return

        if len(self.remaining_dropoffs) != 1:
            self.get_logger().error(
                f"Expected exactly 1 remaining dropoff, found {self.remaining_dropoffs}"
            )
            self.cleanup_and_shutdown()
            return

        next_pickup = self.remaining_pickups[0]
        self.get_logger().info(
            f"Now going to second pickup at {next_pickup}, then it will be dropped at {self.remaining_dropoffs[0]}"
        )
        self.start_pickup_sequence(next_pickup)

    # =====================================================
    # CLEANUP
    # =====================================================
    def cleanup_and_shutdown(self):
        if self.cleaned_up:
            return
        self.cleaned_up = True

        try:
            if SHOW_CAMERA_WINDOW:
                cv2.destroyAllWindows()
        except Exception:
            pass

        try:
            self.picam2.stop()
        except Exception:
            pass

        try:
            motor1.stop()
            motor2.stop()
        except Exception:
            pass

        try:
            GPIO.cleanup()
        except Exception:
            pass

        try:
            self.destroy_node()
        except Exception:
            pass

        if rclpy.ok():
            rclpy.shutdown()


# =========================================================
# MAIN
# =========================================================
def main(args=None):
    first_pickup_location = None
    while first_pickup_location not in ['L1', 'L2']:
        first_pickup_location = input("Enter FIRST pickup location (L1 or L2): ").strip().upper()
        if first_pickup_location not in ['L1', 'L2']:
            print("Invalid input. Please enter L1 or L2.")

    rclpy.init(args=args)
    robot = RobotNode(first_pickup_location)

    try:
        if robot.reset_pose():
            # arm_to_ground_start()
            robot.undock()
            rclpy.spin(robot)
    except KeyboardInterrupt:
        robot.cleanup_and_shutdown()


if __name__ == '__main__':
    main()
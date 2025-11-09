# In aura_core/node_logic.py

import rclpy
from rclpy.node import Node
# Import your custom messages
# from aura_interfaces.msg import FlightCommand, AiDetection
# from px4_msgs.msg import VehicleOdometry

# --- Import your logic modules ---
# We will create these "stub" files in the next step
from .modules.survey_planner import SurveyPlanner
from .modules.detection_handler import DetectionHandler
from .modules.flight_commander import FlightCommandGenerator


class AuraLogicNode(Node):
    def __init__(self):
        super().__init__('aura_logic_node')
        self.get_logger().info("Aura Logic Node starting...")

        # --- 1. Internal State ---
        self.latest_telemetry = None  # Stores the latest VehicleOdometry
        self.latest_detections = []   # Stores detections from the AI node
        
        # Define states for the state machine
        self.STATE_IDLE = 0
        self.STATE_SURVEYING = 1
        self.STATE_INVESTIGATING = 2
        self.STATE_FAILSAFE = 3
        self.current_state = self.STATE_IDLE

        # --- 2. Logic Modules ---
        # Initialize your helper classes
        self.survey_planner = SurveyPlanner(self.get_logger())
        self.detection_handler = DetectionHandler(self.get_logger())
        self.flight_commander = FlightCommandGenerator(self.get_logger())

        # --- 3. ROS 2 Publishers ---
        # self.flight_command_pub = self.create_publisher(FlightCommand, '/aura/flight_command', 10)
        # self.logic_detection_pub = self.create_publisher(YourDetectionMsg, '/aura/logic/detection', 10)

        # --- 4. ROS 2 Subscribers ---
        # self.telem_sub = self.create_subscription(
        #     VehicleOdometry,
        #     '/fmu/out/vehicle_odometry',
        #     self.telemetry_callback,
        #     10)
        
        # self.ai_sub = self.create_subscription(
        #     AiDetection,
        #     '/aura/ai/detections',
        #     self.ai_detection_callback,
        #     10)

        # --- 5. Main Decision Loop Timer ---
        self.loop_rate = 10.0  # Hz
        self.timer = self.create_timer(1.0 / self.loop_rate, self.decision_loop)
        
        self.get_logger().info("Node initialized. Waiting for telemetry...")

    # --- Subscriber Callbacks (Store Data Only) ---

    def telemetry_callback(self, msg):
        """Callback to store the latest vehicle telemetry."""
        self.latest_telemetry = msg
        # We can set the state to SURVEYING once we are armed and in the air
        # For now, let's just set it to IDLE to start
        if self.current_state == self.STATE_IDLE:
             self.current_state = self.STATE_SURVEYING # Or wait for an 'arm' command

    def ai_detection_callback(self, msg):
        """Callback to store the latest AI detections."""
        self.latest_detections = msg.detections

    # --- Main Decision Loop (Do All Thinking) ---

    def decision_loop(self):
        """
        The main "brain" of the drone. Runs at a fixed rate.
        This is your state machine.
        """
        
        # --- Guard Clause: Wait for telemetry ---
        if self.latest_telemetry is None:
            self.get_logger().warn("No telemetry received yet. Skipping loop.", throttle_duration_sec=5)
            return

        # --- 1. Failsafe Check (Highest Priority) ---
        # if failsafe_condition:
        #    self.current_state = self.STATE_FAILSAFE

        # --- 2. State Machine Logic ---
        
        if self.current_state == self.STATE_SURVEYING:
            # Check for new detections
            if self.detection_handler.has_new_target(self.latest_detections):
                self.current_state = self.STATE_INVESTIGATING
            else:
                # Get the next waypoint from the planner
                waypoint = self.survey_planner.get_next_waypoint(self.latest_telemetry)
                # Generate a command to move to that waypoint
                command = self.flight_commander.generate_move_command(waypoint)
                # self.flight_command_pub.publish(command)
                self.get_logger().info(f"Surveying: Moving to {waypoint}")

        elif self.current_state == self.STATE_INVESTIGATING:
            # Process the detection
            processed_target = self.detection_handler.process_target(self.latest_detections, self.latest_telemetry)
            # self.logic_detection_pub.publish(processed_target) # Forward to ground
            
            # Generate a command to hover or orbit the target
            command = self.flight_commander.generate_hover_command(processed_target.gps_location)
            # self.flight_command_pub.publish(command)
            self.get_logger().info(f"Investigating: Hovering at {processed_target.gps_location}")

            # Add logic to return to survey (e.g., after a timer)
            # if self.detection_handler.is_investigation_complete():
            #    self.current_state = self.STATE_SURVEYING

        elif self.current_state == self.STATE_FAILSAFE:
            command = self.flight_commander.generate_emergency_land_command()
            # self.flight_command_pub.publish(command)
            self.get_logger().error("Failsafe triggered: Landing!")

        # Clear detections after processing them for this loop
        self.latest_detections = []


def main(args=None):
    rclpy.init(args=args)
    logic_node = AuraLogicNode()
    try:
        rclpy.spin(logic_node)
    except KeyboardInterrupt:
        pass
    finally:
        logic_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

#!/usr/bin/env python3

"""
ArUco Marker Autonomous Landing with Direct Flight
====================================================
This node handles autonomous landing on ArUco markers selected in RViz.
The drone flies directly to the marker location without obstacle avoidance,
then performs precision landing using visual tracking.

Flight Sequence:
1. Rise to survey altitude (if needed)
2. Fly directly to position above the ArUco marker
3. Search for the marker visually
4. Either perform precision landing (if marker detected) or blind landing
"""

import rospy
import actionlib
from actionlib_msgs.msg import GoalStatus
from math import atan2

from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker

from spar_msgs.msg import FlightMotionAction, FlightMotionGoal


class ArUcoLanding:
    def __init__(self):
        """Initialize the ArUco landing system with all necessary parameters and connections."""
        rospy.init_node('aruco_landing', anonymous=True)
        
        # ============================================================================
        # CONFIGURATION PARAMETERS
        # ============================================================================
        # These parameters control the landing behavior and can be set via launch file
        
        self.survey_altitude = rospy.get_param("survey_altitude", 2.0)  
        # Altitude at which drone flies to target position before descending
        
        self.landing_speed = rospy.get_param("landing_speed", 0.1)  
        # Vertical descent speed during landing (m/s)
        
        self.centering_speed = rospy.get_param("centering_speed", 0.1)  
        # Horizontal speed when centering over marker (m/s)
        
        self.position_accuracy = rospy.get_param("position_accuracy", 0.1)  
        # How close drone needs to get to waypoint before considering it reached (meters)
        
        self.yaw_accuracy = rospy.get_param("~yaw_accuracy", 0.2)  
        # How close drone heading needs to be to target heading (radians)
        
        self.final_landing_height = 0.75  
        # Height at which final precision centering occurs before touchdown (meters)
        
        self.aruco_timeout = 10.0  
        # How long to wait for ArUco detection before performing blind landing (seconds)
        
        # ============================================================================
        # STATE MANAGEMENT VARIABLES
        # ============================================================================
        # These track the current state of the landing operation
        
        self.is_landing = False  
        # Flag indicating whether landing sequence is currently active
        
        self.target_marker_id = None  
        # ID of the ArUco marker we're trying to land on
        
        self.target_position = None  
        # Last known position of target marker (updated during landing)
        
        self.current_position = Point()  
        # Current position of drone (updated continuously from MAVROS)
        
        self.current_yaw = 0.0  
        # Current heading of drone in radians (updated continuously)
        
        self.last_aruco_detection_time = None  
        # Timestamp of last ArUco detection (for timeout checking)
        
        self.aruco_detected_at_target = False  
        # Flag indicating whether we've detected the target marker
        
        # ============================================================================
        # SPAR ACTION CLIENT SETUP
        # ============================================================================
        # SPAR is the flight control interface - we send waypoints and commands to it
        
        action_ns = rospy.get_param("~action_topic", 'spar/flight')
        self.spar_client = actionlib.SimpleActionClient(action_ns, FlightMotionAction)
        
        rospy.loginfo("Waiting for SPAR action server...")
        self.spar_client.wait_for_server()  # Block until SPAR is ready
        rospy.loginfo("✓ SPAR action server connected")
        
        # ============================================================================
        # ROS PUBLISHERS
        # ============================================================================
        # These publish information about the landing operation for monitoring/visualization
        
        self.pub_path = rospy.Publisher(
            '/aruco_landing/path', 
            Path, 
            queue_size=1, 
            latch=True  # Latch means new subscribers get the last published message
        )
        # Publishes the planned flight path for visualization in RViz
        
        self.pub_status = rospy.Publisher(
            '/aruco_landing/status', 
            String, 
            queue_size=1
        )
        # Publishes human-readable status updates (e.g., "LANDING", "SEARCHING")
        
        self.pub_target_marker = rospy.Publisher(
            '/aruco_landing/target_marker', 
            Marker, 
            queue_size=1, 
            latch=True
        )
        # Publishes a visual marker in RViz showing the landing target location
        
        # ============================================================================
        # ROS SUBSCRIBERS
        # ============================================================================
        # These receive information from other nodes
        
        self.sub_navigation_target = rospy.Subscriber(
            '/aruco_navigation/target', 
            PoseStamped, 
            self.navigation_target_callback
        )
        # Receives landing target when user clicks on ArUco marker in RViz
        
        self.sub_current_pose = rospy.Subscriber(
            '/mavros/local_position/pose', 
            PoseStamped, 
            self.pose_callback
        )
        # Receives continuous updates of drone's current position from MAVROS
        
        self.sub_aruco_detection = rospy.Subscriber(
            '/aruco_detection/roi', 
            PoseStamped, 
            self.aruco_detection_callback
        )
        # Receives real-time ArUco marker detections from camera during landing
        
        # ============================================================================
        # STARTUP COMPLETE
        # ============================================================================
        rospy.loginfo("="*60)
        rospy.loginfo("ArUco Autonomous Landing System Ready")
        rospy.loginfo(f"Survey altitude: {self.survey_altitude}m")
        rospy.loginfo(f"Landing speed: {self.landing_speed}m/s")
        rospy.loginfo("Direct flight mode - no obstacle avoidance")
        rospy.loginfo("Click on an ArUco marker in RViz to initiate landing sequence")
        rospy.loginfo("="*60)
        
    def pose_callback(self, msg):
        """
        Update current drone position and heading.
        
        This callback is triggered continuously by MAVROS, providing real-time
        position updates. We extract position and convert quaternion to yaw angle.
        
        Args:
            msg (PoseStamped): Current pose from MAVROS local position
        """
        self.current_position = msg.pose.position
        
        # Convert quaternion orientation to yaw angle (rotation around z-axis)
        # Using simplified conversion for yaw from quaternion
        self.current_yaw = 2.0 * atan2(msg.pose.orientation.z, msg.pose.orientation.w)
    
    def aruco_detection_callback(self, msg):
        """
        Handle ArUco marker detection during landing sequence.
        
        When the camera detects an ArUco marker, this callback checks if it's
        our target marker. If so, we update the target position for precision
        centering during descent.
        
        Args:
            msg (PoseStamped): Detected marker pose with ID in frame_id
        """
        # Only process detections when actively landing
        if not self.is_landing:
            return
            
        # Extract marker ID from frame_id (format: "aruco_XXX")
        if msg.header.frame_id.startswith("aruco_"):
            detected_id = msg.header.frame_id.replace("aruco_", "")
            
            # Check if this is the marker we're trying to land on
            if self.target_marker_id and detected_id in self.target_marker_id:
                # Mark that we've found our target
                self.aruco_detected_at_target = True
                self.last_aruco_detection_time = rospy.Time.now()
                
                # Update target position with latest detection
                # This allows us to track the marker even if it moves slightly
                # or our initial position estimate was inaccurate
                self.target_position = Point(
                    x=msg.pose.position.x,
                    y=msg.pose.position.y,
                    z=msg.pose.position.z
                )
    
    def navigation_target_callback(self, msg):
        """
        Handle landing target selection from RViz.
        
        This is triggered when a user clicks on an ArUco marker in RViz.
        We extract the marker ID and position, then initiate the landing sequence.
        
        Args:
            msg (PoseStamped): Target marker pose with ID in frame_id
        """
        # Prevent multiple simultaneous landing attempts
        if self.is_landing:
            rospy.logwarn("Already performing landing sequence - ignoring new target")
            return
        
        # Extract marker ID from frame_id (format: "aruco_XXX")
        if msg.header.frame_id.startswith("aruco_"):
            self.target_marker_id = msg.header.frame_id.replace("aruco_", "")
        else:
            self.target_marker_id = "unknown"
        
        # Store the target position
        self.target_position = msg.pose.position
        
        # Log the landing target details
        rospy.loginfo("="*60)
        rospy.loginfo(f"🎯 Landing target received: ArUco {self.target_marker_id}")
        rospy.loginfo(f"   Position: ({self.target_position.x:.2f}, {self.target_position.y:.2f}, {self.target_position.z:.2f})")
        rospy.loginfo("="*60)
        
        # Visualize the target in RViz as a red cylinder
        self.visualize_target()
        
        # Begin the autonomous landing sequence
        self.execute_landing_sequence()
    
    def visualize_target(self):
        """
        Publish target marker visualization for RViz.
        
        Creates a red cylinder marker at the landing target location,
        allowing operators to see exactly where the drone intends to land.
        """
        marker = Marker()
        marker.header.frame_id = "map"  # Use global map frame
        marker.header.stamp = rospy.Time.now()
        marker.ns = "landing_target"  # Namespace for this marker
        marker.id = 0  # Unique ID within namespace
        marker.type = Marker.CYLINDER  # Cylinder shape (like a landing pad)
        marker.action = Marker.ADD  # Add or update marker
        
        # Set position to target location
        marker.pose.position = self.target_position
        marker.pose.orientation.w = 1.0  # Default orientation (upright)
        
        # Set size (0.5m diameter, 5cm tall cylinder)
        marker.scale.x = 0.5
        marker.scale.y = 0.5
        marker.scale.z = 0.05
        
        # Set color to semi-transparent red
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.5  # 50% transparency
        
        # Persist indefinitely (until explicitly deleted)
        marker.lifetime = rospy.Duration(0)
        
        self.pub_target_marker.publish(marker)
    
    def execute_landing_sequence(self):
        """
        Execute the complete landing sequence.
        
        This is the main landing state machine that coordinates:
        1. Navigation to position above target
        2. ArUco marker detection
        3. Precision or blind landing
        
        The sequence can be aborted at any point if errors occur.
        """
        self.is_landing = True
        self.publish_status("INITIATING LANDING SEQUENCE")
        
        try:
            # ========================================================================
            # STEP 1: Navigate to position above target at survey altitude
            # ========================================================================
            rospy.loginfo("Step 1: Navigating directly to target at survey altitude...")
            
            # Create start waypoint (current position, but at survey altitude)
            start_wp = [
                self.current_position.x, 
                self.current_position.y, 
                self.survey_altitude,  # Rise to survey altitude
                self.current_yaw  # Maintain current heading
            ]
            
            # Create target waypoint (directly above marker at survey altitude)
            target_wp = [
                self.target_position.x, 
                self.target_position.y, 
                self.survey_altitude,  # Same altitude as start
                0.0  # Face north (0 radians)
            ]
            
            # Get path to target (direct flight - just two waypoints)
            path = self.get_path_to_target(start_wp, target_wp)
            
            # Execute each waypoint in the path
            for i, wp in enumerate(path):
                rospy.loginfo(f"  Waypoint {i+1}/{len(path)}: ({wp[0]:.2f}, {wp[1]:.2f}, {wp[2]:.2f})")
                if not self.send_waypoint(wp):
                    rospy.logerr("Failed to reach waypoint - aborting landing")
                    self.abort_landing()
                    return
            
            rospy.loginfo("✓ Reached position above target")
            
            # ========================================================================
            # STEP 2: Wait for ArUco detection
            # ========================================================================
            rospy.loginfo("Step 2: Looking for ArUco marker...")
            self.publish_status("SEARCHING FOR ARUCO")
            
            # Calculate timeout deadline
            timeout_time = rospy.Time.now() + rospy.Duration(self.aruco_timeout)
            self.aruco_detected_at_target = False
            
            # Wait loop - check for detection until timeout
            while rospy.Time.now() < timeout_time and not self.aruco_detected_at_target:
                rospy.sleep(0.1)  # Check 10 times per second
            
            # ========================================================================
            # STEP 3: Choose landing method based on detection
            # ========================================================================
            if self.aruco_detected_at_target:
                # We can see the marker - use precision landing with visual tracking
                rospy.loginfo(f"✓ ArUco marker {self.target_marker_id} detected")
                self.perform_precision_landing()
            else:
                # No marker visible - land at current position
                rospy.logwarn(f"⚠ No ArUco detection after {self.aruco_timeout}s - performing blind landing")
                self.perform_blind_landing()
                
        except Exception as e:
            rospy.logerr(f"Landing sequence error: {e}")
            self.abort_landing()
    
    def perform_precision_landing(self):
        """
        Perform precision landing with continuous ArUco visual tracking.
        
        This method descends in stages, continuously adjusting horizontal position
        to stay centered over the detected ArUco marker. The drone:
        1. Descends in 20cm increments while centering over marker
        2. Performs final precise centering at 0.75m altitude
        3. Executes final landing
        """
        self.publish_status("PRECISION LANDING")
        rospy.loginfo("Step 3: Performing precision landing with ArUco tracking...")
        
        # Get current height for descent loop
        current_height = self.current_position.z
        
        # ========================================================================
        # Descend while continuously centering on ArUco marker
        # ========================================================================
        while current_height > self.final_landing_height:
            # Only adjust position if we can still see the marker
            if self.aruco_detected_at_target:
                # Create goal to center over marker and descend 20cm
                centering_goal = FlightMotionGoal()
                centering_goal.motion = FlightMotionGoal.MOTION_GOTO
                
                # Move to marker's X,Y position (horizontal centering)
                centering_goal.position.x = self.target_position.x
                centering_goal.position.y = self.target_position.y
                centering_goal.position.z = current_height - 0.2  # Descend 20cm
                centering_goal.yaw = 0.0
                
                # Use slow speeds for precise control
                centering_goal.velocity_horizontal = self.centering_speed
                centering_goal.velocity_vertical = self.landing_speed
                centering_goal.yawrate = 0.3
                
                # Wait for drone to reach position before continuing
                centering_goal.wait_for_convergence = True
                centering_goal.position_radius = self.position_accuracy
                centering_goal.yaw_range = self.yaw_accuracy
                
                # Send command and wait for completion
                self.spar_client.send_goal(centering_goal)
                self.spar_client.wait_for_result(rospy.Duration(5.0))
                
                # Check if centering was successful
                if self.spar_client.get_state() != GoalStatus.SUCCEEDED:
                    rospy.logwarn("Centering adjustment failed")
                
            # Update current height for next iteration
            current_height = self.current_position.z
            rospy.loginfo(f"  Height: {current_height:.2f}m")
        
        # ========================================================================
        # Final precision centering at 0.75m before touchdown
        # ========================================================================
        rospy.loginfo("Step 4: Final centering at 0.75m...")
        if self.aruco_detected_at_target:
            final_centering = FlightMotionGoal()
            final_centering.motion = FlightMotionGoal.MOTION_GOTO
            final_centering.position.x = self.target_position.x
            final_centering.position.y = self.target_position.y
            final_centering.position.z = self.final_landing_height
            final_centering.yaw = 0.0
            
            # Use slow speeds for precise control
            final_centering.velocity_horizontal = self.centering_speed
            final_centering.velocity_vertical = self.landing_speed
            final_centering.yawrate = 0.3
            
            # Wait for convergence with tighter accuracy requirement
            final_centering.wait_for_convergence = True
            final_centering.position_radius = 0.05  # 5cm accuracy for final position
            final_centering.yaw_range = self.yaw_accuracy
            
            # Send command and wait up to 10 seconds
            self.spar_client.send_goal(final_centering)
            self.spar_client.wait_for_result(rospy.Duration(10.0))
        
        # ========================================================================
        # Execute final landing
        # ========================================================================
        rospy.loginfo("Step 5: Landing...")
        self.publish_status("LANDING")
        
        # Create landing command (SPAR will descend until ground contact)
        land_goal = FlightMotionGoal()
        land_goal.motion = FlightMotionGoal.MOTION_LAND
        land_goal.velocity_vertical = self.landing_speed
        # Note: LAND command only needs motion type and descent speed
        # SPAR handles all other aspects of landing
        
        # Send landing command and wait for completion
        self.spar_client.send_goal(land_goal)
        self.spar_client.wait_for_result()
        
        # Check landing result
        if self.spar_client.get_state() == GoalStatus.SUCCEEDED:
            rospy.loginfo("✓ Landing complete!")
            self.publish_status("LANDED")
        else:
            rospy.logerr("Landing failed")
            self.publish_status("LANDING FAILED")
        
        self.is_landing = False
    
    def perform_blind_landing(self):
        """
        Perform landing without ArUco visual guidance.
        
        This is used when the ArUco marker cannot be detected (poor lighting,
        marker occlusion, etc.). The drone simply descends straight down from
        its current position.
        """
        self.publish_status("BLIND LANDING")
        rospy.loginfo("Step 3: Performing blind landing...")
        
        # Create landing command (descend straight down)
        land_goal = FlightMotionGoal()
        land_goal.motion = FlightMotionGoal.MOTION_LAND
        land_goal.velocity_vertical = self.landing_speed
        # Note: LAND command only needs motion type and descent speed
        
        # Send landing command and wait for completion
        self.spar_client.send_goal(land_goal)
        self.spar_client.wait_for_result()
        
        # Check landing result
        if self.spar_client.get_state() == GoalStatus.SUCCEEDED:
            rospy.loginfo("✓ Blind landing complete")
            self.publish_status("LANDED (BLIND)")
        else:
            rospy.logerr("Blind landing failed")
            self.publish_status("LANDING FAILED")
        
        self.is_landing = False
    
    def get_path_to_target(self, start_wp, target_wp):
        """
        Generate direct flight path to target.
        
        Creates a simple two-waypoint path: current position and target position.
        Both waypoints are at survey altitude for level flight. The path is also
        visualized in RViz for operator awareness.
        
        Args:
            start_wp (list): Starting waypoint [x, y, z, yaw]
            target_wp (list): Target waypoint [x, y, z, yaw]
            
        Returns:
            list: Path as list of waypoints (each waypoint is [x, y, z, yaw])
        """
        rospy.loginfo("  Using direct path to target")
        
        # Create simple direct path
        path = [start_wp, target_wp]
        
        # Visualize the path in RViz so operator can see planned route
        self.visualize_path(path)
        
        return path
    
    def send_waypoint(self, wp):
        """
        Send a single waypoint command to SPAR and wait for completion.
        
        This method blocks until the drone reaches the waypoint (within specified
        accuracy tolerances) or the command fails.
        
        Args:
            wp (list): Waypoint as [x, y, z, yaw]
            
        Returns:
            bool: True if waypoint was reached successfully, False otherwise
        """
        # Create GOTO command for this waypoint
        goal = FlightMotionGoal()
        goal.motion = FlightMotionGoal.MOTION_GOTO
        
        # Set target position
        goal.position.x = wp[0]
        goal.position.y = wp[1]
        goal.position.z = wp[2]
        goal.yaw = wp[3]
        
        # Set movement speeds
        goal.velocity_horizontal = 0.5  # 0.5 m/s horizontal
        goal.velocity_vertical = 0.5    # 0.5 m/s vertical
        goal.yawrate = 0.3              # 0.3 rad/s rotation
        
        # Enable convergence checking (wait until waypoint is reached)
        goal.wait_for_convergence = True
        goal.position_radius = self.position_accuracy  # How close is "close enough"
        goal.yaw_range = self.yaw_accuracy             # How aligned is "aligned enough"
        
        # Send command to SPAR
        self.spar_client.send_goal(goal)
        
        # Block until command completes (or fails)
        self.spar_client.wait_for_result()
        
        # Check if we successfully reached the waypoint
        return self.spar_client.get_state() == GoalStatus.SUCCEEDED
    
    def visualize_path(self, waypoints):
        """
        Publish planned flight path for visualization in RViz.
        
        Converts the list of waypoints into a nav_msgs/Path message that RViz
        can display as a line showing the planned route. This helps operators
        verify the flight plan before/during execution.
        
        Args:
            waypoints (list): List of waypoints, each as [x, y, z, yaw]
        """
        # Create Path message
        path_msg = Path()
        path_msg.header.frame_id = "map"  # Global coordinate frame
        path_msg.header.stamp = rospy.Time.now()
        
        # Convert each waypoint to a PoseStamped and add to path
        for wp in waypoints:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = rospy.Time.now()
            
            # Set position from waypoint
            pose.pose.position.x = wp[0]
            pose.pose.position.y = wp[1]
            pose.pose.position.z = wp[2]
            
            # Set default orientation (upright, no rotation)
            # Note: We could convert wp[3] (yaw) to quaternion here if needed
            pose.pose.orientation.w = 1.0
            
            path_msg.poses.append(pose)
        
        # Publish path (latched, so RViz shows it even if it subscribes later)
        self.pub_path.publish(path_msg)
    
    def publish_status(self, status):
        """
        Publish human-readable status update.
        
        Sends status message to both ROS topic (for monitoring) and logs
        (for debugging). Status messages describe the current phase of landing.
        
        Args:
            status (str): Status message (e.g., "LANDING", "SEARCHING FOR ARUCO")
        """
        msg = String()
        msg.data = status
        self.pub_status.publish(msg)
        rospy.loginfo(f"Status: {status}")
    
    def abort_landing(self):
        """
        Abort the landing sequence and stop all motion.
        
        This is called when an error occurs during landing. It cancels any
        active SPAR commands and resets the landing state flag.
        """
        self.publish_status("ABORTED")
        self.spar_client.cancel_goal()  # Stop current motion
        self.is_landing = False
        rospy.logwarn("Landing sequence aborted")


def main():
    """
    Main entry point for the ArUco landing node.
    
    Initializes the landing system and enters the ROS event loop,
    waiting for landing targets to be selected in RViz.
    """
    try:
        landing = ArUcoLanding()
        rospy.spin()  # Process callbacks until shutdown
    except rospy.ROSInterruptException:
        pass
    except KeyboardInterrupt:
        rospy.loginfo("Shutdown requested")
    finally:
        rospy.loginfo("ArUco landing node shutdown")


if __name__ == '__main__':
    main()
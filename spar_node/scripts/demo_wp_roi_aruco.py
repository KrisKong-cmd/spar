#!/usr/bin/env python3

"""
Enhanced Waypoint ROI Demo with ArUco Detection and Landing Integration

Made by DG

This script extends the demo_wp_roi functionality to include ArUco marker detection
during search missions. When markers are detected, their positions are saved and
the operator is notified. The system provides services to return to detected 
markers and initiate precision landing.

Features:
- Search area following waypoint pattern
- Real-time ArUco marker detection and logging
- Operator notifications when markers are found
- Session-based marker data storage
- Return-to-marker service functionality  
- Integration with precision landing system
"""

import sys
import os
import json
import time
from math import *
from datetime import datetime

import rospy
import actionlib
from actionlib_msgs.msg import GoalStatus

from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger, TriggerResponse
from std_msgs.srv import SetInt32, SetInt32Response
from cv_bridge import CvBridge

from spar_msgs.msg import FlightMotionAction, FlightMotionGoal

import cv2
import numpy as np

class ArUcoSearchGuidance:
    def __init__(self, waypoints):
        # Set boundary values
        self.safeRangeX = rospy.get_param("~safeRangeX", 2)
        self.safeRangeY = rospy.get_param("~safeRangeY", 2)
        self.safeRangeZ = rospy.get_param("~safeRangeZ", 2)
        
        if not self.check_waypoints(waypoints):
            raise ValueError("Invalid waypoint list input!")

        # Search mission state
        self.waypoint_counter = 0
        self.performing_roi = False
        self.waypoints = waypoints
        self.current_location = Point()
        
        # Flight parameters
        self.vel_linear = rospy.get_param("~vel_linear", 0.2)
        self.vel_yaw = rospy.get_param("~vel_yaw", 0.2)
        self.accuracy_pos = rospy.get_param("~acc_pos", 0.1)
        self.accuracy_yaw = rospy.get_param("~acc_yaw", 0.1)
        
        # ArUco detection parameters
        self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_5X5_100)
        self.aruco_params = cv2.aruco.DetectorParameters_create()
        self.bridge = CvBridge()
        
        # Marker storage
        self.detected_markers = {}  # {marker_id: {'position': Point, 'timestamp': datetime, 'confidence': float}}
        self.session_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.markers_file = os.path.expanduser("~/aruco_markers_detected.json")
        
        # Landing integration
        self.landing_active = False
        self.return_to_marker_active = False
        
        # Load existing marker data
        self.load_marker_database()
        
        # Create SPAR action client
        action_ns = rospy.get_param("~action_topic", 'spar/flight')
        self.spar_client = actionlib.SimpleActionClient(action_ns, FlightMotionAction)
        rospy.loginfo("Waiting for spar...")
        self.spar_client.wait_for_server()
        
        if not rospy.is_shutdown():
            rospy.loginfo("=== ArUco Search Mission Started ===")
            rospy.loginfo(f"Session ID: {self.session_id}")
            rospy.loginfo("Monitoring for ArUco markers during search...")
            
            # Start first waypoint
            self.send_wp(self.waypoints[0])
            self.waypoint_counter += 1
            
            # Timers and subscribers
            self.timer = rospy.Timer(rospy.Duration(1.0/20.0), self.check_waypoint_status)
            self.sub_pose = rospy.Subscriber("~pose", PoseStamped, self.callback_pose)
            self.sub_roi = rospy.Subscriber("~roi", PoseStamped, self.callback_inspect_roi)
            self.sub_aruco = rospy.Subscriber("/processed_aruco/image/compressed", 
                                           CompressedImage, self.aruco_callback)
            
            # Services for marker operations
            self.service_return = rospy.Service("~return_to_marker", SetInt32, 
                                              self.return_to_marker_service)
            self.service_list = rospy.Service("~list_detected_markers", Trigger, 
                                            self.list_markers_service)
            self.service_land = rospy.Service("~land_on_marker", SetInt32, 
                                            self.land_on_marker_service)
            self.service_clear = rospy.Service("~clear_marker_database", Trigger,
                                             self.clear_database_service)
            
            rospy.loginfo("Services available:")
            rospy.loginfo("  - ~return_to_marker (std_srvs/SetInt32) - Return to marker ID")
            rospy.loginfo("  - ~list_detected_markers (std_srvs/Trigger) - List all detected markers") 
            rospy.loginfo("  - ~land_on_marker (std_srvs/SetInt32) - Return and land on marker")
            rospy.loginfo("  - ~clear_marker_database (std_srvs/Trigger) - Clear saved markers")
            
            rospy.on_shutdown(lambda: self.shutdown())

    def aruco_callback(self, msg):
        """Process ArUco detection during search mission"""
        if self.landing_active or self.return_to_marker_active:
            return  # Don't process during landing operations
            
        try:
            # Convert compressed image
            frame = self.bridge.compressed_imgmsg_to_cv2(msg)
            
            # Detect ArUco markers
            corners, ids, _ = cv2.aruco.detectMarkers(frame, self.aruco_dict, 
                                                    parameters=self.aruco_params)
            
            if ids is not None:
                for i, marker_id in enumerate(ids.flatten()):
                    if marker_id not in self.detected_markers:
                        # New marker detected!
                        self.process_new_marker(marker_id, corners[i])
                        
        except Exception as e:
            rospy.logerr(f"Error in ArUco callback: {e}")

    def process_new_marker(self, marker_id, corners):
        """Process newly detected ArUco marker"""
        if self.current_location is None:
            return
            
        # Calculate marker center in image
        marker_corners = corners.reshape((4, 2))
        center_x = int(np.mean(marker_corners[:, 0]))
        center_y = int(np.mean(marker_corners[:, 1]))
        
        # Estimate marker world position (rough approximation)
        # For precise positioning, the landing controller will handle it
        marker_position = Point()
        marker_position.x = self.current_location.x
        marker_position.y = self.current_location.y
        marker_position.z = self.current_location.z
        
        # Store marker data
        self.detected_markers[marker_id] = {
            'position': marker_position,
            'timestamp': datetime.now(),
            'confidence': 0.8,  # Basic confidence score
            'session_id': self.session_id,
            'image_center': (center_x, center_y)
        }
        
        # Notify operator
        self.notify_marker_detected(marker_id, marker_position)
        
        # Save to persistent storage
        self.save_marker_database()

    def notify_marker_detected(self, marker_id, position):
        """Notify operator that a marker has been detected"""
        rospy.logwarn("=" * 50)
        rospy.logwarn(f"🎯 ARUCO MARKER DETECTED!")
        rospy.logwarn(f"   Marker ID: {marker_id}")
        rospy.logwarn(f"   Position: X={position.x:.2f}, Y={position.y:.2f}, Z={position.z:.2f}")
        rospy.logwarn(f"   Session: {self.session_id}")
        rospy.logwarn("   Marker position saved for return/landing operations")
        rospy.logwarn("=" * 50)
        
        # Optional: Could add sound alert here
        # os.system('spd-say "ArUco marker detected"')

    def load_marker_database(self):
        """Load existing marker database"""
        try:
            if os.path.exists(self.markers_file):
                with open(self.markers_file, 'r') as f:
                    data = json.load(f)
                    rospy.loginfo(f"Loaded {len(data)} previously detected markers from database")
            else:
                rospy.loginfo("No existing marker database found")
        except Exception as e:
            rospy.logwarn(f"Could not load marker database: {e}")

    def save_marker_database(self):
        """Save marker database to file"""
        try:
            # Load existing data
            all_markers = {}
            if os.path.exists(self.markers_file):
                with open(self.markers_file, 'r') as f:
                    all_markers = json.load(f)
            
            # Add current session markers
            session_key = f"session_{self.session_id}"
            all_markers[session_key] = {}
            
            for marker_id, data in self.detected_markers.items():
                all_markers[session_key][str(marker_id)] = {
                    'position': {
                        'x': data['position'].x,
                        'y': data['position'].y,
                        'z': data['position'].z
                    },
                    'timestamp': data['timestamp'].isoformat(),
                    'confidence': data['confidence'],
                    'session_id': data['session_id']
                }
            
            # Save to file
            with open(self.markers_file, 'w') as f:
                json.dump(all_markers, f, indent=2)
                
            rospy.loginfo(f"Marker database saved: {len(self.detected_markers)} markers in current session")
            
        except Exception as e:
            rospy.logerr(f"Could not save marker database: {e}")

    def return_to_marker_service(self, req):
        """Service to return to a detected marker"""
        marker_id = req.data
        
        if marker_id not in self.detected_markers:
            return SetInt32Response(success=False, 
                                  message=f"Marker {marker_id} not found in current session")
        
        if self.return_to_marker_active or self.landing_active:
            return SetInt32Response(success=False, 
                                  message="Return/landing operation already in progress")
        
        # Start return operation
        self.return_to_marker_active = True
        marker_data = self.detected_markers[marker_id]
        target_position = marker_data['position']
        
        rospy.loginfo(f"Returning to marker {marker_id} at position X={target_position.x:.2f}, Y={target_position.y:.2f}, Z={target_position.z:.2f}")
        
        # Cancel current mission and go to marker
        self.spar_client.cancel_goal()
        waypoint = [target_position.x, target_position.y, target_position.z, 0.0]
        
        try:
            self.send_wp(waypoint)
            self.spar_client.wait_for_result(timeout=rospy.Duration(30))
            
            if self.spar_client.get_state() == GoalStatus.SUCCEEDED:
                rospy.loginfo(f"Successfully reached marker {marker_id}")
                self.return_to_marker_active = False
                return SetInt32Response(success=True, 
                                      message=f"Successfully returned to marker {marker_id}")
            else:
                rospy.logwarn(f"Failed to reach marker {marker_id}")
                self.return_to_marker_active = False
                return SetInt32Response(success=False, 
                                      message=f"Failed to reach marker {marker_id}")
                
        except Exception as e:
            self.return_to_marker_active = False
            return SetInt32Response(success=False, message=f"Error: {e}")

    def land_on_marker_service(self, req):
        """Service to return to marker and initiate precision landing"""
        marker_id = req.data
        
        if marker_id not in self.detected_markers:
            return SetInt32Response(success=False, 
                                  message=f"Marker {marker_id} not found in current session")
        
        # First return to marker area
        return_result = self.return_to_marker_service(req)
        if not return_result.success:
            return return_result
        
        # Wait a moment for stabilization
        rospy.sleep(2.0)
        
        # Now call the landing controller service
        try:
            rospy.wait_for_service('/aruco_landing_controller/start_landing', timeout=5.0)
            landing_service = rospy.ServiceProxy('/aruco_landing_controller/start_landing', 
                                               SetBool)
            from std_srvs.srv import SetBool
            
            landing_result = landing_service(data=marker_id)
            
            if landing_result.success:
                rospy.loginfo(f"Landing sequence initiated on marker {marker_id}")
                return SetInt32Response(success=True, 
                                      message=f"Landing initiated on marker {marker_id}")
            else:
                return SetInt32Response(success=False, 
                                      message=f"Landing failed: {landing_result.message}")
                
        except Exception as e:
            rospy.logerr(f"Could not call landing service: {e}")
            return SetInt32Response(success=False, 
                                  message="Landing service unavailable")

    def list_markers_service(self, req):
        """Service to list all detected markers"""
        if not self.detected_markers:
            return TriggerResponse(success=True, message="No markers detected in current session")
        
        message = f"Detected markers in session {self.session_id}:\n"
        for marker_id, data in self.detected_markers.items():
            pos = data['position']
            timestamp = data['timestamp'].strftime("%H:%M:%S")
            message += f"  Marker {marker_id}: X={pos.x:.2f}, Y={pos.y:.2f}, Z={pos.z:.2f} (detected at {timestamp})\n"
        
        return TriggerResponse(success=True, message=message)

    def clear_database_service(self, req):
        """Service to clear marker database"""
        try:
            if os.path.exists(self.markers_file):
                os.remove(self.markers_file)
            self.detected_markers.clear()
            rospy.loginfo("Marker database cleared")
            return TriggerResponse(success=True, message="Marker database cleared")
        except Exception as e:
            return TriggerResponse(success=False, message=f"Error clearing database: {e}")

    # Original waypoint navigation methods (from demo_wp_roi_org)
    def check_waypoints(self, wps):
        if not isinstance(wps, list):
            rospy.logwarn("Waypoints are not list")
            return False
        if len(wps) < 1:
            rospy.logwarn("Waypoints list is empty")
            return False
        for i, wp in enumerate(wps):
            if not self.check_waypoint(wp):
                rospy.logwarn("Waypoint %i did not pass check" % (i + 1))
                return False
        return True

    def check_waypoint(self, wp):
        if not isinstance(wp, list):
            rospy.logwarn("Waypoint is not a list of coordinates")
            return False
        if len(wp) != 4:
            rospy.logwarn("Waypoint has an invalid length (must be X/Y/Z/Yaw)")
            return False
        if abs(wp[0]) > self.safeRangeX or abs(wp[1]) > self.safeRangeY or abs(wp[2]) > self.safeRangeZ:
            rospy.logwarn(
                "Waypoint has an invalid size (must be -{0}<X<{0}/ -{1}<Y<{1}/ Z<{2})".format(
                    self.safeRangeX, self.safeRangeY, self.safeRangeZ
                )
            )
            return False
        return True

    def shutdown(self):
        rospy.loginfo("Shutting down ArUco search guidance...")
        self.save_marker_database()
        try:
            self.sub_pose.unregister()
            self.sub_roi.unregister()
            self.sub_aruco.unregister()
            self.spar_client.cancel_goal()
        except Exception:
            pass
        rospy.loginfo("ArUco search guidance stopped")

    def callback_pose(self, msg_in):
        self.current_location = msg_in.pose.position

    def callback_inspect_roi(self, msg_in):
        """Handle ROI inspection (original functionality)"""
        self.performing_roi = True
        rospy.loginfo("Starting diversion to ROI...")
        self.spar_client.cancel_goal()
        
        dwp = [msg_in.pose.position.x, msg_in.pose.position.y, msg_in.pose.position.z, 0.0]
        rwp = [self.current_location.x, self.current_location.y, self.current_location.z, 0.0]
        
        self.send_wp(dwp)
        self.spar_client.wait_for_result()
        if self.spar_client.get_state() != GoalStatus.SUCCEEDED:
            rospy.signal_shutdown("cancelled")
            return
        
        rospy.loginfo("Reached diversion ROI!")
        rospy.sleep(rospy.Duration(10))
        
        rospy.loginfo("Returning to flight plan...")
        self.send_wp(rwp)
        self.spar_client.wait_for_result()
        if self.spar_client.get_state() != GoalStatus.SUCCEEDED:
            rospy.signal_shutdown("cancelled")
            return
        
        rospy.loginfo("Resuming flight plan from waypoint %i!" % (self.waypoint_counter - 1))
        self.send_wp(self.waypoints[self.waypoint_counter - 1])
        self.performing_roi = False

    def send_wp(self, wp):
        if not self.check_waypoint(wp):
            raise ValueError("Invalid waypoint input!")
        
        goal = FlightMotionGoal()
        goal.motion = FlightMotionGoal.MOTION_GOTO
        goal.position.x = wp[0]
        goal.position.y = wp[1]
        goal.position.z = wp[2]
        goal.yaw = wp[3]
        goal.velocity_vertical = self.vel_linear
        goal.velocity_horizontal = self.vel_linear
        goal.yawrate = self.vel_yaw
        goal.wait_for_convergence = True
        goal.position_radius = self.accuracy_pos
        goal.yaw_range = self.accuracy_yaw
        
        self.spar_client.send_goal(goal)
        rospy.on_shutdown(lambda: self.spar_client.cancel_goal())

    def check_waypoint_status(self, te):
        if self.performing_roi or self.return_to_marker_active or self.landing_active:
            return
        
        state = self.spar_client.get_state()
        if state == GoalStatus.SUCCEEDED:
            rospy.loginfo("Reached waypoint %i! (Monitoring for ArUco markers...)" % self.waypoint_counter)
            
            if self.waypoint_counter < len(self.waypoints):
                self.send_wp(self.waypoints[self.waypoint_counter])
                self.waypoint_counter += 1
            else:
                rospy.loginfo("=== Search Mission Complete! ===")
                if self.detected_markers:
                    rospy.loginfo(f"Found {len(self.detected_markers)} ArUco markers:")
                    for marker_id, data in self.detected_markers.items():
                        pos = data['position']
                        rospy.loginfo(f"  Marker {marker_id}: X={pos.x:.2f}, Y={pos.y:.2f}, Z={pos.z:.2f}")
                    rospy.loginfo("Use services to return to markers or initiate landing")
                else:
                    rospy.loginfo("No ArUco markers detected during search")
                rospy.signal_shutdown("complete")
        elif state in (GoalStatus.PREEMPTED, GoalStatus.ABORTED, GoalStatus.REJECTED):
            rospy.loginfo("Mission cancelled!")
            rospy.signal_shutdown("cancelled")


def load_waypoints_from_script(script_name, survey_altitude):
    """Load waypoints from another script in the same directory"""
    import importlib.util
    import inspect
    
    # Get the directory of the current script
    current_dir = os.path.dirname(os.path.abspath(__file__))
    script_path = os.path.join(current_dir, script_name)
    
    if not os.path.exists(script_path):
        rospy.logerr(f"Waypoint script not found: {script_path}")
        return None
    
    try:
        # Load the script as a module
        spec = importlib.util.spec_from_file_location(script_name, script_path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        
        # Look for waypoint definitions
        # First, try to find predefined waypoint lists (like wpsR1, wpsR2)
        if hasattr(module, 'wpsR1') and hasattr(module, 'wpsR2'):
            wpsR1 = getattr(module, 'wpsR1')
            wpsR2 = getattr(module, 'wpsR2')
            # Apply survey altitude logic like original demo_wp_roi
            return wpsR2 if survey_altitude > 2 else wpsR1
        elif hasattr(module, 'wps'):
            return getattr(module, 'wps')
        else:
            # Look for any variable that looks like waypoints (list of 4-element lists)
            for name, value in inspect.getmembers(module):
                if isinstance(value, list) and len(value) > 0:
                    if all(isinstance(wp, list) and len(wp) == 4 for wp in value):
                        rospy.loginfo(f"Found waypoints in variable '{name}' from {script_name}")
                        return value
            
            rospy.logerr(f"No valid waypoint format found in {script_name}")
            return None
            
    except Exception as e:
        rospy.logerr(f"Error loading waypoints from {script_name}: {e}")
        return None

def main(args):
    rospy.init_node('aruco_search_guidance')
    surveyAltitude = rospy.get_param("~surveyAlt", 1)
    waypoint_script = rospy.get_param("~waypoint_script", "")
    
    # Load waypoints from script if specified
    if waypoint_script:
        rospy.loginfo(f"Loading waypoints from script: {waypoint_script}")
        wps = load_waypoints_from_script(waypoint_script, surveyAltitude)
        if wps is None:
            rospy.logerr("Failed to load waypoints, falling back to default pattern")
            waypoint_script = ""
    
    # Use default waypoints if no script specified or loading failed
    if not waypoint_script:
        rospy.loginfo("Using default search pattern waypoints")
        # Default search pattern waypoints  
        wpsR1 = [
            [0.0, 0.0, surveyAltitude, 0.0],
            [1.0, 1.0, surveyAltitude, 0.0],
            [-1.0, 1.0, surveyAltitude, 0.0],
            [-1.0, -1.0, surveyAltitude, 0.0],
            [1.0, -1.0, surveyAltitude, 0.0],
            [0.0, 0.0, surveyAltitude, 0.0],
        ]

        wpsR2 = [
            [0.0, 0.0, surveyAltitude * 2, 0.0],
            [1.0, 1.0, surveyAltitude * 2, 0.0],
            [-1.0, 1.0, surveyAltitude * 2, 0.0],
            [-1.0, -1.0, surveyAltitude * 2, 0.0],
            [1.0, -1.0, surveyAltitude * 2, 0.0],
            [0.0, 0.0, surveyAltitude * 2, 0.0],
        ]

        # Choose route based on altitude
        wps = wpsR2 if surveyAltitude > 2 else wpsR1

    guide = ArUcoSearchGuidance(wps)
    rospy.spin()


if __name__ == '__main__':
    try:
        main(sys.argv)
    except rospy.ROSInterruptException:
        pass
    
    print('ArUco Search Node Closed')
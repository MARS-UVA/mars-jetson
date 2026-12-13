from std_msgs.msg import String
from apriltag_msgs.msg import AprilTagDetectionArray
from robot_perception_interfaces.srv import AprilTagGate

from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from robot_control_msgs.msg import RobotState
from rclpy.callback_groups import ReentrantCallbackGroup

from .state import State
from ..outcomes import Outcome

import threading


class localize_apriltag(State):
    
    failure_outcomes = frozenset({Outcome.APRILTAG_DETECTION_FAILED})
    
    success_outcome = frozenset({Outcome.SuccessfulDetection})
    
    def __init__(self, node=None):
        self.subscriberGroup = ReentrantCallbackGroup()
        self.client = self.create_client(AprilTagGate, '/AprilTagGate')
        self.detectionsSub = self.create_subscription(AprilTagDetectionArray ,"/apriltag/detections", self.validate, 10, callback_group=self.subscriberGroup)
        self.data_lock = threading.Lock()
        self.detection = 0
        
    def validate(self, msg):
        with self.data_lock:
            self.detection = len(msg.detections)
            
    def adjust(self, on_complete):
        self.turn = 0
        request = None
        while(self.turn <= 90):
            with self.data_lock:
                if (self.detection > 0):
                    on_complete(Outcome.SuccessfulDetection)
                    self.client.call_async(request)
                    self.localization_outcome("SUCCESS")
                else: 
                    
                    self.turn += 45
        if (self.turn >= 90):
            self.localization_outcome(Outcome.APRILTAG_DETECTION_FAILED)
            
    def localization_outcome(self, outcome):
            if outcome == 'SUCCESS':
                return self.success_outcome
            if outcome in self.failure_outcomes:
                return Outcome(outcome)
            
            
        
            
            
        
    
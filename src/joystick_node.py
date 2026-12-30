#!/usr/bin/env python3
import rospy
import numpy as np
from abstract_node import AbstractNode
from sensor_msgs.msg import Joy
from std_msgs.msg import String, Float32, Bool
from geometry_msgs.msg import Vector3, Twist
from std_srvs.srv import Trigger, TriggerRequest, SetBool, SetBoolRequest
from foma.srv import Float, String as ModeSrv

class JoystickNode(AbstractNode):
    def __init__(self):
        super().__init__('joystick', 'Joystick')

        # mode handling 
        self.mode = "manual"  # default mode
        rospy.Subscriber("control/mode", String, self.set_mode)
        self.mode_pub = rospy.Publisher("control/mode", String, queue_size=1)
        # motor_control follows the fish only in 'trial'; taking over must
        # switch it off there too, or fish and sticks drive at once.
        self.motor_mode_srv = rospy.ServiceProxy("motor_control/set_mode", ModeSrv)
        self.resume_mode = None   # mode to return to when handing back (e.g. 'trial')

        #  publishers to MotorControlNode 
        self.pub_vector = rospy.Publisher("motor_control/vector", Vector3, queue_size=1, tcp_nodelay=True)
        self.pub_rotate = rospy.Publisher("motor_control/rotate", Float32, queue_size=1, tcp_nodelay=True)
        self.pub_twist  = rospy.Publisher("motor_control/twist", Twist, queue_size=1, tcp_nodelay=True)

        #  services 
        # fish feeder 
        self.feed_srv  = rospy.ServiceProxy("fish_feeder/feed", Trigger)
        self.empty_srv = rospy.ServiceProxy("fish_feeder/empty", Trigger)

        self.loading_step = -1

        # LB: turn the feeder back one hole
        self.reverse_srv = rospy.ServiceProxy("fish_feeder/reverse", Trigger)

        # lidar bypass
        self.lidar_srv = rospy.ServiceProxy("motor_control/bypass_lidar", SetBool)
        self.lidar_bypassed = False   

        # speed control (optional)
        self.speed_srv = rospy.ServiceProxy("motor_control/set_speed", Float)
        self.current_speed = 1.0

        #goHome toggle (optional)
        self.go_home_srv = rospy.ServiceProxy("go_home/enable", SetBool)
        rospy.Subscriber("go_home/enabled", Bool, self.on_go_home_state)
        rospy.Subscriber("rotate/active", Bool, self.on_spin_state)

        self.go_home_active = False
        self.spin_active = False
        self.lidar_bypassed = False
        self.current_speed = 1.0

        # The real bypass state: motor_control also turns it off by itself
        # (trial start, Go To), so a local copy would drift.
        rospy.Subscriber("motor_control/lidar_bypassed", Bool,
                         lambda m: setattr(self, 'lidar_bypassed', bool(m.data)))

        # joystick subscriber
        rospy.Subscriber("/joy", Joy, self.on_joy, queue_size=1, tcp_nodelay=True)

        # for edge detection on buttons (so we don’t spam services)
        self.prev_buttons = []
   
    def set_mode(self, msg: String):
        was_driving = self.mode == "joystick"
        self.mode = msg.data
        if was_driving and self.mode != "joystick":
            # Someone else (GUI manual window, trial start) took control:
            # never leave our last stick command running.
            self.stop_motion()
        rospy.logdebug(f"[joystick_node] Control mode set to: {self.mode}")

    def set_motor_mode(self, mode):
        try:
            self.motor_mode_srv(mode)
        except rospy.ServiceException as e:
            rospy.logerr(f"[joystick_node] motor_control/set_mode failed: {e}")

    def set_speed(self, speed):
        try:
            self.speed_srv(speed)
        except rospy.ServiceException as e:
            rospy.logerr(f"[joystick_node] motor_control/set_speed failed: {e}")

    def take_control(self):
        """Joystick overrides whoever drives now; remembers a trial to resume."""
        if self.mode == "joystick":
            return
        self.resume_mode = self.mode if self.mode == "trial" else None
        self.set_motor_mode("joystick")       # fish commands ignored from here
        # Pause leaves the speed at 0: taking control must give a speed to drive with.
        self.set_speed(1.0)
        self.mode_pub.publish(String("joystick"))
        rospy.loginfo("[joystick_node] Switched to joystick mode")

    def release_control(self):
        """Hand back: to the fish if a trial was running, else to nobody."""
        self.stop_motion()
        back = self.resume_mode or "manual"
        self.resume_mode = None
        self.set_motor_mode("trial" if back == "trial" else "idle")
        self.mode_pub.publish(String(back))
        rospy.loginfo(f"[joystick_node] Switched to {back} mode")

    def on_go_home_state(self, msg: Bool):
        self.go_home_active = msg.data
        rospy.logdebug(f"[joystick_node] Go Home active: {self.go_home_active}")

    def on_spin_state(self, msg: Bool):
        self.spin_active = msg.data
        if self.spin_active:
            rospy.loginfo("[joystick_node] Spin active — sticks disabled")

    def stop_motion(self):
        self.pub_vector.publish(Vector3(0.0, 0.0, 0.0))
        self.pub_rotate.publish(Float32(0.0))
        self.pub_twist.publish(Twist())


    def on_joy(self, msg: Joy):
        # store buttons for rising edge checks
        if not self.prev_buttons:
            self.prev_buttons = [0] * len(msg.buttons)

        # AXES (check with `rostopic echo /joy` if needed)
        lx = msg.axes[1]  # left stick left/right
        ly = -msg.axes[0]  # left stick up/down
        rx = -msg.axes[3]  # right stick left/right for rotation

        # BUTTONS (Xbox layout)
        BTN_A = msg.buttons[0]
        BTN_B = msg.buttons[1]
        BTN_X = msg.buttons[2]
        BTN_Y = msg.buttons[3]
        BTN_LB = msg.buttons[4]
        BTN_RB = msg.buttons[5]
        BTN_BACK = msg.buttons[6]
        BTN_START = msg.buttons[7]

        #  A: feed fish 
        if BTN_A and not self.prev_buttons[0]:
            try:
                self.feed_srv(TriggerRequest())
                rospy.loginfo("[joystick_node] Feeding triggered")
            except rospy.ServiceException as e:
                rospy.logerr(f"[joystick_node] Feeder service call failed: {e}")

        #  B: toggle lidar bypass 
        if BTN_B and not self.prev_buttons[1]:
            self.lidar_bypassed = not self.lidar_bypassed
            req = SetBoolRequest(data=self.lidar_bypassed)
            try:
                resp = self.lidar_srv(req)
                rospy.loginfo(f"[joystick_node] LIDAR bypass set to {self.lidar_bypassed} ({resp.message})")
            except rospy.ServiceException as e:
                rospy.logerr(f"[joystick_node] LIDAR bypass service call failed: {e}")

        #  X: change global mode if you want 
        if BTN_X and not self.prev_buttons[2]:
            try:
                self.stop_motion()  # stop before switching modes
                if self.go_home_active:
                    # X stops Go Home and leaves the robot with the joystick,
                    # also if the joystick already had control.
                    self.go_home_srv(False)
                    self.take_control()      # no-op if already in joystick mode
                elif self.mode != "joystick":
                    self.take_control()
                else:
                    self.release_control()
            except rospy.ServiceException as e:
                rospy.logerr(f"[joystick_node] Mode switch failed: {e}")
                
        #  Y: toggle go home mode 
        if BTN_Y and not self.prev_buttons[3]:
            try:
                self.stop_motion()  # stop before switching modes
                # No take_control: motor_control ignores the fish while Go Home
                # runs, and whoever drove before (fish or joystick) drives again
                # when it ends.
                self.go_home_srv(not self.go_home_active)
                rospy.loginfo(f"[joystick_node] Go Home toggled to: {not self.go_home_active}")
            except rospy.ServiceException as e:
                rospy.logerr(f"[joystick_node] Go Home service call failed: {e}")

        #  RB: feed one hole forward (same as A)
        if BTN_RB and not self.prev_buttons[5]:
            try:
                self.feed_srv(TriggerRequest())
                rospy.loginfo("[joystick_node] Feeding triggered (RB)")
            except rospy.ServiceException as e:
                rospy.logerr(f"[joystick_node] Feeder service call failed: {e}")

        #  LB: turn the feeder back one hole
        if BTN_LB and not self.prev_buttons[4]:
            try:
                self.reverse_srv(TriggerRequest())
                rospy.loginfo("[joystick_node] Feeder reversed one hole")
            except rospy.ServiceException as e:
                rospy.logerr(f"[joystick_node] Feeder reverse service call failed: {e}")

        if BTN_BACK and not self.prev_buttons[6]:
            try:
                self.empty_srv(TriggerRequest())
                rospy.loginfo("[joystick_node] Emptying feeder...")
            except rospy.ServiceException as e:
                rospy.logerr(f"Empty service failed: {e}")

        if BTN_START and not self.prev_buttons[7]:
            self.handle_loading_sequence()

        #  movement: rotate or translate 
        # only move the robot when in joystick mode AND go_home/spin are not active
        if self.mode != "joystick" or self.go_home_active or self.spin_active:
            self.prev_buttons = msg.buttons[:]  # still update state
            return

        # rotation wins if strong enough
        if abs(rx) > 0.2:
            self.pub_rotate.publish(Float32(rx))
        else:
            # left stick as 2D motion vector
            mag = np.hypot(lx, ly)
            if mag < 0.15:  # deadzone
                vec = Vector3(0.0, 0.0, 0.0)
            else:
                # send raw axes (MotorControlNode normalizes internally)
                vec = Vector3(lx, ly, 0.0)
            self.pub_vector.publish(vec)

        self.prev_buttons = msg.buttons[:]

    def handle_loading_sequence(self):
    
        if self.loading_step == -1:
            # start loading sequence
            self.loading_step = 0
            rospy.loginfo("[joystick_node] Started Loading. Press START for next step.")
        
        elif self.loading_step in range(4):
            # perform loading step
            rospy.loginfo(f"[joystick_node] Loading step {self.loading_step}/5...")
            for _ in range(6):
                self.feed_srv(TriggerRequest())
            self.loading_step += 1
            
        elif self.loading_step == 4:
            # final step: feed a lot to ensure full
            rospy.loginfo("[joystick_node] Final loading step...")
            for _ in range(2):
                self.feed_srv(TriggerRequest())
            self.loading_step = -1 
            rospy.loginfo("[joystick_node] Finished Loading!")
 
    def run(self):
        rospy.spin()

if __name__ == "__main__":
    rospy.init_node('joystick_node')
    node = JoystickNode()
    node.run()

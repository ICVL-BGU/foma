#!/usr/bin/env python3

import rospy
from abstract_node import AbstractNode
from std_srvs.srv import Trigger, TriggerRequest, TriggerResponse
import PololuStepper as PS
import threading
import queue
import numpy as np

class FeederNode(AbstractNode):
    def __init__(self):
        super().__init__('fish_feeder', 'Fish feeder')

        rospy.Service('fish_feeder/feed', Trigger, self.feed)
        rospy.Service('fish_feeder/empty', Trigger, self.empty)
        rospy.Service('fish_feeder/reverse', Trigger, self.reverse)
        self.feed_inc_pub = rospy.Publisher('fish_feeder/feed_inc', TriggerResponse, queue_size=10)
        self.feed_dec_pub = rospy.Publisher('fish_feeder/feed_dec', TriggerResponse, queue_size=10)

        self.__hole_offset_angle = 360 / rospy.get_param('/FEEDER_HOLE_OFFSET_ANGLE_DIVISOR')

        self.feeder = PS.DRV8834(rospy.get_param('/FEEDER_STEPS_PER_REVOLUTION'),
                                 rospy.get_param('/FEEDER_DIR_PIN'),
                                 rospy.get_param('/FEEDER_STEP_PIN'),
                                 rospy.get_param('/FEEDER_ENABLE_PIN'))

        self.feeder.begin(rospy.get_param('/FEEDER_RPM'), rospy.get_param('/FEEDER_MICROSTEPS'))

        # One stepper, one mover: every request (feed, reverse, empty) is a job
        # run in order by a single worker. Service callbacks run in parallel
        # threads; two moves at once would interleave step pulses and lose the
        # disc's position (feed count no longer matching the holes).
        self.__jobs = queue.Queue()
        self.__emptying = threading.Event()
        threading.Thread(target=self.__worker, daemon=True).start()

    def __worker(self):
        while not rospy.is_shutdown():
            try:
                job, done = self.__jobs.get(timeout=0.5)
            except queue.Empty:
                continue
            if done["cancelled"]:
                continue                # caller gave up: don't move the disc late
            try:
                job()
                done["ok"] = True
            except Exception as e:
                done["error"] = str(e)
                self.logerr(f"Feeder move failed: {e}")
            finally:
                done["event"].set()

    def __run(self, job, wait=True, timeout=60.0):
        """Queue a move. wait: block until it ran; returns (ok, error)."""
        done = {"event": threading.Event(), "ok": False, "error": None, "cancelled": False}
        self.__jobs.put((job, done))
        if not wait:
            return True, None
        if not done["event"].wait(timeout):
            done["cancelled"] = True    # never runs later (count would be wrong)
            return False, "feeder move timed out"
        return done["ok"], done["error"]

    def feed(self, data: TriggerRequest):
        # Refuse instead of waiting: Empty takes a while and the GUI would freeze.
        if self.__emptying.is_set():
            return TriggerResponse(success = False, message = "Feeder busy emptying.")
        ok, err = self.__run(lambda: self.feeder.rotate(self.__hole_offset_angle))
        if not ok:
            return TriggerResponse(success = False, message = f"Feeding failed: {err}")
        self.feed_inc_pub.publish(TriggerResponse(success = True, message = "Fish feeder fed."))
        return TriggerResponse(success = True, message = "Fish feeder fed.")

    def reverse(self, data: TriggerRequest):
        """Turn the disc back by one hole (undo a feed, or free a jam)."""
        if self.__emptying.is_set():
            return TriggerResponse(success = False, message = "Feeder busy emptying.")
        ok, err = self.__run(lambda: self.feeder.rotate(-self.__hole_offset_angle))
        if not ok:
            return TriggerResponse(success = False, message = f"Reverse failed: {err}")
        self.feed_dec_pub.publish(TriggerResponse(success = True, message = "Fish feeder reversed one hole."))
        return TriggerResponse(success = True, message = "Fish feeder reversed one hole.")

    def empty(self, data: TriggerRequest):
        # Queued as one job: nothing else moves the disc until it is empty.
        if self.__emptying.is_set():
            return TriggerResponse(success = False, message = "Feeder already emptying.")
        self.__emptying.set()
        self.__run(self.__empty, wait=False)
        return TriggerResponse(success = True, message = "Fish feeder emptying.")

    def __empty(self):
        try:
            for _ in np.arange(0, 360, self.__hole_offset_angle):
                self.feeder.rotate(self.__hole_offset_angle)
                rospy.sleep(0.1)
        finally:
            self.__emptying.clear()
    
if __name__ == "__main__":
    rospy.init_node('feeder_node')
    feeder_node = FeederNode()
    rospy.spin()

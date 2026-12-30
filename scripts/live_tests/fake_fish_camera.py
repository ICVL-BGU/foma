#!/usr/bin/env python3
"""Replay a recorded fish video on fish_camera/image, so the system can be
tested without a fish. Stop the real camera first (the live tests do:
`rosnode kill /video_camera_node`).

    python3 fake_fish_camera.py [video.mp4]

Without a path it uses the newest foma_video.mp4 under ~/trial_output that
is at least 30 s long. Loops forever at FOMA_CAMERA_FPS (default 20).
Recorded frames are published byte-for-byte in the same channel order as
the real node, so fish_detection sees what it saw during that trial.
"""
import glob
import os
import sys
import time

import cv2
import rospy
from sensor_msgs.msg import CompressedImage


def pick_video():
    files = glob.glob(os.path.expanduser("~/trial_output/**/foma_video.mp4"), recursive=True)
    files = [f for f in files if "_live_test" not in f]
    for f in sorted(files, key=os.path.getmtime, reverse=True):
        cap = cv2.VideoCapture(f)
        n, fps = cap.get(cv2.CAP_PROP_FRAME_COUNT), cap.get(cv2.CAP_PROP_FPS) or 20
        cap.release()
        if n / fps >= 30:
            return f
    return None


def main():
    path = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("_") else pick_video()
    if not path or not os.path.exists(path):
        print("fake_fish_camera: no fish video found (pass a path)", flush=True)
        sys.exit(1)
    rospy.init_node("fake_fish_camera")
    fps = float(rospy.get_param("/FOMA_CAMERA_FPS", 20))
    w, h = rospy.get_param("/FOMA_CAMERA_FRAME_SHAPE", [640, 640])
    pub = rospy.Publisher("fish_camera/image", CompressedImage, queue_size=10, tcp_nodelay=True)
    rospy.loginfo(f"fake_fish_camera: replaying {path} at {fps:.0f} fps")
    params = [int(cv2.IMWRITE_JPEG_QUALITY), 80]
    msg = CompressedImage(format="jpeg")
    rate = rospy.Rate(fps)
    while not rospy.is_shutdown():
        cap = cv2.VideoCapture(path)
        while not rospy.is_shutdown():
            ok, frame = cap.read()
            if not ok:
                break
            if frame.shape[1] != w or frame.shape[0] != h:
                frame = cv2.resize(frame, (w, h))
            ok, buf = cv2.imencode(".jpg", frame, params)
            if ok:
                msg.header.stamp = rospy.Time.now()
                msg.data = buf.tobytes()
                pub.publish(msg)
            rate.sleep()
        cap.release()
        time.sleep(0.1)


if __name__ == "__main__":
    main()

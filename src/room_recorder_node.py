#!/usr/bin/env python3
"""Records the ceiling camera's RTSP H.264 stream directly to mp4 with no
decode/encode — saves CPU and lets us record at native sensor resolution
without saturating the station PC. Start/stop controlled via the standard
Write service, matching csv_writer_node / video_writer_node."""
import os
import signal
import subprocess
import threading

import rospy
from abstract_node import AbstractNode
from foma.srv import Write, WriteRequest, WriteResponse


class RoomRecorderNode(AbstractNode):
    # If gst-launch exits during a trial (network or camera dropped), start
    # it again into the next part file: room_video.mp4, room_video_part2.mp4, ...
    RESTART_WAIT_S = 2.0

    def __init__(self):
        node_name = rospy.get_name().split('/')[-1]
        super().__init__(node_name, f'Room Recorder ({node_name})')

        self.__filename = rospy.get_param('~filename', 'room_video.mp4')
        self.__rtsp_url = rospy.get_param('/ROOM_RTSP_URL')

        self.__proc = None
        self.__logf = None
        self.__folder = ''
        self.__part = 1
        self.__recording = False        # a trial is being recorded
        self.__lock = threading.RLock()

        rospy.Service(f'{node_name}/write', Write, self.__set_write)
        rospy.on_shutdown(self.__on_shutdown)
        threading.Thread(target=self.__watch, daemon=True).start()

    def __build_pipeline(self, filepath):
        """gst-launch-1.0 -e ... ! mp4mux ! filesink — `-e` forces EOS on
        SIGINT/SIGTERM so mp4mux finalizes the moov atom before exit."""
        return [
            'gst-launch-1.0', '-e',
            'rtspsrc', f'location={self.__rtsp_url}', 'protocols=tcp', 'latency=200',
            '!', 'rtph264depay',
            '!', 'h264parse',
            '!', 'mp4mux',
            '!', 'filesink', f'location={filepath}',
        ]

    def __part_path(self):
        if self.__part == 1:
            return os.path.join(self.__folder, self.__filename)
        stem, ext = os.path.splitext(self.__filename)
        return os.path.join(self.__folder, f"{stem}_part{self.__part}{ext}")

    def __launch(self):
        filepath = self.__part_path()
        cmd = self.__build_pipeline(filepath)
        logpath = os.path.join(self.__folder, 'room_recorder.log')
        self.__logf = open(logpath, 'a')
        self.__proc = subprocess.Popen(
            cmd, stdout=self.__logf, stderr=self.__logf,
            start_new_session=True,    # own process group so SIGINT goes to gst only
            close_fds=True,
        )
        self.loginfo(f"room_recorder pid={self.__proc.pid} → {filepath}")

    def __start(self):
        with self.__lock:
            if self.__recording:
                # GUI restarted mid-trial or a double start: finish the old
                # recording properly, then record into the new folder.
                self.logwarn("Start while recording: stopping the previous recording first.")
                self.__stop()
            if not os.path.isdir(self.__folder):
                self.logerr(f"Trial folder missing: {self.__folder}")
                return
            self.__part = 1
            self.__recording = True
            self.__launch()

    def __end_proc(self):
        if self.__proc is not None and self.__proc.poll() is None:
            self.loginfo("Stopping room_recorder (SIGINT for EOS)...")
            try:
                # gst-launch with -e: SIGINT triggers EOS → mp4mux writes trailer.
                self.__proc.send_signal(signal.SIGINT)
                self.__proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.logwarn("room_recorder did not exit after EOS; killing.")
                self.__proc.kill()
                self.__proc.wait()
        self.__proc = None
        if self.__logf is not None:
            self.__logf.close()
            self.__logf = None

    def __stop(self):
        with self.__lock:
            self.__recording = False
            if self.__proc is None:
                return
            self.__end_proc()
            self.loginfo("room_recorder stopped.")

    def __watch(self):
        """Restart the recorder if it exits while a trial is recording."""
        while not rospy.is_shutdown():
            rospy.sleep(self.RESTART_WAIT_S)
            with self.__lock:
                if not self.__recording or self.__proc is None or self.__proc.poll() is None:
                    continue
                code = self.__proc.returncode
                self.__end_proc()
                if not os.path.isdir(self.__folder):
                    continue
                # A part with video in it is kept; an empty one (camera still
                # unreachable) is reused, so a long outage leaves no pile of files.
                cur = self.__part_path()
                if os.path.isfile(cur) and os.path.getsize(cur) > 0:
                    self.__part += 1
                    self.logerr(f"room_recorder exited (code {code}) during the trial; "
                                f"reconnecting into part {self.__part}.")
                else:
                    rospy.logwarn_throttle(30.0, f"{self._node_repr}: room camera "
                                           f"unreachable (code {code}); retrying every "
                                           f"{self.RESTART_WAIT_S:.0f} s.")
                try:
                    self.__launch()
                except Exception as e:
                    self.logerr(f"room_recorder restart failed: {e}")

    def __set_write(self, req: WriteRequest):
        if req.msg == 'start':
            with self.__lock:
                self.__folder = req.folder
                self.__start()
        elif req.msg == 'stop':
            self.__stop()
        return WriteResponse(success=True)

    def __on_shutdown(self):
        self.__stop()


if __name__ == '__main__':
    rospy.init_node('room_recorder_node')
    RoomRecorderNode()
    rospy.spin()

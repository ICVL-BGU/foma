#!/usr/bin/env python3
import rospy
import cv2
from foma.srv import Write, WriteRequest, WriteResponse
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
from etc import jpeg
from abstract_node import AbstractNode
import datetime
import os
import numpy as np
from geometry_msgs.msg import Vector3
from foma.msg import FomaLocation
import sys
import subprocess
import threading
import queue
import shutil


class FFmpegNVENCWriter:
    """Drop-in replacement for cv2.VideoWriter that pipes raw BGR frames to
    ffmpeg's GPU NVENC encoder (h264_nvenc). Exposes isOpened()/write()/release()
    so callers can swap it for cv2.VideoWriter transparently."""

    _nvenc_ok = None  # cached encoder-availability probe

    @classmethod
    def nvenc_available(cls):
        if cls._nvenc_ok is None:
            try:
                out = subprocess.run(["ffmpeg", "-hide_banner", "-encoders"],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                cls._nvenc_ok = b"h264_nvenc" in out.stdout
            except Exception:
                cls._nvenc_ok = False
        return cls._nvenc_ok

    def __init__(self, filepath, fps, size):
        w, h = size
        self.__p = None
        if shutil.which("ffmpeg") is None or not self.nvenc_available():
            return
        cmd = [
            "ffmpeg", "-y",
            "-f", "rawvideo", "-pix_fmt", "bgr24",
            "-s", f"{w}x{h}", "-r", str(int(fps)),
            "-i", "pipe:0",
            "-c:v", "h264_nvenc", "-preset", "fast", "-cq", "23",
            "-pix_fmt", "yuv420p", filepath,
        ]
        try:
            self.__p = subprocess.Popen(cmd, stdin=subprocess.PIPE,
                                        stdout=subprocess.DEVNULL,
                                        stderr=subprocess.DEVNULL)
        except Exception:
            self.__p = None

    def isOpened(self):
        return self.__p is not None and self.__p.poll() is None

    def write(self, frame):
        if self.__p is not None and self.__p.stdin is not None:
            try:
                self.__p.stdin.write(frame.tobytes())
            except (BrokenPipeError, ValueError):
                pass

    def release(self):
        if self.__p is not None:
            try:
                if self.__p.stdin is not None:
                    self.__p.stdin.close()
            except Exception:
                pass
            try:
                self.__p.wait(timeout=30)
            except Exception:
                self.__p.kill()
            self.__p = None


class VideoWriterNode(AbstractNode):
    def __init__(self):
        # Get node name from ROS parameter (for multiple instances)
        node_name = rospy.get_name().split('/')[-1]
        super().__init__(node_name, f'Video Writer Node ({node_name})')

        # Get ROS parameters for this specific video file
        self.__topic = rospy.get_param('~topic')
        self.__msg_type = rospy.get_param('~msg_type')
        self.__filename = rospy.get_param('~filename')
        self.__fourcc = rospy.get_param('~fourcc', 'mp4v')
        self.__fps = rospy.get_param('~fps', 25)
        self.__frame_shape = tuple(rospy.get_param('~frame_shape', [640, 480]))
        self.__video_type = rospy.get_param('~video_type', 'standard')  # standard or trajectory_map

        # Reframe worker settings (only for this node)
        self.__enable_reframe_worker = rospy.get_param('~enable_reframe_worker', False)
        self.__reframe_worker_script = rospy.get_param('~reframe_worker_script', 'etc/reframe_worker.py')
        self.__reframe_force = rospy.get_param('~reframe_force', False)
        self.__reframe_no_ffmpeg = rospy.get_param('~reframe_no_ffmpeg', False)
        
        self.__write = False
        self.__init_attributes()

        if not self.__topic or not self.__msg_type:
            self.logerr("Missing topic or msg_type parameter")

        rospy.Service(f'{node_name}/write', Write, self.__set_write)
        
        self.bridge = CvBridge()
        rospy.on_shutdown(self.__on_shutdown)

    def __init_attributes(self):
        self.__video_writer = None
        self.__map_image = None  # For trajectory map
        self.__folder = ""
        self.__start_time = None
        self.__stop_time = None
        # Multi-threaded writing
        self.__frame_queue = None
        self.__writer_thread = None
        self.__writer_running = None    # threading.Event of the current trial's writer thread
        self.__subscriber = None
        self.__stop_thread = None       # finishing the previous trial's file

    def __create_subscriber(self):
        """Create subscriber for configured topic. Called on start_trial."""
        if self.__msg_type == 'Image':
            return rospy.Subscriber(self.__topic, Image, self.__image_callback, queue_size=500, buff_size=2**28)
        if self.__msg_type == 'CompressedImage':
            return rospy.Subscriber(self.__topic, CompressedImage, self.__compressed_image_callback, queue_size=500, buff_size=2**27)
        if self.__msg_type == 'FomaLocation':
            return rospy.Subscriber(self.__topic, FomaLocation, self.__foma_location_callback, queue_size=1000)
        self.logerr(f"Unsupported message type for video: {self.__msg_type}")
        return None
    
    def __writer_thread_loop(self, frames, writer, running):
        """Background thread that writes one trial's frames to disk. Gets its
        own queue and writer, so a new trial can never be touched by it."""
        while running.is_set():
            try:
                frame = frames.get(timeout=0.1)
                if frame is not None:
                    writer.write(frame)
            except queue.Empty:
                continue
            except Exception as e:
                self.logerr(f"Error in writer thread: {e}")

    def __start_trial(self):
        # The previous trial's file may still be finishing (stop runs in a
        # thread): wait, so it is closed before a new one starts.
        if self.__stop_thread is not None and self.__stop_thread.is_alive():
            self.loginfo("Waiting for the previous video to finish...")
            self.__stop_thread.join(timeout=60.0)
            if self.__stop_thread.is_alive():
                self.logwarn("Previous video still finishing; starting the new one anyway.")
        if not os.path.exists(self.__folder):
            self.logerr(f"Trial folder does not exist: {self.__folder}")
            return

        # Create video writer. Prefer GPU NVENC via ffmpeg (raw BGR piped to
        # h264_nvenc); fall back to cv2 FourCC (CPU) if NVENC unavailable.
        filepath = os.path.join(self.__folder, self.__filename)
        self.__video_writer = FFmpegNVENCWriter(filepath, self.__fps, self.__frame_shape)
        if self.__video_writer.isOpened():
            self.loginfo(f"Created NVENC video writer at {filepath}")
        else:
            self.logwarn("NVENC pipeline unavailable, falling back to cv2 FourCC writer.")
            fourcc = cv2.VideoWriter_fourcc(*self.__fourcc)
            self.__video_writer = cv2.VideoWriter(filepath, fourcc, self.__fps, self.__frame_shape)
            self.loginfo(f"Created video writer at {filepath}")
        
        # Initialize trajectory map if needed
        if self.__video_type == 'trajectory_map':
            self.__map_image = np.ones((self.__frame_shape[1], self.__frame_shape[0], 3), 
                                      dtype=np.uint8) * 255
            self.loginfo("Initialized trajectory map")
        
        # Start writer thread
        self.__frame_queue = queue.Queue(maxsize=500)
        self.__writer_running = threading.Event()
        self.__writer_running.set()
        self.__writer_thread = threading.Thread(
            target=self.__writer_thread_loop,
            args=(self.__frame_queue, self.__video_writer, self.__writer_running), daemon=True)
        self.__writer_thread.start()
        self.loginfo("Started writer thread")

        self.__subscriber = self.__create_subscriber()
        if self.__subscriber is not None:
            self.loginfo(f"Subscribed to {self.__topic}")

    def __detach_trial(self):
        """Take the running trial's writer, queue and thread out of the node
        (callbacks stop at once) and return them for __finish_trial."""
        trial = dict(writer=self.__video_writer, frames=self.__frame_queue,
                     thread=self.__writer_thread, running=self.__writer_running,
                     folder=self.__folder, start=self.__start_time, stop=self.__stop_time)
        self.__video_writer = None
        self.__frame_queue = None
        self.__writer_thread = None
        self.__writer_running = None
        self.__map_image = None
        return trial

    def __stop_trial(self):
        self.__finish_trial(self.__detach_trial())

    def __finish_trial(self, trial):
        """Close one trial's video. Uses only its own objects, so it is safe
        while the next trial already records."""
        writer, frames, thread = trial["writer"], trial["frames"], trial["thread"]
        if trial["running"] is not None:
            self.loginfo("Stopping writer thread...")
            trial["running"].clear()
            if thread is not None:
                thread.join(timeout=5.0)
                if thread.is_alive():
                    self.logwarn("Writer thread did not stop cleanly")
                else:
                    self.loginfo("Writer thread stopped")

        # Flush any remaining frames
        if frames is not None and writer is not None:
            remaining = frames.qsize()
            if remaining > 0:
                self.loginfo(f"Flushing {remaining} remaining frames...")
            while True:
                try:
                    frame = frames.get_nowait()
                except queue.Empty:
                    break
                if frame is not None:
                    writer.write(frame)

        if writer is not None:
            self.loginfo("Releasing video writer.")
            writer.release()
            self.loginfo("Released video writer")

        # Run reframe worker if enabled
        if self.__enable_reframe_worker:
            self.__run_reframe_worker(trial["start"], trial["stop"], trial["folder"])

    def __run_reframe_worker(self, start_t, stop_t, folder):
        """Run the reframe worker script on one finished trial's folder."""
        if start_t is None or stop_t is None:
            self.logwarn("Cannot run reframe worker: missing time information")
            return
        
        # Path to worker script
        worker_path = os.path.join(os.path.dirname(__file__), self.__reframe_worker_script)
        
        if not os.path.exists(worker_path):
            self.logwarn(f"Reframe worker script not found: {worker_path}")
            return
        
        start_s = float(start_t.to_sec())
        stop_s = float(stop_t.to_sec())
        
        # Log file for the worker
        logpath = os.path.join(folder, f"reframe.log")
        
        cmd = [
            "nice", "-n", "15", "ionice", "-c", "3",  # don't starve live feeds
            sys.executable,  # Uses same Python interpreter
            worker_path,
            str(start_s),
            str(stop_s),
            folder,
            "--log", logpath
        ]
        
        # Add optional flags
        if self.__reframe_force:
            cmd.insert(-2, "--force")
        if self.__reframe_no_ffmpeg:
            cmd.insert(-2, "--no-ffmpeg")
        
        # Spawn detached process; send stdout/stderr to the log file
        try:
            logf = open(logpath, "a")
            p = subprocess.Popen(cmd, stdout=logf, stderr=logf, 
                               start_new_session=True, close_fds=True)
            self.loginfo(f"Spawned reframe worker pid={p.pid} log={logpath}")
        except Exception as e:
            self.logerr(f"Failed to spawn reframe worker: {e}")

    def __set_write(self, write: WriteRequest):
        if write.msg == "start":
            if self.__write:
                # GUI restarted mid-trial or a double start: close the old video first.
                self.logwarn("Start while writing: finishing the previous video first.")
                self.__write = False
                if self.__subscriber is not None:
                    self.__subscriber.unregister()
                    self.__subscriber = None
                self.__stop_time = write.stamp
                self.__stop_trial()
            self.__start_time = write.stamp
            self.__folder = write.folder
            self.__start_trial()
            self.__write = True
            self.loginfo(f"Started video writing for subject {self.__folder}")

        elif write.msg == "stop" and self.__write:
            self.__stop_time = write.stamp
            self.__write = False
            # Unregister sub first so no new callbacks fire during teardown
            if self.__subscriber is not None:
                self.__subscriber.unregister()
                self.__subscriber = None
                self.loginfo(f"Unsubscribed from {self.__topic}")
            # Finish in a separate thread to avoid blocking the GUI; it gets
            # this trial's objects only, so the next Start is safe.
            trial = self.__detach_trial()
            self.__stop_thread = threading.Thread(target=self.__finish_trial, args=(trial,), daemon=True)
            self.__stop_thread.start()
            self.loginfo("Stopping video writing (non-blocking)")

        return WriteResponse(success=True)

    def __image_callback(self, img_msg: Image):
        """Write Image message to video"""
        frames = self.__frame_queue     # read once: stop may clear it meanwhile
        if not self.__write or self.__video_writer is None or frames is None:
            return
        
        # Convert and queue frame (fast operation)
        img = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding="rgb8")
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        
        try:
            frames.put(img, block=True, timeout=0.5)
        except queue.Full:
            self.logwarn("Frame queue full, dropping frame!")

    def __compressed_image_callback(self, img_msg: CompressedImage):
        """Write CompressedImage message to video"""
        frames = self.__frame_queue     # read once: stop may clear it meanwhile
        if not self.__write or self.__video_writer is None or frames is None:
            return

        # fish_camera/image is published RGB-ordered (the GUI shows its raw
        # decode and it looks right). jpeg.decode returns those bytes as-is and
        # the ffmpeg writer is fed -pix_fmt bgr24, so without a swap the saved
        # file has R<->B reversed vs the GUI. Swap here so disk matches display.
        img = jpeg.decode(img_msg.data)[:, :, ::-1].copy()

        try:
            frames.put(img, block=True, timeout=0.5)
        except queue.Full:
            self.logwarn("Frame queue full, dropping frame!")

    def __foma_location_callback(self, location: FomaLocation):
        """Write FOMA location as trajectory map to video"""
        frames = self.__frame_queue     # read once: stop may clear it meanwhile
        if not self.__write or self.__video_writer is None or frames is None:
            return
        map_image = self.__map_image
        if map_image is None:
            self.logwarn("No map image initialized")
            return
        
        foma_world_location = Vector3(
            location.world.x * self.__frame_shape[0],
            location.world.y * self.__frame_shape[1],
            0
        )
        
        # Ensure coordinates stay within bounds
        x = int(np.clip(foma_world_location.x, 0, self.__frame_shape[0] - 1))
        y = int(np.clip(foma_world_location.y, 0, self.__frame_shape[1] - 1))
        
        # Draw on the persistent map
        cv2.circle(map_image, (x, y), 5, (0, 255, 0), -1)
        
        # Create frame for video
        frame = cv2.cvtColor(map_image, cv2.COLOR_RGB2BGR)
        cv2.circle(frame, (x, y), 5, (0, 0, 255), -1)
        
        # Queue frame for writing
        try:
            frames.put(frame, block=False)
        except queue.Full:
            self.logwarn("Frame queue full, dropping trajectory frame!")

    def __on_shutdown(self):
        self.loginfo("Shutting down VideoWriterNode...")
        if self.__subscriber is not None:
            self.__subscriber.unregister()
            self.__subscriber = None
        if self.__stop_thread is not None and self.__stop_thread.is_alive():
            self.__stop_thread.join(timeout=10.0)
        self.__stop_trial()

if __name__ == "__main__":
    rospy.init_node('video_writer_node', anonymous=True)
    VideoWriterNode()
    rospy.spin()

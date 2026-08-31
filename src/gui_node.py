#!/usr/bin/env python3

# General imports
import sys
import rospy
import cv2
import numpy as np
import csv
import json
import os
import datetime
import math
import threading, time
import subprocess

# PyQt5 imports
from PyQt5.QtCore import Qt, QTimer, QEvent, pyqtSignal
from PyQt5.QtGui import QDoubleValidator
from PyQt5.QtWidgets import (
    QApplication,
    QMainWindow,
    QMessageBox,
    QWidget,
    QGridLayout,
    QFrame,
    QSizePolicy,
    QLabel,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QDialog,
    QCheckBox,
    QLineEdit,
    QGroupBox,
    QRadioButton,
    QInputDialog,
    QComboBox,
    QDoubleSpinBox,
    QSpinBox,
    QFormLayout,
    QHBoxLayout,
    QListWidget,
    QDialogButtonBox,
    )

# ROS imports
from geometry_msgs.msg import Twist, Vector3, TwistStamped
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Float32, Int16MultiArray, Bool

from std_msgs.msg import String as StringMsg
from std_srvs.srv import Trigger, TriggerRequest, TriggerResponse, SetBool
from std_srvs.srv import SetBool


# Custom ROS messages
from foma.srv import Check, Write, Float, String
from foma.msg import FomaLocation, TrialEvent
from etc import jpeg
from etc import protocol as protocol_mod
from etc.gl_image_widget import GLImageWidget

class MainWindow(QMainWindow):
    # Frame delivery uses shared latest-frame refs polled by a QTimer instead
    # of pyqtSignal.emit per ROS callback. Reason: pyqtSignal is FIFO with no
    # coalescing, so producers faster than the painter (fish 25 fps, room 25 fps
    # camera + 25 Hz redraws from foma_location) build an unbounded backlog,
    # giving a growing real-time lag in the GUI. The timer pulls the latest
    # frame at the display rate; older frames are discarded by construction.
    services_updated = pyqtSignal(dict)
    go_home_state_signal = pyqtSignal(bool)

    def __init__(self):
        super(MainWindow, self).__init__()

        # Rospy configs
        self.__init_subscriptions_and_services()

        self.setWindowTitle("FOMA Trial control")
        self.drag_start = self.pos()
        self.closeEvent = self.__on_close_click
        
        self.__init_attributes()
        self.__init_widgets()
        self.__init_layouts()
        self.__init_signals()
        self.__init_service_checker()

    def __init_signals(self):
        self.services_updated.connect(self.__update_services)
        self.go_home_state_signal.connect(self.__update_go_home_state)

        # Push the initial camera rotation once the camera node has had time to
        # subscribe, so the recorded video starts at the configured alignment.
        QTimer.singleShot(2000, self.__publish_camera_rotation)

        # Latest-frame refs; written by ROS subscriber threads, read by the
        # display timer on the GUI thread. ndarray ref assignment is atomic
        # under the GIL, so no lock is needed.
        self.__latest_fish = None
        self.__latest_room = None

        self.__display_timer = QTimer(self)
        self.__display_timer.setTimerType(Qt.PreciseTimer)
        self.__display_timer.timeout.connect(self.__pump_displays)
        self.__display_timer.start(40)  # 25 Hz display refresh

        # Trial timer: ticks once per second while a trial is running
        self.__trial_timer = QTimer(self)
        self.__trial_timer.timeout.connect(self.__update_trial_timer)

    def __pump_displays(self):
        fish = self.__latest_fish
        if fish is not None:
            self.__update_left_display(fish)
        room = self.__latest_room
        if room is not None:
            self.__update_right_display(room)

    def __init_attributes(self):
        self.__room_camera_frame_shape = tuple(rospy.get_param('/ROOM_CAMERA_FRAME_SHAPE'))
        self.__room_floor_map_shape    = tuple(rospy.get_param('/ROOM_FLOOR_MAP_SHAPE'))
        self.__room_map_frame_shape    = tuple(rospy.get_param('/ROOM_MAP_FRAME_SHAPE'))

        # Images and locations
        self.__foma_img_location = None
        self.__foma_world_location = None
        self.__room_image = None
        self.__room_map = np.ones((self.__room_map_frame_shape[1], self.__room_map_frame_shape[0], 3), dtype=np.uint8) * 255
        self.__fish_state = None
        self.__fish_image = None

        # Windows
        self.__manual_control_window = None
        self.__feeding_load_window = None

        # Motor Control
        self.__velocity = Twist()
        self.__foma_speed = Twist()
        self.__blocked_directions = None

        # Services
        self.__motor_control_system_check = None
        self.__dim_lights = None
        self.__feed = None
        self.__empty_feeder = None
        self.__bypass_lidar = None
        self.__go_home_enable = None
        self.__go_home_active = False
        self.__motor_set_speed = None
        self.__motor_set_mode = None

        # Trial Control
        self.__ongoing_trial = False
        self.__session_folder = None
        self.__current_trial = 0

        # Experiment protocol (loaded from ~/foma_protocols/*.json). None until
        # the operator loads or creates one; New Session nags if still None.
        self.__active_protocol = None
        self.__active_protocol_path = None

        # Camera-to-room alignment (deg CW), baked into the recorded foma_video
        # by video_camera_node. Two summed parts:
        #   __cam_align_offset  = manual mounting offset (operator "Align" control)
        #   __cam_heading       = cumulative COMMANDED body rotation (reset spins),
        #                         so the video counter-rotates to stay room-aligned.
        # Manual drift-correction fixes are intentionally NOT tracked here.
        self.__cam_align_offset = float(rospy.get_param('/FOMA_VIDEO_ROTATION_DEG', 90.0))
        self.__cam_heading = 0.0

        # Open-loop rotate rate (deg/s) used to time reset rotations. Calibrate
        # on hardware; see __do_reset_rotation.
        self.__reset_rotate_speed = float(rospy.get_param('/RESET_ROTATE_DEG_PER_SEC', 45.0))
        self.__reset_rotate_cmd = float(rospy.get_param('/RESET_ROTATE_CMD', 1.0))

        # Trial timer
        self.__trial_cap_default = 600  # default trial cap = 10 minutes
        self.__trial_cap_seconds = self.__trial_cap_default
        self.__trial_start_time = None
        self.__trial_cap_reached = False
        self.__trial_popup = None

    def __init_layouts(self):
        # Top-Left (Fish Camera)
        self.__TL_layout = QVBoxLayout()
        self.__TL_layout.addWidget(self.__fish_image_label, alignment=Qt.AlignCenter)
        self.__TL_layout.addWidget(self.__left_image_frame)#, alignment=Qt.AlignCenter)

        self.__TL_widget = QFrame()
        self.__TL_widget.setFrameStyle(QFrame.Shape.Box | QFrame.Shadow.Raised)
        self.__TL_widget.setLineWidth(2)
        self.__TL_widget.setLayout(self.__TL_layout)

        # Top-Right (Room Camera)
        self.__TR_layout = QVBoxLayout()
        self.__TR_layout.addWidget(self.__room_image_label, alignment=Qt.AlignCenter)
        self.__TR_layout.addWidget(self.__top_right_image)#, alignment=Qt.AlignCenter)
        # self.__TR_layout.addStretch()

        self.__TR_widget = QFrame()
        self.__TR_widget.setFrameStyle(QFrame.Shape.Box | QFrame.Shadow.Raised)
        self.__TR_widget.setLineWidth(2)
        self.__TR_widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.__TR_widget.setLayout(self.__TR_layout)

        # Bottom-Left (Settings)
        self.__BL_layout = QGridLayout()
        self.__BL_layout.addWidget(self.__lights_label, 0, 0, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__lights_slider, 1, 0, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__feed_button, 0, 1, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__feed_loading_button, 1, 1, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__manual_control_button, 0, 2, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__go_home_button, 1, 2, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__show_fish_direction_cb, 0, 3, 1, 1, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__show_foma_direction_cb, 1, 3, 1, 1, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__room_display_group, 0, 4, 2, 1, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__protocol_button, 0, 5, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__protocol_name_label, 1, 5, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__align_group, 0, 6, 2, 1, alignment=Qt.AlignCenter)

        self.__BL_widget = QFrame()
        self.__BL_widget.setFrameStyle(QFrame.Shape.Box | QFrame.Shadow.Raised)
        self.__BL_widget.setLineWidth(2)
        self.__BL_widget.setLayout(self.__BL_layout)

        # Bottom-Center (Display)
        self.__BC_layout = QGridLayout()
        self.__BC_layout.addWidget(self.__subject_id_text_label, 0, 0, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__subject_id_value_label, 0, 1, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__trial_num_text_label, 1, 0, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__trial_num_value_label, 1, 1, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__trial_timer_text_label, 2, 0, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__trial_timer_value_label, 2, 1, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__times_fed_text_label, 3, 0, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__times_fed_value_label, 3, 1, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__foma_img_position_text_label, 4, 0, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__foma_img_position_value_label, 4, 1, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__foma_room_position_text_label, 5, 0, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__foma_room_position_value_label, 5, 1, alignment=Qt.AlignCenter)
        
        self.__BC_widget = QFrame()
        self.__BC_widget.setFrameStyle(QFrame.Shape.Box | QFrame.Shadow.Raised)
        self.__BC_widget.setLineWidth(2)
        self.__BC_widget.setLayout(self.__BC_layout)

        # Bottom-Right (Control Buttons)
        self.__BR_layout = QGridLayout()
        self.__BR_layout.addWidget(self.__start_button, 0, 0, alignment=Qt.AlignCenter)
        self.__BR_layout.addWidget(self.__pause_button, 0, 1, alignment=Qt.AlignCenter)
        self.__BR_layout.addWidget(self.__reset_button, 1, 0, alignment=Qt.AlignCenter)
        self.__BR_layout.addWidget(self.__close_button, 1, 1, alignment=Qt.AlignCenter)

        self.__BR_widget = QFrame()
        self.__BR_widget.setFrameStyle(QFrame.Shape.Box | QFrame.Shadow.Raised)
        self.__BR_widget.setLineWidth(2)
        self.__BR_widget.setLayout(self.__BR_layout)

        # Main Layout
        main_layout = QGridLayout()
        main_layout.addWidget(self.__TL_widget, 0, 0, 1, 2)
        main_layout.addWidget(self.__TR_widget, 0, 2, 1, 2)
        main_layout.addWidget(self.__BL_widget, 1, 0, 1, 2)
        main_layout.addWidget(self.__BC_widget, 1, 2, 1, 1)
        main_layout.addWidget(self.__BR_widget, 1, 3, 1, 1)

        # ensure all 4 columns participate in sizing
        for i in range(4):
            main_layout.setColumnStretch(i, 1)

        main_layout.setSpacing(10)
        main_layout.setContentsMargins(10, 10, 10, 10)
        main_layout.setRowStretch(0, 5)
        main_layout.setRowStretch(1, 1)

        widget = QWidget()
        widget.setLayout(main_layout)
        self.setCentralWidget(widget)

    def __init_widgets(self):
        self.__init_settings_widgets()
        self.__init_data_widgets()
        self.__init_control_widgets()

    def __init_settings_widgets(self):
        # Feed button init
        self.__feed_button = QPushButton()
        self.__feed_button.setText("Feed")
        self.__feed_button.clicked.connect(lambda: self.__on_feed_click())
        self.__feed_button.setDisabled(True)

        # Lights slider init
        self.__lights_slider = QSlider(Qt.Horizontal)
        self.__lights_slider.setMinimum(0)
        self.__lights_slider.setMaximum(1)
        self.__lights_slider.setTickPosition(QSlider.TicksAbove|QSlider.TicksBelow)
        self.__lights_slider.setPageStep(1)
        self.__lights_slider.setMaximumHeight(50)
        self.__lights_slider.setDisabled(True)
        self.__lights_slider.setValue(0)

        # Lights slider label init
        self.__lights_label = QLabel("Lights dimming")
        font = self.__lights_label.font()
        self.__lights_label.setAlignment(Qt.AlignHCenter)

        # Manual Control button init
        self.__manual_control_button = QPushButton()
        self.__manual_control_button.setText("Manual Control")
        self.__manual_control_button.setMaximumHeight(50)
        self.__manual_control_button.clicked.connect(self.__init_manual_control_window)
        self.__manual_control_button.setDisabled(True)

        # Manual Control label init
        self.__manual_control_label = QLabel("Manual Control")
        font = self.__manual_control_label.font()
        self.__manual_control_label.setAlignment(Qt.AlignHCenter)

        # Go Home button init (main GUI)
        self.__go_home_button = QPushButton()
        self.__go_home_button.setText("Go Home")
        self.__go_home_button.setMaximumHeight(50)
        self.__go_home_button.clicked.connect(self.__start_go_home)
        self.__go_home_button.setDisabled(True)

        self.__feed_loading_button = QPushButton()
        self.__feed_loading_button.setText("Load Feeder")
        self.__feed_loading_button.setMaximumHeight(50)
        self.__feed_loading_button.clicked.connect(self.__init_feeding_load_window)
        self.__feed_loading_button.setDisabled(True)

        # Fish image init — OpenGL surface; Qt does GPU blit + scale on repaint.
        self.__left_image_frame = GLImageWidget()
        
        # Fish image label init
        self.__fish_image_label = QLabel("Fish Camera")
        font = self.__fish_image_label.font()
        font.setPointSize(15)
        self.__fish_image_label.setFont(font)
        self.__fish_image_label.setAlignment(Qt.AlignHCenter)
        self.__left_image_frame.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        # Room image init — OpenGL surface; Qt does GPU blit + scale on repaint.
        self.__top_right_image = GLImageWidget()
        
        # Room image label init
        self.__room_image_label = QLabel("Room Camera")
        font = self.__room_image_label.font()
        font.setPointSize(15)
        self.__room_image_label.setFont(font)
        self.__room_image_label.setAlignment(Qt.AlignHCenter)
        self.__room_image_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        # Add radio buttons for toggling direction display
        self.__show_fish_direction_cb = QCheckBox("Show Fish Direction")
        self.__show_fish_direction_cb.setChecked(True)

        # Add radio buttons for toggling direction display
        self.__show_foma_direction_cb = QCheckBox("Show FOMA Direction")
        self.__show_foma_direction_cb.setChecked(True)

        # Add radio buttons for toggling direction display
        self.__room_camera_display_rb = QRadioButton("Camera")
        self.__map_display_rb = QRadioButton("Map")
        self.__room_camera_display_rb.setChecked(True)

        # Create and add radio buttons to layout
        room_display_layout = QGridLayout()
        room_display_layout.addWidget(self.__room_camera_display_rb, 0, 0, alignment=Qt.AlignCenter)
        room_display_layout.addWidget(self.__map_display_rb, 0, 1, alignment=Qt.AlignCenter)
        
        # Create a group box for the radio buttons and set the layout
        self.__room_display_group = QGroupBox("Top-Right Display")
        self.__room_display_group.setLayout(room_display_layout)

        # Protocol manager button (top-level: load/create/edit/save protocols)
        self.__protocol_button = QPushButton("Protocol")
        self.__protocol_button.setMaximumHeight(50)
        self.__protocol_button.clicked.connect(self.__open_protocol_manager)

        # Active-protocol name label
        self.__protocol_name_label = QLabel("Protocol: (none)")
        self.__protocol_name_label.setAlignment(Qt.AlignHCenter)

        # Manual camera-align control: nudges the mounting offset by 90 deg CW.
        # Baked into the recorded foma_video via fish_camera/set_rotation.
        self.__align_ccw_button = QPushButton("⟲ Align")
        self.__align_ccw_button.setMaximumHeight(50)
        self.__align_ccw_button.setToolTip("Rotate FOMA camera 90° CCW (recorded video)")
        self.__align_ccw_button.clicked.connect(lambda: self.__nudge_camera_align(-90))

        self.__align_cw_button = QPushButton("Align ⟳")
        self.__align_cw_button.setMaximumHeight(50)
        self.__align_cw_button.setToolTip("Rotate FOMA camera 90° CW (recorded video)")
        self.__align_cw_button.clicked.connect(lambda: self.__nudge_camera_align(90))

        align_layout = QHBoxLayout()
        align_layout.addWidget(self.__align_ccw_button)
        align_layout.addWidget(self.__align_cw_button)
        self.__align_group = QGroupBox("Camera Align")
        self.__align_group.setLayout(align_layout)

    def __init_data_widgets(self):
        # Subject ID label init
        self.__subject_id_text_label = QLabel("Subject ID:")
        self.__subject_id_text_label.setAlignment(Qt.AlignHCenter)

        self.__subject_id_value_label = QLabel("N/A")
        self.__subject_id_value_label.setAlignment(Qt.AlignHCenter)

        # Trial number label init
        self.__trial_num_text_label = QLabel("Trial #:")
        self.__trial_num_text_label.setAlignment(Qt.AlignHCenter)

        self.__trial_num_value_label = QLabel("N/A")
        self.__trial_num_value_label.setAlignment(Qt.AlignHCenter)

        # Trial timer label init
        self.__trial_timer_text_label = QLabel("Trial Time:")
        self.__trial_timer_text_label.setAlignment(Qt.AlignHCenter)

        self.__trial_timer_value_label = QLabel("00:00")
        self.__trial_timer_value_label.setAlignment(Qt.AlignHCenter)

        # Times fed label init
        self.__times_fed_text_label = QLabel("Times Fed:")
        self.__times_fed_text_label.setAlignment(Qt.AlignHCenter)

        self.__times_fed_value_label = QLineEdit("N/A")
        self.__times_fed_value_label.setAlignment(Qt.AlignHCenter)
        self.__times_fed_value_label.setValidator(QDoubleValidator(0, 9999, 0))
        self.__times_fed_value_label.editingFinished.connect(self.__on_times_fed_edited)

        # FOMA image position label init
        self.__foma_img_position_text_label = QLabel("FOMA Image Position(X,Y):")
        self.__foma_img_position_text_label.setAlignment(Qt.AlignHCenter)

        # FOMA position value label init
        self.__foma_img_position_value_label = QLabel("N/A")
        self.__foma_img_position_value_label.setAlignment(Qt.AlignHCenter)

        # FOMA room position label init
        self.__foma_room_position_text_label = QLabel("FOMA Room Position(X,Y):")
        self.__foma_room_position_text_label.setAlignment(Qt.AlignHCenter)

        # FOMA position value label init
        self.__foma_room_position_value_label = QLabel("N/A")
        self.__foma_room_position_value_label.setAlignment(Qt.AlignHCenter)

    def __init_control_widgets(self):
        # Start button init
        self.__start_button = QPushButton()
        self.__start_button.setText("Start")
        self.__start_button.setDisabled(False)
        self.__start_button.setMaximumHeight(50)
        self.__start_button.clicked.connect(self.__on_start_click)

        # Stop button init
        self.__pause_button = QPushButton()
        self.__pause_button.setText("Pause")
        self.__pause_button.setDisabled(True)
        self.__pause_button.setMaximumHeight(50)
        self.__pause_button.clicked.connect(self.__on_pause_click)

        # Reset button init
        self.__reset_button = QPushButton()
        self.__reset_button.setText("Reset")
        self.__reset_button.setDisabled(True)
        self.__reset_button.setMaximumHeight(50)
        self.__reset_button.clicked.connect(self.__on_reset_click)

        # Close button init
        self.__close_button = QPushButton()
        self.__close_button.setText("Close")
        self.__close_button.setDisabled(False)
        self.__close_button.setMaximumHeight(50)
        self.__close_button.clicked.connect(self.__on_close_click)

    def __init_subscriptions_and_services(self):
        rospy.Subscriber('fish_camera/image', CompressedImage, self.__update_fish_image, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('fish_detection/state', TwistStamped, self.__update_fish_state, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('ceiling_camera/image', CompressedImage, self.__update_room_image, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('localization/location', FomaLocation, self.__update_foma_location, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('lidar/blocked', Int16MultiArray, self.__update_blocked_directions, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('motor_control/speed', TwistStamped, self.__update_foma_speed, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('go_home/enabled', Bool, self.__on_go_home_state, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('fish_feeder/feed_inc', TriggerResponse, self.__update_feeder_status, queue_size=1, tcp_nodelay=True)
        self.__motor_control_twist = rospy.Publisher('motor_control/twist', Twist, queue_size=1, tcp_nodelay=True)
        self.__motor_control_dir = rospy.Publisher('motor_control/angle', Float32, queue_size=1, tcp_nodelay=True)
        self.__motor_control_vector = rospy.Publisher('motor_control/vector', Vector3, queue_size=1, tcp_nodelay=True)
        self.__control_mode_pub = rospy.Publisher("control/mode", StringMsg, queue_size=1)
        self.__event_pub = rospy.Publisher('trial_events', TrialEvent, queue_size=100)
        # Live camera rotation (deg CW) -> video_camera_node bakes it into the
        # published/recorded foma_video so the disk video is room-aligned.
        self.__cam_rotation_pub = rospy.Publisher('fish_camera/set_rotation', Float32, queue_size=1)

        # Writer services - one for each writer node
        self.__writer_services = [
            rospy.ServiceProxy('csv_writer_foma_location/write', Write),
            rospy.ServiceProxy('csv_writer_fish_location/write', Write),
            rospy.ServiceProxy('csv_writer_foma_speed/write', Write),
            rospy.ServiceProxy('csv_writer_lidar/write', Write),
            rospy.ServiceProxy('room_recorder/write', Write),
            rospy.ServiceProxy('video_writer_foma/write', Write),
            rospy.ServiceProxy('video_writer_room_map/write', Write),
            rospy.ServiceProxy('event_writer/write', Write),
        ]
        
    def __init_manual_control_window(self):
        self.__motor_set_mode("manual")
        self.__motor_set_speed(1.0)
        self.__bypass_lidar(False)
        
        # Log manual control start
        self.__log_event("manual_control", "Manual control window opened")

        # [ADDED] Manual override always stops GoHome.
        if self.__go_home_enable is not None:
            self.__go_home_enable(False)

        # Log manual control start
        self.__log_event("manual_control", "Manual control window opened")

        self.__manual_control_window = QDialog(self)
        self.__manual_control_window.setWindowTitle("Manual Robot Control")
        self.__manual_control_window.setFixedSize(300, 300)
        self.__manual_control_window.setWindowModality(Qt.ApplicationModal)

        def on_close(event):
            if self.__ongoing_trial:
                self.__motor_set_mode("trial")
            else:
                self.__motor_set_mode("idle")
            self.__motor_control_twist.publish(Twist())
            self.__motor_set_speed(1.0)
            self.__bypass_lidar(False)
            self.__velocity_timer.stop()
            self.__velocity = Twist()
            
            # Log manual control end
            self.__log_event("manual_control", "Manual control window closed")

            self.__manual_control_window = None

            event.accept()

        def on_key_press(event):

            key = event.key()
            # Map numpad keys and +/-
            key_to_angle = {
                Qt.Key_8: 0,
                Qt.Key_2: 180,
                Qt.Key_4: 90,
                Qt.Key_6: 270,
                Qt.Key_7: 45,
                Qt.Key_9: 315,
                Qt.Key_1: 135,
                Qt.Key_3: 225,
                Qt.Key_Plus: -2,  # ccw
                Qt.Key_Minus: -1  # cw
            }
            if key in key_to_angle:
                if event.type() == QEvent.KeyPress:
                    angle = key_to_angle[key]
                    self.__update_velocity(True, angle)
                    event.accept()
                elif event.type() == QEvent.KeyRelease:
                    self.__update_velocity(False)
                    event.accept()
            else:
                event.ignore()

        self.__manual_control_window.closeEvent = on_close
        self.__manual_control_window.keyPressEvent = on_key_press
        self.__manual_control_window.keyReleaseEvent = on_key_press

        control_layout = QGridLayout()

        # Direction buttons
        forward_button = QPushButton("↑")
        backward_button = QPushButton("↓")
        left_button = QPushButton("←")
        right_button = QPushButton("→")
        cw_button = QPushButton("↻")
        ccw_button = QPushButton("↺")
        forward_left_button = QPushButton("↖")
        forward_right_button = QPushButton("↗")
        backward_left_button = QPushButton("↙")
        backward_right_button = QPushButton("↘")
        bypass_lidar_label = QLabel("Bypass LIDAR")
        bypass_lidar_checkbox = QCheckBox()
        speed_control_label = QLabel("Speed Control")
        speed_control_textbox = QLineEdit()
        speed_control_button = QPushButton("Set")
        
        speed_control_textbox.setPlaceholderText("1.0")
        speed_control_textbox.setValidator(QDoubleValidator(0.0, 1.0, 2))
        def set_speed():
            try:
                speed = float(speed_control_textbox.text())
                self.loginfo(f"Speed set to: {speed}")
                self.__motor_set_speed(speed)
                # self.__speed = speed
            except ValueError:
                self.logwarn("Invalid speed value")

        control_layout.addWidget(forward_left_button, 0, 0)
        control_layout.addWidget(forward_button, 0, 1, 1, 2)
        control_layout.addWidget(forward_right_button, 0, 3)
        control_layout.addWidget(left_button, 1, 0)
        control_layout.addWidget(cw_button, 1, 1)
        control_layout.addWidget(ccw_button, 1, 2)
        control_layout.addWidget(right_button, 1, 3)
        control_layout.addWidget(backward_left_button, 2, 0)
        control_layout.addWidget(backward_button, 2, 1, 1, 2)
        control_layout.addWidget(backward_right_button, 2, 3)
        control_layout.addWidget(bypass_lidar_label, 3, 0, 1, 2)
        control_layout.addWidget(bypass_lidar_checkbox, 3, 2, 1, 2)
        control_layout.addWidget(speed_control_label, 4, 0, 1, 2)
        control_layout.addWidget(speed_control_textbox, 4, 2)
        control_layout.addWidget(speed_control_button, 4, 3)

        forward_button.pressed.connect(lambda: self.__update_velocity(True,0))
        forward_button.released.connect(lambda: self.__update_velocity(False))
        backward_button.pressed.connect(lambda: self.__update_velocity(True, 180))
        backward_button.released.connect(lambda: self.__update_velocity(False))
        left_button.pressed.connect(lambda: self.__update_velocity(True, 90))
        left_button.released.connect(lambda: self.__update_velocity(False))
        right_button.pressed.connect(lambda: self.__update_velocity(True, 270))
        right_button.released.connect(lambda: self.__update_velocity(False))
        forward_left_button.pressed.connect(lambda: self.__update_velocity(True, 45))
        forward_left_button.released.connect(lambda: self.__update_velocity(False))
        forward_right_button.pressed.connect(lambda: self.__update_velocity(True, 315))
        forward_right_button.released.connect(lambda: self.__update_velocity(False))
        backward_left_button.pressed.connect(lambda: self.__update_velocity(True, 135))
        backward_left_button.released.connect(lambda: self.__update_velocity(False))
        backward_right_button.pressed.connect(lambda: self.__update_velocity(True, 225))
        backward_right_button.released.connect(lambda: self.__update_velocity(False))
        cw_button.pressed.connect(lambda: self.__update_velocity(True, -1))
        cw_button.released.connect(lambda: self.__update_velocity(False))
        ccw_button.pressed.connect(lambda: self.__update_velocity(True, -2))
        ccw_button.released.connect(lambda: self.__update_velocity(False))
        speed_control_button.clicked.connect(set_speed)

        bypass_lidar_checkbox.stateChanged.connect(lambda state: self.__bypass_lidar(state == Qt.Checked))
        
        self.__velocity_timer = QTimer(self)
        self.__velocity_timer.timeout.connect(self.__publish_velocity)
        self.__velocity_timer.start(50)  # Call every 100ms

        self.__manual_control_window.setLayout(control_layout)
        self.__manual_control_window.show()

    def __update_feeder_status(self, msg: TriggerResponse):
        if msg.success:
            try:
                times_fed = int(self.__times_fed_value_label.text()) if self.__times_fed_value_label.text() != "N/A" else 0
                times_fed += 1
                self.__times_fed_value_label.setText(str(times_fed))
                self.__log_event("feeder_fed", f"Feeder fed. Total times fed: {times_fed}")
            except ValueError:
                self.logwarn("Received invalid times fed value from feeder status update")
        else:
            self.logwarn(f"Feeder reported failure: {msg.message}")

    def __on_go_home_state(self, msg: Bool):
        self.go_home_state_signal.emit(bool(msg.data))

    def __update_go_home_state(self, active: bool):
        self.__go_home_active = active
        self.__go_home_button.setText("Stop Go Home" if active else "Go Home")

    def __start_go_home(self):
        """Toggle go home — starts if idle, stops if already running."""
        if self.__go_home_enable is None:
            self.logwarn("GoHome service not available")
            return
        if self.__go_home_active:
            try:
                self.__go_home_enable(False)
            except Exception as e:
                self.logwarn(f"Failed to stop GoHome: {e}")
        else:
            if self.__manual_control_window is not None:
                self.__motor_control_twist.publish(Twist())
                if hasattr(self, '_MainWindow__velocity_timer') and self.__velocity_timer is not None:
                    self.__velocity_timer.stop()
                self.__manual_control_window.close()
            try:
                if self.__motor_set_speed is not None:
                    self.__motor_set_speed(1.0)
                self.__go_home_enable(True)
            except Exception as e:
                self.logwarn(f"Failed to start GoHome: {e}")

    def __init_feeding_load_window(self):
        rospy.wait_for_service('fish_feeder/feed')
        self.__feeding_load_window = QDialog(self)
        self.__feeding_load_window.setWindowTitle("Load feeder")
        self.__feeding_load_window.setFixedSize(300, 300)
        self.__feeding_load_window.setWindowModality(Qt.ApplicationModal)
        step = -1

        def empty_feeder():
            if self.__empty_feeder is not None:
                self.__empty_feeder()

        def on_key_press(event):
            """
            Handle key press events for robot control.
            """
            key = event.key()
            if key == Qt.Key_Return and step!=-1:  # Enter
                next_step()
            else:
                event.ignore()
        
        def next_step():
            nonlocal step
            if step in range(4):
                # Feed 6 times for steps 0-3 (24 total)
                for _ in range(6):
                    self.__feed()
                step += 1
                step_label.setText(f"Step: {step}/5")
            elif step == 4:
                # Feed 2 times for step 4 (26 total = 32 holes - 6 visible slots)
                # for _ in range(2):
                #     self.__feed()
                step = -1
                empty_button.setDisabled(False)
                step_label.setText("Finished Loading")
                enter_label.setVisible(False)

        self.__feeding_load_window.keyPressEvent = on_key_press

        control_layout = QGridLayout()

        empty_button = QPushButton("Empty Feeder")
        start_load_button = QPushButton("Start Load")
        step_label = QLabel()
        enter_label = QLabel("Press Enter to continue")
        step_label.setVisible(False)
        enter_label.setVisible(False)

        def on_start_click():
            nonlocal step
            empty_button.setDisabled(True)
            step_label.setText("Step: 0/5")
            step_label.setVisible(True)
            enter_label.setVisible(True)
            step = 0
            self.__feeding_load_window.setFocusPolicy(Qt.StrongFocus)
            self.__feeding_load_window.setFocus()
        
        control_layout.addWidget(empty_button, 0, 0)
        control_layout.addWidget(start_load_button, 1, 0)
        control_layout.addWidget(step_label, 2, 0)
        control_layout.addWidget(enter_label, 3, 0)

        empty_button.pressed.connect(empty_feeder)
        start_load_button.pressed.connect(on_start_click)

        self.__feeding_load_window.setLayout(control_layout)
        self.__feeding_load_window.show()

    def __init_service_checker(self):
        def checker_loop():
            # list of tuples: (attr_name, ros_service_name, srv_type)
            services = [
                ('__feed',                    'fish_feeder/feed',        Trigger),
                ('__empty_feeder',            'fish_feeder/empty',       Trigger),
                ('__dim_lights',              'light_dimmer/change',     Float),
                ('__motor_control_system_check','motor_control/system_check', Check),
                ('__motor_set_speed',        'motor_control/set_speed', Float),
                ('__motor_set_mode',         'motor_control/set_mode',  String),
                ('__bypass_lidar',            'motor_control/bypass_lidar', SetBool),
                ('__go_home_enable', 'go_home/enable', SetBool),
            ]
            while not rospy.is_shutdown():
                status = {}
                for attr, name, srv_type in services:
                    try:
                        # quick timeout so we don’t block for a full second
                        rospy.wait_for_service(name, timeout=0.2)
                        status[attr] = rospy.ServiceProxy(name, srv_type)
                    except Exception:
                        status[attr] = None
                # emit back to the GUI
                self.services_updated.emit(status)
                time.sleep(1)

        t = threading.Thread(target=checker_loop, daemon=True)
        t.start()

    def __on_times_fed_edited(self):
        """Log when the times fed counter is manually edited."""
        self.__log_event("times_fed_edited", f"Times fed manually set to {self.__times_fed_value_label.text()}")

    def __log_event(self, event_type, details=""):
        """Publish an event to event_writer_node, which writes it to the trial CSV."""
        msg = TrialEvent(stamp=rospy.Time.now(), event_type=event_type, details=details)
        self.__event_pub.publish(msg)

    def __update_trial_timer(self):
        """Tick the trial timer display; pop the cap-reached dialog once."""
        if self.__trial_start_time is None:
            return
        elapsed = int(time.time() - self.__trial_start_time)
        m, s = divmod(elapsed, 60)
        self.__trial_timer_value_label.setText(f"{m:02d}:{s:02d}")
        if not self.__trial_cap_reached and elapsed >= self.__trial_cap_seconds:
            self.__trial_cap_reached = True
            self.__log_event("trial_time_up",
                             f"Trial cap of {self.__trial_cap_seconds}s reached")
            self.__show_trial_up_popup()

    def __show_trial_up_popup(self):
        """Non-modal popup; trial and timer keep running while operator decides."""
        if self.__trial_popup is not None:
            return
        box = QMessageBox(self)
        box.setWindowTitle("Trial Time Up")
        box.setIcon(QMessageBox.Warning)
        box.setText("Trial time is up.\nThe trial and timer keep running until you choose.")
        reset_btn = box.addButton("Reset", QMessageBox.AcceptRole)
        snooze_btn = box.addButton("Snooze +1 min", QMessageBox.RejectRole)
        box.setWindowModality(Qt.NonModal)

        def handle(btn):
            self.__trial_popup = None
            if btn == reset_btn:
                self.__log_event("trial_time_up_reset", "Operator reset trial from cap dialog")
                self.__on_reset_click()
            elif btn == snooze_btn:
                self.__trial_cap_seconds += 60
                self.__trial_cap_reached = False
                self.__log_event("trial_time_up_snooze",
                                 f"Snoozed; new cap {self.__trial_cap_seconds}s")

        box.buttonClicked.connect(handle)
        self.__trial_popup = box
        box.show()

    def __update_velocity(self, is_pressed: bool, direction: int = 0):
        """
        Update robot velocity based on button presses.
        """
        if is_pressed:
            if direction >= 0:
                # Convert direction (degrees) to radians for vector calculation
                radians = math.radians(direction)
                self.__velocity.linear.x = -math.sin(radians)
                self.__velocity.linear.y = math.cos(radians)
                self.__velocity.angular.z = 0
    
            else:
                self.__velocity.linear.x = 0
                self.__velocity.linear.y = 0
                if direction == -1: # "cw"
                    self.__velocity.angular.z = 1
                elif direction == -2: # "ccw":
                    self.__velocity.angular.z = -1
        else:
            self.__velocity.linear.x = 0
            self.__velocity.linear.y = 0
            self.__velocity.angular.z = 0

    def __publish_velocity(self):
        self.__motor_control_twist.publish(self.__velocity)

    def __update_fish_image(self, img_msg: CompressedImage):
        try:
            self.__fish_image = jpeg.decode(img_msg.data)
            # No emit/copy here — display timer reads __latest_fish and
            # discards backlog by definition.
            self.__latest_fish = self.__fish_image
        except Exception as e:
            self.logwarn(e)

    def __update_fish_state(self, state_msg: TwistStamped):
        state = state_msg.twist
        if state.angular == Vector3(0, 0, 0):
            self.__fish_state = None
        else:
            self.__fish_state = state

    def __update_room_image(self, img_msg: CompressedImage):
        try:
            bgr = jpeg.decode(img_msg.data)
            self.__room_image = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            self.__latest_room = self.__room_image
        except Exception as e:
            self.logwarn(f"Unexpected error in update_room_image: {e}")

    def __update_foma_location(self, location: FomaLocation):
        # Convert normalized locations (0..1) to pixel coordinates
        self.__foma_img_location = Vector3(
            location.image.x * self.__room_camera_frame_shape[1],
            location.image.y * self.__room_camera_frame_shape[0],
            0
        )
        self.__foma_world_location = Vector3(
            location.world.x * self.__room_map_frame_shape[1],
            location.world.y * self.__room_map_frame_shape[0],
            0
        )
        
        if self.__room_map is not None:
            # Ensure coordinates stay within bounds
            x = np.clip(self.__foma_world_location.x, 0, self.__room_map_frame_shape[1] - 1).astype(int)
            y = np.clip(self.__foma_world_location.y, 0, self.__room_map_frame_shape[0] - 1).astype(int)
            cv2.circle(self.__room_map, (x, y), 2, (0, 255, 0), -1)

        # Update the FOMA room position label
        self.__foma_room_position_value_label.setText(f"({round(location.world.x * self.__room_floor_map_shape[1])}, {round(location.world.y * self.__room_floor_map_shape[0])})")
        self.__foma_img_position_value_label.setText(f"({round(self.__foma_img_location.x)}, {round(self.__foma_img_location.y)})")

        # Display timer already redraws at 25 Hz; no need to push another
        # frame here. The dot will appear on the next paint with no growing
        # backlog.

    def __update_foma_speed(self, speed: TwistStamped):
        self.__foma_speed = speed.twist

    def __update_blocked_directions(self, blocked: Int16MultiArray):
        self.__blocked_directions = blocked.data

    def __update_left_display(self, frame: np.ndarray):
        # 1) nothing to do if no frame
        if frame is None:
            return

        h, w, ch = frame.shape
        
        if self.__blocked_directions is not None:
            for angle in self.__blocked_directions:
                cx, cy = w // 2, h // 2
                delta_deg = 0.5
                # define the two boundary angles
                angles = (angle - delta_deg, angle + delta_deg)
                pts = []

                for ang in angles:
                    # remap so that 0° = up, CCW positive
                    math_ang = math.radians(ang + 90)
                    dx = math.cos(math_ang)
                    dy = -math.sin(math_ang)

                    # collect positive t‘s for intersection with each border
                    ts = []

                    # vertical borders x=0 and x=width
                    if abs(dx) > 1e-6:
                        t1 = (0 - cx) / dx
                        t2 = (w - cx) / dx
                        if t1 > 0: ts.append(t1)
                        if t2 > 0: ts.append(t2)

                    # horizontal borders y=0 and y=height
                    if abs(dy) > 1e-6:
                        t3 = (0 - cy) / dy
                        t4 = (h - cy) / dy
                        if t3 > 0: ts.append(t3)
                        if t4 > 0: ts.append(t4)

                    if not ts:
                        # ray is parallel to all borders?
                        continue

                    t_min = min(ts)
                    x_edge = int(cx + t_min * dx)
                    y_edge = int(cy + t_min * dy)
                    pts.append((x_edge, y_edge))

                # draw either the segment on the border or a dot if degenerate
                if len(pts) == 2:
                    cv2.line(frame, pts[0], pts[1], (255, 0, 0), 5)
                elif len(pts) == 1:
                    cv2.circle(frame, pts[0], 3, (255, 0, 0), -1)

        # 3) draw direction overlay if requested and we have a Twist state
        if self.__show_fish_direction_cb.isChecked() and self.__fish_state is not None:
            # extract position
            px = int(self.__fish_state.linear.x)
            py = int(self.__fish_state.linear.y)

            # extract direction vector
            dx = self.__fish_state.angular.x
            dy = self.__fish_state.angular.y

            # compute heading angle in degrees
            angle = math.degrees(math.atan2(dy, dx))

            # draw a red circle at (px,py)
            cv2.circle(frame, (px, py), 5, (0, 0, 255), -1)

            # draw the angle text
            cv2.putText(frame,
                        f"Dir: {angle:.1f}",
                        (px + 10, py - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (255, 255, 255),
                        1,
                        cv2.LINE_AA)

            # draw an arrow showing the heading
            length = 30
            ex = px + int(length * math.cos(math.radians(angle)))
            ey = py - int(length * math.sin(math.radians(angle)))
            cv2.arrowedLine(frame,
                            (px, py),
                            (ex, ey),
                            (0, 255, 0),
                            2,
                            tipLength=0.3)

        # Draw FOMA direction overlay if requested and we have a Twist state
        if self.__show_foma_direction_cb.isChecked() and self.__foma_speed is not None:
            # Extract linear and angular speeds
            linear_speed = math.sqrt(
                self.__foma_speed.linear.x**2 + self.__foma_speed.linear.y**2
            )
            angular_speed = self.__foma_speed.angular.z

            center_x, center_y = w // 2, h // 2

            # Draw linear speed arrow if linear part is not 0
            if linear_speed > 0:
            # Calculate direction angle
                angle = math.degrees(math.atan2(self.__foma_speed.linear.y, self.__foma_speed.linear.x))

                # Calculate arrow endpoint
                arrow_length = 30  # Length of the arrow
                end_x = int(center_x + arrow_length * math.cos(math.radians(angle)))
                end_y = int(center_y - arrow_length * math.sin(math.radians(angle)))

                # Draw the arrow
                cv2.arrowedLine(frame, (center_x, center_y), (end_x, end_y), (0, 255, 255), 2, tipLength=0.3)

                # Draw the speed text
                cv2.putText(frame,
                        f"{linear_speed:.2f}",
                        (end_x + 10, end_y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (255, 255, 255),
                        1,
                        cv2.LINE_AA)

            # Draw angular speed arrow if angular part is not 0
            if angular_speed != 0:
            # Define rotation arrow parameters
                radius = 30
                start_angle = 0
                end_angle = 270 if angular_speed > 0 else -270
                color = (255, 255, 0)

                # Draw the rotation arrow
                cv2.ellipse(frame, (center_x, center_y), (radius, radius), 0, start_angle, end_angle, color, 2)

                # Draw the angular speed text
                cv2.putText(frame,
                        f"{angular_speed:.2f}",
                        (center_x + radius + 10, center_y),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (255, 255, 255),
                        1,
                        cv2.LINE_AA)
                
        self.__left_image_frame.setFrame(frame)

    def __update_right_display(self, frame: np.ndarray):
        """Update room camera / trajectory map. GLImageWidget handles GPU
        blit + scale; we just hand it the latest frame."""
        if self.__room_camera_display_rb.isChecked() and frame is not None:
            if self.__foma_img_location is not None:
                cx = int(self.__foma_img_location.x)
                cy = int(self.__foma_img_location.y)
                cv2.circle(frame, (cx, cy), 5, (0, 255, 0), -1)
            self.__top_right_image.setFrame(frame)
        elif self.__map_display_rb.isChecked() and self.__room_map is not None:
            src = self.__room_map.copy()
            if self.__foma_world_location is not None:
                x = np.clip(self.__foma_world_location.x, 0, self.__room_map_frame_shape[1] - 1).astype(int)
                y = np.clip(self.__foma_world_location.y, 0, self.__room_map_frame_shape[0] - 1).astype(int)
                cv2.circle(src, (x, y), 2, (0, 0, 255), -1)
            self.__top_right_image.setFrame(src)

    def __update_services(self, status: dict):
        """
        status is a dict mapping attribute names to either a ServiceProxy or None:
          {
            '__feed':            <Trigger proxy> or None,
            '__dim_lights':      <Light proxy>   or None,
            '__motor_control_system_check': <Check proxy> or None,
            '__bypass_lidar':    <SetBool proxy> or None,
          }
        """
        # 1) fish_feeder/feed
        feed_proxy = status.get('__feed')
        # became available?
        if self.__feed is None and feed_proxy is not None:
            self.loginfo("Feeder service available - enabling buttons")
            self.__feed_button.setDisabled(False)
            self.__feed_loading_button.setDisabled(False)
            self.__feed = feed_proxy
        # went away?
        elif self.__feed is not None and feed_proxy is None:
            self.logerr("Feeder service unavailable - disabling buttons")
            self.__feed_button.setDisabled(True)
            self.__feed_loading_button.setDisabled(True)
            self.__feed = None

        # 1b) fish_feeder/empty
        empty_proxy = status.get('__empty_feeder')
        if self.__empty_feeder is None and empty_proxy is not None:
            self.loginfo("Empty feeder service available")
            self.__empty_feeder = empty_proxy
        elif self.__empty_feeder is not None and empty_proxy is None:
            self.logerr("Empty feeder service unavailable")
            self.__empty_feeder = None

        # 2) light_dimmer/change
        lights_proxy = status.get('__dim_lights')
        if self.__dim_lights is None and lights_proxy is not None:
            self.loginfo("Light dimming service available - enabling slider")
            self.__lights_slider.setDisabled(False)
            self.__dim_lights = lights_proxy
            self.__lights_slider.valueChanged.connect(lambda val: self.__on_lights_change(val))
        elif self.__dim_lights is not None and lights_proxy is None:
            self.logerr("Light dimming service unavailable - disabling slider")
            self.__lights_slider.setDisabled(True)
            self.__dim_lights = None

        # 3) motor_control/system_check
        motor_check_proxy = status.get('__motor_control_system_check')
        if self.__motor_control_system_check is None and motor_check_proxy is not None:
            self.loginfo("Manual control service available - enabling button")
            self.__manual_control_button.setDisabled(False)
            self.__motor_control_system_check = motor_check_proxy
        elif self.__motor_control_system_check is not None and motor_check_proxy is None:
            self.logerr("Manual control service unavailable - disabling button")
            self.__manual_control_button.setDisabled(True)
            self.__motor_control_system_check = None

        # 4) motor_control/bypass_lidar
        bypass_proxy = status.get('__bypass_lidar')
        if self.__bypass_lidar is None and bypass_proxy is not None:
            self.loginfo("Bypass‐LIDAR service available - enabling button")
            self.__manual_control_button.setDisabled(False)
            self.__bypass_lidar = bypass_proxy
        elif self.__bypass_lidar is not None and bypass_proxy is None:
            self.logerr("Bypass‐LIDAR service unavailable - disabling button")
            self.__manual_control_button.setDisabled(True)
            self.__bypass_lidar = None

        # [ADDED] Store GoHome enable service proxy when available.
        go_home_proxy = status.get('__go_home_enable')
        if self.__go_home_enable is None and go_home_proxy is not None:
            self.loginfo("GoHome enable service available")
            self.__go_home_enable = go_home_proxy
            self.__go_home_button.setDisabled(False)
        elif self.__go_home_enable is not None and go_home_proxy is None:
            self.logerr("GoHome enable service unavailable")
            self.__go_home_enable = None
            self.__go_home_button.setDisabled(True)

        # [ADDED] Store motor_control/set_speed service proxy when available.
        motor_set_speed_proxy = status.get('__motor_set_speed')
        if self.__motor_set_speed is None and motor_set_speed_proxy is not None:
            self.loginfo("Motor set speed service available")
            self.__motor_set_speed = motor_set_speed_proxy
        elif self.__motor_set_speed is not None and motor_set_speed_proxy is None:
            self.logerr("Motor set speed service unavailable")
            self.__motor_set_speed = None

        motor_set_mode_proxy = status.get('__motor_set_mode')
        if self.__motor_set_mode is None and motor_set_mode_proxy is not None:
            self.loginfo("Motor set mode service available")
            self.__motor_set_mode = motor_set_mode_proxy
        elif self.__motor_set_mode is not None and motor_set_mode_proxy is None:
            self.logerr("Motor set mode service unavailable")
            self.__motor_set_mode = None

    def __on_feed_click(self):
        """Wrapper for feed action to log event"""
        if self.__feed is not None:
            self.__feed()
            self.__log_event("feeding", "Manual feed triggered")
            # self.__times_fed_value_label.setText(str(int(self.__times_fed_value_label.text()) + 1))

    def __on_lights_change(self, val):
        """Wrapper for lights change to log event"""
        if self.__dim_lights is not None:
            brightness = int(255 * val / self.__lights_slider.maximum())
            self.__dim_lights(brightness)
            self.__log_event("light_control", f"Brightness set to {brightness}/255")

    def __find_latest_session(self):
        """
        Looks in ~/trial_output for the most recent session folder from today.
        Folder names are formatted as {%Y%m%d_%H%M}-{subject_id}.
        Returns (folder_path, subject_id, trial_count) or None if not found.
        """
        output_folder = os.path.expanduser('~/trial_output')
        if not os.path.exists(output_folder):
            return None
        
        today_prefix = datetime.datetime.now().strftime("%Y%m%d")
        candidates = []
        for name in os.listdir(output_folder):
            full_path = os.path.join(output_folder, name)
            if os.path.isdir(full_path) and name.startswith(today_prefix) and '-' in name:
                candidates.append((name, full_path))
        
        if not candidates:
            return None
        
        # Sort lexicographically — timestamp prefix makes this chronological
        candidates.sort(key=lambda x: x[0])
        latest_name, latest_path = candidates[-1]

        # Parse subject_id: everything after the first '-'
        subject_id = latest_name.split('-', 1)[1]

        # Count completed trial folders
        trial_nums = []
        for entry in os.listdir(latest_path):
            if os.path.isdir(os.path.join(latest_path, entry)) and entry.startswith('trial_'):
                try:
                    trial_nums.append(int(entry.split('_', 1)[1]))
                except ValueError:
                    pass
        trial_count = max(trial_nums) if trial_nums else 0

        return latest_path, subject_id, trial_count

    # ---------------------- camera alignment / rotation --------------------
    def __publish_camera_rotation(self):
        """Push the current total rotation (manual offset + commanded heading)
        to video_camera_node so the recorded foma_video stays room-aligned."""
        total = (self.__cam_align_offset + self.__cam_heading) % 360
        try:
            self.__cam_rotation_pub.publish(Float32(total))
        except Exception as e:
            self.logwarn(f"Failed publishing camera rotation: {e}")
        return total

    def __nudge_camera_align(self, delta_deg):
        """Operator manual mounting-offset adjustment (±90)."""
        self.__cam_align_offset = (self.__cam_align_offset + delta_deg) % 360
        total = self.__publish_camera_rotation()
        self.__log_event("camera_align", f"Manual align offset -> {self.__cam_align_offset:.0f} deg (total {total:.0f})")
        self.__session_log("camera_align", f"offset={self.__cam_align_offset:.0f} total={total:.0f}")

    def __track_commanded_rotation(self, delta_deg):
        """Record a deliberate body rotation so the video counter-rotates to keep
        room alignment. delta_deg > 0 == CW body turn."""
        self.__cam_heading = (self.__cam_heading - delta_deg) % 360  # counter-rotate video
        self.__publish_camera_rotation()

    # ---------------------- protocol management ----------------------------
    def __session_log(self, event_type, details=""):
        """Append an event to a session-level CSV. Unlike __log_event (which
        only lands in a trial CSV while event_writer is subscribed), this
        captures pre-trial / between-trial events (protocol load, camera align,
        reset actions) for the whole session."""
        if not self.__session_folder:
            return
        try:
            path = os.path.join(self.__session_folder, "session_events.csv")
            new = not os.path.isfile(path)
            with open(path, "a", newline="") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["stamp", "event_type", "details"])
                w.writerow([datetime.datetime.now().isoformat(timespec="seconds"),
                            event_type, details])
        except Exception as e:
            self.logwarn(f"session_log failed: {e}")

    def __persist_protocol_to_session(self):
        """Freeze the active protocol (or the defaults, if none) into
        <session>/protocol.json so Load Session can restore it."""
        if not self.__session_folder:
            return
        proto = self.__active_protocol or protocol_mod.default_protocol()
        try:
            with open(os.path.join(self.__session_folder, "protocol.json"), "w") as f:
                json.dump(protocol_mod.normalize(proto), f, indent=2)
        except Exception as e:
            self.logwarn(f"Could not persist protocol to session: {e}")

    def __update_protocol_label(self):
        name = self.__active_protocol["name"] if self.__active_protocol else "(none)"
        self.__protocol_name_label.setText(f"Protocol: {name}")

    def __set_active_protocol(self, proto, path):
        self.__active_protocol = protocol_mod.normalize(proto)
        self.__active_protocol_path = path
        # Apply trial cap immediately so the timer uses the protocol value.
        cap = int(self.__active_protocol["trial"]["cap_seconds"])
        self.__trial_cap_default = cap
        self.__trial_cap_seconds = cap
        self.__update_protocol_label()
        self.__log_event("protocol_loaded", f"{self.__active_protocol['name']} ({path})")
        self.__session_log("protocol_loaded", f"{self.__active_protocol['name']} ({path})")

    def __open_protocol_manager(self):
        """Top-level protocol menu: Load / New / Edit active / from an existing."""
        dlg = QDialog(self)
        dlg.setWindowTitle("Experiment Protocols")
        dlg.setMinimumWidth(360)
        v = QVBoxLayout(dlg)

        v.addWidget(QLabel(f"Folder: {protocol_mod.PROTOCOL_DIR}"))
        listw = QListWidget()
        items = protocol_mod.list_protocols()
        for name, path in items:
            listw.addItem(name)
        v.addWidget(listw)

        btn_row = QHBoxLayout()
        load_btn = QPushButton("Load")
        new_btn = QPushButton("New")
        edit_btn = QPushButton("Edit")
        for b in (load_btn, new_btn, edit_btn):
            btn_row.addWidget(b)
        v.addLayout(btn_row)
        close_box = QDialogButtonBox(QDialogButtonBox.Close)
        close_box.rejected.connect(dlg.reject)
        v.addWidget(close_box)

        def selected_path():
            row = listw.currentRow()
            return items[row][1] if 0 <= row < len(items) else None

        def do_load():
            path = selected_path()
            if path is None:
                QMessageBox.warning(dlg, "No selection", "Select a protocol to load.")
                return
            try:
                proto = protocol_mod.load(path)
            except Exception as e:
                QMessageBox.critical(dlg, "Load failed", str(e))
                return
            self.__set_active_protocol(proto, path)
            dlg.accept()

        def do_new():
            if self.__edit_protocol_dialog(protocol_mod.default_protocol()):
                dlg.accept()

        def do_edit():
            path = selected_path()
            base = None
            if path is not None:
                try:
                    base = protocol_mod.load(path)
                except Exception as e:
                    QMessageBox.critical(dlg, "Load failed", str(e))
                    return
            elif self.__active_protocol is not None:
                base = self.__active_protocol
            else:
                base = protocol_mod.default_protocol()
            if self.__edit_protocol_dialog(base):
                dlg.accept()

        load_btn.clicked.connect(do_load)
        new_btn.clicked.connect(do_new)
        edit_btn.clicked.connect(do_edit)
        dlg.exec_()

    def __edit_protocol_dialog(self, base):
        """Form to create/tweak a protocol. On accept, saves to disk (overwrite
        or save-as via the name field) and makes it the active protocol.
        Returns True if a protocol was saved+activated."""
        base = protocol_mod.normalize(base)
        dlg = QDialog(self)
        dlg.setWindowTitle("Edit Protocol")
        form = QFormLayout(dlg)

        name_edit = QLineEdit(base["name"])
        form.addRow("Name", name_edit)

        cap_spin = QSpinBox(); cap_spin.setRange(1, 24 * 3600)
        cap_spin.setValue(int(base["trial"]["cap_seconds"]))
        form.addRow("Trial cap (s)", cap_spin)

        return_combo = QComboBox(); return_combo.addItems(protocol_mod.RETURN_TO_CHOICES)
        return_combo.setCurrentText(base["reset"]["return_to"])
        form.addRow("Return to", return_combo)

        cx_spin = QDoubleSpinBox(); cx_spin.setRange(0.0, 1.0); cx_spin.setSingleStep(0.01)
        cy_spin = QDoubleSpinBox(); cy_spin.setRange(0.0, 1.0); cy_spin.setSingleStep(0.01)
        cx_spin.setValue(float(base["reset"]["custom_xy"][0]))
        cy_spin.setValue(float(base["reset"]["custom_xy"][1]))
        custom_row = QHBoxLayout(); custom_row.addWidget(cx_spin); custom_row.addWidget(cy_spin)
        custom_w = QWidget(); custom_w.setLayout(custom_row)
        form.addRow("Custom x,y", custom_w)

        rot = base["reset"]["rotate"]
        rot_enable = QCheckBox("Rotate on reset"); rot_enable.setChecked(bool(rot["enabled"]))
        form.addRow(rot_enable)
        steps_combo = QComboBox(); steps_combo.addItems(protocol_mod.ROTATE_STEPS_CHOICES)
        steps_combo.setCurrentText(rot["steps"])
        form.addRow("Rotate steps", steps_combo)
        dir_combo = QComboBox(); dir_combo.addItems(protocol_mod.ROTATE_DIR_CHOICES)
        dir_combo.setCurrentText(rot["direction"])
        form.addRow("Rotate direction", dir_combo)
        num_random = QCheckBox("Random count"); num_random.setChecked(rot["num_rotations"] == "random")
        num_spin = QSpinBox(); num_spin.setRange(1, 100)
        num_spin.setValue(rot["num_rotations"] if isinstance(rot["num_rotations"], int) else 1)
        num_row = QHBoxLayout(); num_row.addWidget(num_spin); num_row.addWidget(num_random)
        num_w = QWidget(); num_w.setLayout(num_row)
        form.addRow("Num rotations", num_w)

        lights = base["reset"]["lights"]
        lights_combo = QComboBox(); lights_combo.addItems(protocol_mod.LIGHTS_STATE_CHOICES)
        lights_combo.setCurrentText(lights["state"])
        form.addRow("Lights on reset", lights_combo)
        dim_spin = QDoubleSpinBox(); dim_spin.setRange(0.0, 1.0); dim_spin.setSingleStep(0.05)
        dim_spin.setValue(float(lights["dim_level"]))
        form.addRow("Dim level (0-1)", dim_spin)

        buttons = QDialogButtonBox(QDialogButtonBox.Save | QDialogButtonBox.Cancel)
        form.addRow(buttons)
        buttons.rejected.connect(dlg.reject)

        result = {"saved": False}

        def on_save():
            proto = {
                "name": name_edit.text().strip() or "protocol",
                "trial": {"cap_seconds": cap_spin.value()},
                "reset": {
                    "return_to": return_combo.currentText(),
                    "custom_xy": [cx_spin.value(), cy_spin.value()],
                    "rotate": {
                        "enabled": rot_enable.isChecked(),
                        "steps": steps_combo.currentText(),
                        "direction": dir_combo.currentText(),
                        "num_rotations": "random" if num_random.isChecked() else num_spin.value(),
                    },
                    "lights": {
                        "state": lights_combo.currentText(),
                        "dim_level": dim_spin.value(),
                    },
                },
            }
            errs = protocol_mod.validate(protocol_mod.normalize(proto))
            if errs:
                QMessageBox.critical(dlg, "Invalid protocol", "\n".join(errs))
                return
            try:
                path = protocol_mod.save(proto)
            except Exception as e:
                QMessageBox.critical(dlg, "Save failed", str(e))
                return
            self.__set_active_protocol(proto, path)
            result["saved"] = True
            dlg.accept()

        buttons.accepted.connect(on_save)
        dlg.exec_()
        return result["saved"]

    def __on_start_click(self):
        # Ask if New Session or New Trial
        msg_box = QMessageBox(self)
        msg_box.setWindowTitle("Start Trial")
        msg_box.setText("What would you like to start?")
        new_session_btn = msg_box.addButton("New Session", QMessageBox.ActionRole)
        new_trial_btn = msg_box.addButton("New Trial", QMessageBox.ActionRole)
        load_session_btn = msg_box.addButton("Load Session", QMessageBox.ActionRole)
        msg_box.addButton(QMessageBox.Cancel)
        msg_box.exec_()
        
        if msg_box.clickedButton() == new_session_btn:
            # Nag if no protocol is loaded/set; let the operator load/create one
            # (same manager) or continue anyway.
            if self.__active_protocol is None:
                nag = QMessageBox(self)
                nag.setWindowTitle("No Protocol")
                nag.setIcon(QMessageBox.Question)
                nag.setText("A protocol wasn't loaded or set. Do you want to continue?")
                load_create_btn = nag.addButton("Load/Create Protocol", QMessageBox.ActionRole)
                continue_btn = nag.addButton("Continue anyway", QMessageBox.AcceptRole)
                nag.addButton(QMessageBox.Cancel)
                nag.exec_()
                if nag.clickedButton() == load_create_btn:
                    self.__open_protocol_manager()
                    if self.__active_protocol is None:
                        return  # operator backed out without choosing one
                elif nag.clickedButton() != continue_btn:
                    return  # cancelled

            # New Session: ask for subject ID and create session folder
            subject_id, ok = QInputDialog.getText(
                self,
                "Subject ID",
                "Please enter subject ID:"
            )
            if not ok or not subject_id:
                return
            
            # Create session folder with timestamp
            output_folder = os.path.expanduser('~/trial_output')
            timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M")
            self.__session_folder = os.path.join(output_folder, f"{timestamp}-{subject_id}")
            self.__current_trial = 1
            
            if not os.path.exists(self.__session_folder):
                os.makedirs(self.__session_folder)
                rospy.loginfo(f"Created session folder: {self.__session_folder}")

            # Freeze the protocol used for this session into the session folder
            # so Load Session can restore it later.
            self.__persist_protocol_to_session()
            self.__session_log("session_start", f"subject={subject_id}")

            # Update GUI labels
            self.__subject_id_value_label.setText(subject_id)
            self.__trial_num_value_label.setText(str(self.__current_trial))
            self.__times_fed_value_label.setText("0")
        
        elif msg_box.clickedButton() == new_trial_btn:
            # New Trial: check if session exists
            if self.__session_folder is None:
                QMessageBox.warning(self, "No Session", "Please create a New Session first!")
                return
            self.__current_trial += 1
            self.__trial_num_value_label.setText(str(self.__current_trial))

        elif msg_box.clickedButton() == load_session_btn:
            result = self.__find_latest_session()
            if result is None:
                QMessageBox.warning(self, "No Session Found",
                                    "No session folder from today was found in ~/trial_output.")
                return
            session_path, subject_id, trial_count = result
            self.__session_folder = session_path
            self.__current_trial = trial_count
            self.__subject_id_value_label.setText(subject_id)
            self.__trial_num_value_label.setText(str(trial_count) if trial_count > 0 else "N/A")

            # Restore the protocol this session was run with, if it was saved.
            proto_path = os.path.join(session_path, "protocol.json")
            protocol_note = "No protocol was saved with this session."
            if os.path.isfile(proto_path):
                try:
                    self.__set_active_protocol(protocol_mod.load(proto_path), proto_path)
                    protocol_note = f"Protocol: {self.__active_protocol['name']}"
                    self.__session_log("session_load", f"protocol={self.__active_protocol['name']}")
                except Exception as e:
                    protocol_note = f"Protocol failed to load: {e}"
                    self.logwarn(f"Could not load session protocol {proto_path}: {e}")

            # Count total feedings across all existing trial event logs
            total_fed = 0
            for entry in os.listdir(session_path):
                trial_events_path = os.path.join(session_path, entry, "trial_events.csv")
                if os.path.isfile(trial_events_path):
                    try:
                        with open(trial_events_path, 'r') as f:
                            reader = csv.reader(f)
                            next(reader, None)  # skip header
                            for row in reader:
                                if len(row) >= 2 and row[1] == 'feeding':
                                    total_fed += 1
                    except Exception as e:
                        self.logwarn(f"Could not read {trial_events_path}: {e}")
            self.__times_fed_value_label.setText(str(total_fed))

            folder_name = os.path.basename(session_path)
            QMessageBox.information(
                self,
                "Session Loaded",
                f"Loaded session: {folder_name}\n"
                f"Subject ID: {subject_id}\n"
                f"Trials completed: {trial_count}\n"
                f"Total feedings: {total_fed}\n"
                f"{protocol_note}\n\n"
                f"Press Start → New Trial to begin the next trial."
            )
            return

        else:
            # Cancelled
            return
        
        self.__control_mode_pub.publish(StringMsg("trial"))
        
        # Increment trial number
        trial_folder = os.path.join(self.__session_folder, f"trial_{self.__current_trial}")
        self.__trial_folder = trial_folder

        if not os.path.exists(trial_folder):
            os.makedirs(trial_folder)
            rospy.loginfo(f"Created trial folder: {trial_folder}")
        
        self.__room_map = np.ones((self.__room_map_frame_shape[1], self.__room_map_frame_shape[0], 3), dtype=np.uint8) * 255
        
        self.__start_button.setDisabled(True)
        self.__pause_button.setDisabled(False)
        self.__reset_button.setDisabled(False)
        self.__close_button.setDisabled(True)

        if self.__go_home_enable is not None:
            try:
                self.__go_home_enable(False)
            except Exception as e:
                self.logwarn(f"Failed disabling go_home: {e}")

        self.__ongoing_trial = True
        
        # Call all writer services with trial folder path
        for writer_service in self.__writer_services:
            try:
                writer_service("start", trial_folder, rospy.Time.now())
            except rospy.ServiceException as e:
                rospy.logerr(f"Writer service call failed: {e}")

        # Now that event_writer is subscribed, log the trial-start event
        self.__log_event("trial_start", f"Trial {self.__current_trial} started")

        # Start trial timer
        self.__trial_cap_seconds = self.__trial_cap_default
        self.__trial_cap_reached = False
        self.__trial_start_time = time.time()
        self.__trial_timer_value_label.setText("00:00")
        self.__trial_timer.start(1000)

        self.__log_event("light_control", f"Brightness set to 255/255")
        self.__lights_slider.setValue(self.__lights_slider.maximum())
        self.__motor_set_mode("trial")
        self.__motor_set_speed(1.0)

    def __on_continue_click(self):
        self.__start_button.setDisabled(True)
        self.__pause_button.setDisabled(False)
        self.__reset_button.setDisabled(False)
        self.__close_button.setDisabled(True)

        self.__ongoing_trial = True
        self.__control_mode_pub.publish(StringMsg("trial"))
        self.__motor_set_mode("trial")
        
        # Log continue event
        self.__log_event("trial_continue", "Trial resumed by user")
        
    def __on_pause_click(self):
        self.__start_button.setDisabled(False)
        self.__pause_button.setDisabled(True)
        self.__reset_button.setDisabled(False)
        self.__close_button.setDisabled(False)

        self.__start_button.setText("Continue")
        self.__start_button.clicked.disconnect()
        self.__start_button.clicked.connect(self.__on_continue_click)

        self.__ongoing_trial = False

        self.__motor_set_mode("idle")
        self.__control_mode_pub.publish(StringMsg("idle"))
        self.__motor_set_speed(0.0)

        self.__motor_control_vector.publish(Vector3(0, 0, 0))
        
        # Log pause event
        self.__log_event("trial_pause", "Trial paused by user")
        
    def __on_reset_click(self):
        self.__start_button.setDisabled(False)
        self.__pause_button.setDisabled(True)
        self.__reset_button.setDisabled(True)
        self.__close_button.setDisabled(False)

        self.__start_button.setText("Start")
        self.__start_button.clicked.disconnect()
        self.__start_button.clicked.connect(self.__on_start_click)

        self.__ongoing_trial = False
        self.__control_mode_pub.publish(StringMsg("idle"))

        # Stop and reset trial timer
        self.__trial_timer.stop()
        self.__trial_start_time = None
        self.__trial_cap_reached = False
        self.__trial_cap_seconds = self.__trial_cap_default
        self.__trial_timer_value_label.setText("00:00")
        if self.__trial_popup is not None:
            self.__trial_popup.close()
            self.__trial_popup = None

        # Lights on reset: protocol-driven (off/on/dim), default off.
        self.__apply_reset_lights()

        self.__motor_set_mode("idle")
        self.__motor_set_speed(1.0)
        
        # Log stop event (before stopping writers so event_writer captures it)
        self.__log_event("trial_stop", f"Trial {self.__current_trial} stopped")
        rospy.sleep(0.05)  # give the publisher time to deliver before unsubscribe

        # Call all writer services to stop
        for writer_service in self.__writer_services:
            try:
                writer_service("stop", "", rospy.Time.now())
            except rospy.ServiceException as e:
                rospy.logerr(f"Writer service call failed: {e}")

        # Side-by-side videos are no longer built per trial (that thrashes the
        # box when several trials end together). A single batch worker builds
        # them all at GUI close (see __on_close_click / __spawn_sidebyside_batch).

        if self.__go_home_enable is not None:
            try:
                self.__go_home_enable(False)
            except Exception as e:
                self.logwarn(f"Failed disabling go_home: {e}")

        # Protocol-driven return-to-position, then rotation. Physical moves, so
        # run after the trial is fully stopped.
        self.__apply_reset_return()
        self.__apply_reset_rotation()

    def __reset_cfg(self, *keys):
        """Read a reset.* value from the active protocol, falling back to
        defaults when no protocol is loaded."""
        node = (self.__active_protocol or protocol_mod.default_protocol())["reset"]
        for k in keys:
            node = node[k]
        return node

    def __apply_reset_lights(self):
        """Set lights per protocol reset.lights (off/on/dim). Mirrors the GUI
        0..255 brightness scale used elsewhere."""
        state = self.__reset_cfg("lights", "state")
        if state == "on":
            brightness = 255
        elif state == "dim":
            brightness = int(round(self.__reset_cfg("lights", "dim_level") * 255))
        else:  # off
            brightness = 0
        if self.__dim_lights is not None:
            try:
                self.__dim_lights(brightness)
            except Exception as e:
                self.logwarn(f"Failed setting lights on reset: {e}")
        self.__log_event("light_control", f"Brightness set to {brightness}/255 (reset:{state})")
        self.__session_log("reset_lights", f"state={state} brightness={brightness}")
        self.__lights_slider.setValue(1 if brightness > 0 else 0)

    def __apply_reset_return(self):
        """Return the robot to the configured position. 'center' uses the
        existing go_home behavior; 'random' is a future feature; 'manual' leaves
        the robot where it is; 'custom' is best-effort toward custom_xy."""
        where = self.__reset_cfg("return_to")
        if where == "manual":
            return
        if where in ("center", "custom", "random"):
            if where == "random":
                self.logwarn("reset return_to 'random' not implemented yet; using center")
            # custom_xy target is logged; go_home currently only supports center.
            if where == "custom":
                self.logwarn("reset return_to 'custom' not fully supported; using go_home center")
            if self.__go_home_enable is not None:
                try:
                    self.__go_home_enable(True)
                    self.__log_event("reset_return", f"Return-to {where} via go_home")
                    self.__session_log("reset_return", f"where={where}")
                except Exception as e:
                    self.logwarn(f"Failed return-to-{where}: {e}")

    def __apply_reset_rotation(self):
        """Spin the robot per protocol reset.rotate, open-loop and timed. Also
        feeds the commanded rotation into the camera-align tracker so the
        recorded video counter-rotates to stay room-aligned."""
        rot = self.__reset_cfg("rotate")
        if not rot.get("enabled"):
            return
        import random
        step_deg = protocol_mod.STEP_DEGREES[rot["steps"]]
        n = rot["num_rotations"]
        if n == "random":
            n = random.randint(1, 4)
        direction = rot["direction"]
        if direction == "random":
            direction = random.choice(("cw", "ccw"))
        total_deg = step_deg * n
        sign = 1.0 if direction == "cw" else -1.0

        # Open-loop: command a constant rotate velocity for a computed duration.
        # NOTE: duration derives from __reset_rotate_speed (deg/s); calibrate on
        # hardware. A closed-loop turn would need heading feedback we don't have.
        duration = total_deg / max(self.__reset_rotate_speed, 1e-3)
        self.__log_event("reset_rotation",
                         f"{direction} {n}x{rot['steps']} ({total_deg:.0f} deg, ~{duration:.1f}s)")
        self.__session_log("reset_rotation",
                           f"{direction} {n}x{rot['steps']} {total_deg:.0f}deg")

        rotate_pub = rospy.Publisher('motor_control/rotate', Float32, queue_size=1)
        rospy.sleep(0.1)  # let the connection establish

        def spin():
            end = time.time() + duration
            rate = rospy.Rate(20)
            while time.time() < end and not rospy.is_shutdown():
                rotate_pub.publish(Float32(sign * self.__reset_rotate_cmd))
                rate.sleep()
            rotate_pub.publish(Float32(0.0))
            # Update camera alignment on the GUI thread's next tick.
            self.__track_commanded_rotation(sign * total_deg)

        threading.Thread(target=spin, daemon=True).start()

    def __spawn_sidebyside_batch(self):
        """Spawn one detached batch worker at GUI close that builds side-by-side
        videos for every trial of today's sessions under TRIAL_ROOT, using a
        bounded pool of concurrent workers. Replaces per-trial spawning."""
        root = "/home/icvl/trial_output"
        if not os.path.isdir(root):
            rospy.logwarn(f"sidebyside batch: root {root} missing; skipping")
            return

        worker = os.path.join(os.path.dirname(__file__), "etc", "sidebyside_batch_worker.py")
        log = os.path.join(root, "sidebyside_batch.log")
        cam_w, cam_h = self.__room_camera_frame_shape[1], self.__room_camera_frame_shape[0]
        # nice/ionice so the batch never starves anything still live. Children
        # (sidebyside_worker -> ffmpeg) inherit it.
        cmd = ["nice", "-n", "15", "ionice", "-c", "3",
               sys.executable, worker, root,
               "--jobs", "2",
               "--room-cam-shape", f"{cam_w}x{cam_h}",
               "--log", log]

        logf = open(log, "a")
        p = subprocess.Popen(cmd, stdout=logf, stderr=logf,
                             start_new_session=True, close_fds=True)
        rospy.loginfo(f"Spawned sidebyside batch worker pid={p.pid} log={log}")

    def __on_close_click(self, event):
        if self.__ongoing_trial:
            self.__log_event("trial_stop", "Trial stopped - GUI closing")
            rospy.sleep(0.05)

        # Call all writer services to stop
        for writer_service in self.__writer_services:
            try:
                writer_service("stop", "", rospy.Time.now())
            except rospy.ServiceException as e:
                rospy.logerr(f"Writer service call failed: {e}")

        self.__spawn_sidebyside_batch()

        QApplication.quit()
        rospy.signal_shutdown("Closing GUI")

    def resizeEvent(self, event):
        # GLImageWidget rescales the last frame on its own paintEvent;
        # nothing to do here.
        super(MainWindow, self).resizeEvent(event)
     
    def showEvent(self, event):
        self.showMaximized()

    def mousePressEvent(self, event):
        # Store the initial mouse position
        self.drag_start = event.globalPos()

    def mouseMoveEvent(self, event):
        # Calculate the movement distance
        move_distance = event.globalPos() - self.drag_start
        
        # If the movement is too large, reset the drag start
        if move_distance.manhattanLength() > 10:
            self.drag_start = event.globalPos()
        else:
            event.ignore()

    def logerr(self, msg):
        rospy.logerr(f"GUI Node: {msg}")

    def logwarn(self, msg):
        rospy.logwarn(f"GUI Node: {msg}")

    def loginfo(self, msg):
        rospy.loginfo(f"GUI Node: {msg}")


if __name__ == "__main__":
    rospy.init_node('gui_node')
    
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()

    app.exec()

    rospy.spin()
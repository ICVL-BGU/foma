#!/usr/bin/env python3

# General imports
import sys
import rospy
import cv2
import numpy as np
import csv
import json
import re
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
    QPlainTextEdit,
    QHBoxLayout,
    QComboBox,
    QDoubleSpinBox,
    QSpinBox,
    QFormLayout,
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
from foma.srv import Check, Write, Float, String, GoTo
from foma.msg import FomaLocation, TrialEvent
from etc import jpeg
from etc import room_mapping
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
    heading_hold_signal = pyqtSignal(bool)
    rotate_state_signal = pyqtSignal(bool)
    rotate_result_signal = pyqtSignal(str)
    heading_hold_auto_signal = pyqtSignal(bool)
    go_home_result_signal = pyqtSignal(str)
    fish_fed_signal = pyqtSignal()
    feeder_moved_signal = pyqtSignal(int, bool, str)

    # Dead-man: an un-refreshed jog intent expires after this.
    JOG_HOLD_S = 0.5
    # Ceiling on one continuous jog, for the case where a key release is lost
    # while the dialog keeps focus and the held-set never empties.
    JOG_MAX_S = 15.0

    def __init__(self):
        super(MainWindow, self).__init__()

        self.__foma_label_text = None   # (room, image) position, shown by the display timer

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
        self.heading_hold_signal.connect(self.__update_heading_hold)
        self.rotate_state_signal.connect(self.__update_rotate_state)
        self.rotate_result_signal.connect(self.__update_rotate_result)
        self.heading_hold_auto_signal.connect(self.__update_heading_hold_auto)
        self.go_home_result_signal.connect(self.__update_go_home_result)
        self.fish_fed_signal.connect(self.__on_fish_fed)
        self.feeder_moved_signal.connect(self.__on_feeder_moved)
        # Latched state topics are subscribed only now: a latched message
        # that arrives before its signal is connected would be lost.
        rospy.Subscriber('motor_control/heading_hold_enabled', Bool,
                         lambda m: self.heading_hold_signal.emit(m.data), queue_size=1)
        rospy.Subscriber('motor_control/heading_hold_auto', Bool,
                         lambda m: self.heading_hold_auto_signal.emit(m.data), queue_size=1)
        rospy.Subscriber('go_home/result', StringMsg,
                         lambda m: self.go_home_result_signal.emit(str(m.data)), queue_size=5)

        # Latest-frame refs; written by ROS subscriber threads, read by the
        # display timer on the GUI thread. ndarray ref assignment is atomic
        # under the GIL, so no lock is needed.
        self.__latest_fish = None
        self.__latest_room = None

        self.__display_timer = QTimer(self)
        self.__display_timer.setTimerType(Qt.PreciseTimer)
        self.__display_timer.timeout.connect(self.__pump_displays)
        self.__display_timer.start(40)  # 25 Hz display refresh

        self.__lidar_status_timer = QTimer(self)
        self.__lidar_status_timer.timeout.connect(self.__refresh_lidar_status)
        self.__lidar_status_timer.start(250)

        self.__shutdown_timer = QTimer(self)
        self.__shutdown_timer.timeout.connect(self.__quit_on_ros_shutdown)
        self.__shutdown_timer.start(200)

        # Trial timer: ticks once per second while a trial is running
        self.__trial_timer = QTimer(self)
        self.__trial_timer.timeout.connect(self.__update_trial_timer)

    def __quit_on_ros_shutdown(self):
        """Ctrl-C or roslaunch stopping the node: leave the Qt loop. Without
        this the window stays open until roslaunch kills it."""
        if rospy.is_shutdown():
            QApplication.quit()

    def __pump_displays(self):
        text = self.__foma_label_text
        if text is not None:
            self.__foma_room_position_value_label.setText(text[0])
            self.__foma_img_position_value_label.setText(text[1])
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
        self.__room_camera_native_shape = tuple(rospy.get_param('/ROOM_CAMERA_NATIVE_SHAPE'))

        # Go To: same limits as go_home_node, to preview the clamped target.
        floor = self.__room_floor_map_shape
        self.__goto_bounds = room_mapping.target_bounds(
            rospy.get_param('/GOTO_ROOM_BOUNDS_MM', [0, floor[1], 0, floor[0]]), floor,
            float(rospy.get_param('/GOTO_ROBOT_SIZE_M', 1.0)),
            float(rospy.get_param('/GOTO_WALL_MARGIN_M', 0.2)))
        self.__goto_targets = dict(rospy.get_param('/GOTO_TARGETS', {}))
        # LIDAR-tag mapper: the robot's dot ends on the clicked pixel.
        self.__goto_mapper = None
        mapper_path = rospy.get_param('~mapper_path', None)
        if mapper_path:
            try:
                self.__goto_mapper = room_mapping.load_mappers(mapper_path)['lidar']
            except Exception as e:
                rospy.logwarn(f"Go To: could not load {mapper_path}: {e}")
        self.__goto_area_px = self.__goto_area_polygon()
        self.__goto_target_px = None    # target marker

        # Images and locations
        self.__foma_img_location = None
        self.__foma_world_location = None
        # localization holds the last position while it misses the robot.
        self.__foma_world_raw = None
        self.__foma_seen_t = 0.0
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
        self.__lidar_status = None          # last lidar/status
        self.__lidar_seen_t = None          # monotonic time lidar/blocked last arrived
        self.__lidar_label_state = None

        # Services
        self.__motor_control_system_check = None
        self.__dim_lights = None
        self.__feed = None
        self.__empty_feeder = None
        self.__feed_reverse = None
        self.__bypass_lidar = None
        self.__go_home_enable = None
        self.__go_home_active = False
        self.__go_to = None
        # A Go To in a trial takes the drive from the fish until it ends.
        self.__goto_in_trial = False
        self.__control_mode = None
        self.__heading_hold = None
        # Until motor_control reports: off and waiting for the room.
        self.__heading_hold_auto = bool(rospy.get_param(
            '/motor_control_node/heading_hold/auto_until_room', True))
        self.__heading_hold_on = False if self.__heading_hold_auto else bool(
            rospy.get_param('/motor_control_node/heading_hold/enabled', True))

        self.__rotate_quarter_turns = None
        self.__rotate_active = False
        self.__motor_set_speed = None
        self.__motor_set_mode = None

        # Manual jog state: velocity only flows while an intent is verifiably
        # held (see __jog_alive).
        self.__keys_held = set()
        self.__jog_buttons_down = 0
        self.__velocity_deadline = 0.0
        self.__velocity_started = None
        self.__velocity_zero_bursts = 0

        # Trial Control
        self.__ongoing_trial = False
        self.__session_folder = None
        self.__current_trial = 0
        self.__trial_folder = None
        self.__last_trial_duration = ""

        # Experiment protocol (loaded from ~/foma_protocols/*.json). None until
        # the operator loads or creates one; New Session nags if still None.
        self.__active_protocol = None
        # True once a feed ended the fish's control in this trial: nothing
        # hands the drive back to the fish until the next trial starts.
        self.__fish_done = False
        self.__reset_steps = []             # protocol setup: pending steps
        self.__reset_step_running = None    # 'return' | 'rotate' | None
        # Trial setup (lights, drive, rotate) runs at the start of each trial;
        # the fish drives only after it finished (__fish_started).
        self.__setup_running = False
        self.__fish_started = False
        # Time-up popup: no Snooze within this many seconds applies Reset.
        self.__trial_up_auto_reset_s = int(rospy.get_param('/TRIAL_UP_AUTO_RESET_S', 30))
        self.__active_protocol_path = None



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
        self.__BL_layout.addWidget(self.__feed_back_button, 2, 1, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__manual_control_button, 0, 2, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__go_home_button, 1, 2, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__show_fish_direction_cb, 0, 3, 1, 1, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__show_foma_direction_cb, 1, 3, 1, 1, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__room_display_group, 0, 4, 2, 1, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__rotate_container, 0, 5, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__rotate_button, 1, 5, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__go_door_button, 0, 6, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__heading_hold_button, 1, 6, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__protocol_button, 0, 7, alignment=Qt.AlignCenter)
        self.__BL_layout.addWidget(self.__protocol_name_label, 1, 7, alignment=Qt.AlignCenter)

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
        self.__BC_layout.addWidget(self.__lidar_status_text_label, 6, 0, alignment=Qt.AlignCenter)
        self.__BC_layout.addWidget(self.__lidar_status_value_label, 6, 1, alignment=Qt.AlignCenter)
        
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
        self.__BR_layout.addWidget(self.__notes_button, 2, 0, 1, 2, alignment=Qt.AlignCenter)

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

        # Feed Back button: turn the feeder back one hole
        self.__feed_back_button = QPushButton()
        self.__feed_back_button.setText("Feed Back")
        self.__feed_back_button.setToolTip("Turn the feeder back by one hole")
        self.__feed_back_button.clicked.connect(lambda: self.__on_feed_back_click())
        self.__feed_back_button.setDisabled(True)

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

        # Go to Door button. A click on the room image picks any target.
        self.__go_door_button = QPushButton()
        self.__go_door_button.setText("Go to Door")
        self.__go_door_button.setMaximumHeight(50)
        self.__go_door_button.setToolTip(
            "Drive to the saved door point. Click the room image for any point.")
        self.__go_door_button.clicked.connect(self.__on_go_door_click)
        self.__go_door_button.setDisabled(True)

        # Heading hold toggle (keep square while driving). On by default.
        self.__heading_hold_button = QPushButton()
        self.__heading_hold_button.setMaximumHeight(50)
        self.__heading_hold_button.setToolTip(
            "Keep the robot square to the walls while it drives")
        self.__heading_hold_button.clicked.connect(self.__on_heading_hold_click)
        self.__heading_hold_button.setDisabled(True)
        self.__show_heading_hold()

        self.__feed_loading_button = QPushButton()
        self.__feed_loading_button.setText("Load Feeder")
        self.__feed_loading_button.setMaximumHeight(50)
        self.__feed_loading_button.clicked.connect(self.__init_feeding_load_window)
        self.__feed_loading_button.setDisabled(True)

        # In-place rotation. Label and field share a cell to keep two rows.
        self.__rotate_input = QLineEdit()
        self.__rotate_input.setPlaceholderText("e.g. 2 = 180")
        self.__rotate_input.setAlignment(Qt.AlignHCenter)
        self.__rotate_input.setValidator(QDoubleValidator(-8.0, 8.0, 2))
        self.__rotate_input.setMaximumWidth(120)
        self.__rotate_input.setToolTip(
            "Quarter turns. 1 = 90°, 2 = 180°. Negative = clockwise.")
        self.__rotate_input.returnPressed.connect(self.__on_rotate_click)
        self.__rotate_input.setDisabled(True)

        self.__rotate_label = QLabel("Quarter turns (− = CW)")
        self.__rotate_label.setAlignment(Qt.AlignHCenter)

        self.__rotate_container = QWidget()
        _rotate_box = QVBoxLayout()
        _rotate_box.setContentsMargins(0, 0, 0, 0)
        _rotate_box.addWidget(self.__rotate_label)
        _rotate_box.addWidget(self.__rotate_input)
        self.__rotate_container.setLayout(_rotate_box)

        self.__rotate_button = QPushButton()
        self.__rotate_button.setText("Rotate")
        self.__rotate_button.setMaximumHeight(50)
        self.__rotate_button.clicked.connect(self.__on_rotate_click)
        self.__rotate_button.setDisabled(True)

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
        self.__top_right_image.clicked.connect(self.__on_room_image_click)
        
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

        # LIDAR status: lidar/status, and whether lidar/blocked still arrives
        self.__lidar_status_text_label = QLabel("LIDAR:")
        self.__lidar_status_text_label.setAlignment(Qt.AlignHCenter)
        self.__lidar_status_value_label = QLabel("N/A")
        self.__lidar_status_value_label.setAlignment(Qt.AlignHCenter)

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

        # Notes for the running trial, or the last one between trials
        self.__notes_button = QPushButton()
        self.__notes_button.setText("Trial Notes")
        self.__notes_button.setDisabled(True)
        self.__notes_button.setMaximumHeight(50)
        self.__notes_button.clicked.connect(self.__open_trial_notes)

    def __init_subscriptions_and_services(self):
        rospy.Subscriber('fish_camera/image', CompressedImage, self.__update_fish_image, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('fish_detection/state', TwistStamped, self.__update_fish_state, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('ceiling_camera/image', CompressedImage, self.__update_room_image, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('localization/location', FomaLocation, self.__update_foma_location, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('lidar/blocked', Int16MultiArray, self.__update_blocked_directions, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('lidar/status', StringMsg,
                         lambda m: setattr(self, '_MainWindow__lidar_status', m.data), queue_size=1)
        rospy.Subscriber('motor_control/speed', TwistStamped, self.__update_foma_speed, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('go_home/enabled', Bool, self.__on_go_home_state, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('rotate/active', Bool, self.__on_rotate_state, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('rotate/result', StringMsg, self.__on_rotate_result, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('fish_feeder/feed_inc', TriggerResponse, self.__update_feeder_status, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('fish_feeder/feed_dec', TriggerResponse, self.__update_feeder_reverse, queue_size=1, tcp_nodelay=True)
        self.__motor_control_twist = rospy.Publisher('motor_control/twist', Twist, queue_size=1, tcp_nodelay=True)
        self.__motor_control_dir = rospy.Publisher('motor_control/angle', Float32, queue_size=1, tcp_nodelay=True)
        self.__motor_control_vector = rospy.Publisher('motor_control/vector', Vector3, queue_size=1, tcp_nodelay=True)
        self.__control_mode_pub = rospy.Publisher("control/mode", StringMsg, queue_size=1)
        # Who drives (trial, joystick, ...): the controller announces itself here.
        rospy.Subscriber("control/mode", StringMsg,
                         lambda m: setattr(self, '_MainWindow__control_mode', m.data))
        self.__event_pub = rospy.Publisher('trial_events', TrialEvent, queue_size=100)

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
        self.__cancel_reset_sequence("operator opened manual control")
        self.__motor_set_mode("manual")
        # Take control from the joystick too, or both drive at once.
        self.__control_mode_pub.publish(StringMsg("manual"))
        self.__motor_set_speed(1.0)
        self.__bypass_lidar(False)
        
        # Log manual control start
        self.__log_event("manual_control", "Manual control window opened")

        # [ADDED] Manual override always stops GoHome.
        if self.__go_home_enable is not None:
            self.__go_home_enable(False)

        # ... and any rotation in progress, for the same reason.
        if self.__rotate_quarter_turns is not None:
            try:
                self.__rotate_quarter_turns(0.0)
            except Exception as e:
                self.logwarn(f"Failed to stop Rotate: {e}")


        self.__manual_control_window = QDialog(self)
        self.__manual_control_window.setWindowTitle("Manual Robot Control")
        self.__manual_control_window.setFixedSize(300, 300)
        self.__manual_control_window.setWindowModality(Qt.ApplicationModal)

        def on_close(event):
            if self.__fish_may_drive():
                self.__motor_set_mode("trial")
                self.__control_mode_pub.publish(StringMsg("trial"))
            else:
                self.__motor_set_mode("idle")
            # Zero before stopping the timer, or a non-zero command is stranded.
            self.__keys_held.clear()
            self.__jog_buttons_down = 0
            self.__update_velocity(False)
            for _ in range(3):
                self.__motor_control_twist.publish(Twist())
            self.__motor_set_speed(1.0)
            self.__bypass_lidar(False)
            self.__velocity_timer.stop()
            self.__velocity = Twist()
            
            # Log manual control end
            self.__log_event("manual_control", "Manual control window closed")

            self.__manual_control_window = None

            event.accept()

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

        def on_key_press(event):
            # X11 sends a release/press pair per auto-repeat tick; ignoring
            # them makes the held-set the sole source of truth.
            if event.isAutoRepeat():
                event.accept()
                return

            key = event.key()
            if key not in key_to_angle:
                event.ignore()
                return

            if event.type() == QEvent.KeyPress:
                self.__keys_held.add(key)
                self.__update_velocity(True, key_to_angle[key])
            elif event.type() == QEvent.KeyRelease:
                self.__keys_held.discard(key)
                if not self.__keys_held and self.__jog_buttons_down == 0:
                    self.__update_velocity(False)
            event.accept()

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

        def jog_press(direction):
            self.__jog_buttons_down += 1
            self.__update_velocity(True, direction)

        def jog_release():
            self.__jog_buttons_down = max(0, self.__jog_buttons_down - 1)
            if self.__jog_buttons_down == 0 and not self.__keys_held:
                self.__update_velocity(False)

        for _button, _direction in (
                (forward_button, 0), (backward_button, 180),
                (left_button, 90), (right_button, 270),
                (forward_left_button, 45), (forward_right_button, 315),
                (backward_left_button, 135), (backward_right_button, 225),
                (cw_button, -1), (ccw_button, -2)):
            _button.pressed.connect(
                lambda d=_direction: jog_press(d))
            _button.released.connect(jog_release)
            # Focus here would cost the dialog the releases that stop the robot.
            _button.setFocusPolicy(Qt.NoFocus)
        speed_control_button.clicked.connect(set_speed)
        speed_control_button.setFocusPolicy(Qt.NoFocus)

        # The speed box used to swallow numpad keys once clicked.
        speed_control_textbox.setFocusPolicy(Qt.ClickFocus)
        self.__manual_control_window.setFocusPolicy(Qt.StrongFocus)
        self.__manual_control_window.setFocus()

        bypass_lidar_checkbox.stateChanged.connect(lambda state: self.__bypass_lidar(state == Qt.Checked))
        
        self.__velocity_timer = QTimer(self)
        self.__velocity_timer.timeout.connect(self.__publish_velocity)
        self.__velocity_timer.start(50)  # Call every 100ms

        self.__manual_control_window.setLayout(control_layout)
        self.__manual_control_window.show()

    # ROS callbacks run in their own threads and must never touch a widget:
    # Qt can crash (segfault). They emit a signal; the slot below runs in the
    # GUI thread.
    def __update_feeder_status(self, msg: TriggerResponse):
        if msg.success:
            self.fish_fed_signal.emit()     # GUI thread: maybe end fish control
        self.feeder_moved_signal.emit(1, bool(msg.success), str(msg.message))

    def __update_feeder_reverse(self, msg: TriggerResponse):
        self.feeder_moved_signal.emit(-1, bool(msg.success), str(msg.message))

    def __on_feeder_moved(self, step, success, message):
        """Count a feed (+1), or one feed less after a reverse (not below 0)."""
        if not success:
            self.logwarn(f"Feeder reported failure: {message}")
            return
        try:
            text = self.__times_fed_value_label.text()
            times_fed = max(0, (int(text) if text != "N/A" else 0) + step)
        except ValueError:
            self.logwarn("Received invalid times fed value from feeder status update")
            return
        self.__times_fed_value_label.setText(str(times_fed))
        if step > 0:
            self.__log_event("feeder_fed", f"Feeder fed. Total times fed: {times_fed}")
        else:
            self.__log_event("feeder_reversed", f"Feeder reversed one hole. Total times fed: {times_fed}")

    def __on_go_home_state(self, msg: Bool):
        self.go_home_state_signal.emit(bool(msg.data))

    def __update_go_home_state(self, active: bool):
        self.__go_home_active = active
        self.__go_home_button.setText("Stop Go Home" if active else "Go Home")
        self.__go_door_button.setText("Stop" if active else "Go to Door")
        if not active:
            self.__goto_target_px = None
            self.__return_drive_to_fish()

    # -- Rotation. ROS callbacks hop to the GUI thread via pyqtSignal.

    def __on_rotate_state(self, msg: Bool):
        self.rotate_state_signal.emit(bool(msg.data))

    def __update_rotate_state(self, active: bool):
        self.__rotate_active = active
        self.__rotate_button.setText("Stop" if active else "Rotate")
        self.__rotate_input.setDisabled(
            active or self.__rotate_quarter_turns is None)

    def __on_rotate_result(self, msg: StringMsg):
        self.rotate_result_signal.emit(str(msg.data))

    def __update_rotate_result(self, text: str):
        # foma/Float's response has no message field, hence rotate/result.
        if text in ("", "idle"):
            return
        # "<status>: <req> deg requested, <ach> achieved ...": a protocol
        # reset continues (or stops, if the turn was cancelled).
        m = re.match(r"(\w+): ([-+\d.]+) deg requested, ([-+\d.]+) achieved", text)
        if m:
            if m.group(1) == "cancelled":
                self.__cancel_reset_sequence("rotation cancelled")
            else:
                self.__reset_step_ended("rotate")
        self.__rotate_button.setToolTip(text)
        self.__log_event("rotate_result", text)
        if text.startswith("success"):
            self.loginfo(f"Rotate: {text}")
        else:
            self.logwarn(f"Rotate: {text}")

    def __on_rotate_click(self):
        """Start a turn, or stop the one in progress."""
        self.__cancel_reset_sequence("operator used Rotate")
        if self.__rotate_quarter_turns is None:
            self.logwarn("Rotate service not available")
            return

        if self.__rotate_active:
            try:
                self.__rotate_quarter_turns(0.0)      # 0 = cancel
                self.__log_event("rotate", "Rotation cancelled by operator")
            except Exception as e:
                self.logwarn(f"Failed to stop Rotate: {e}")
            return

        text = self.__rotate_input.text().strip()
        try:
            quarter_turns = float(text)
        except ValueError:
            self.logwarn("Enter a signed number of quarter turns (1 = 90°)")
            return
        if not math.isfinite(quarter_turns) or quarter_turns == 0.0:
            self.logwarn("Quarter turns must be a non-zero number")
            return

        # Take the robot cleanly first, exactly as __start_go_home does.
        if self.__manual_control_window is not None:
            self.__motor_control_twist.publish(Twist())
            if getattr(self, '_MainWindow__velocity_timer', None) is not None:
                self.__velocity_timer.stop()
            self.__manual_control_window.close()
        if self.__go_home_active and self.__go_home_enable is not None:
            try:
                self.__go_home_enable(False)
            except Exception as e:
                self.logwarn(f"Failed to stop GoHome: {e}")

        try:
            if self.__motor_set_speed is not None:
                self.__motor_set_speed(1.0)
            accepted = self.__rotate_quarter_turns(quarter_turns)
            if accepted is not None and not accepted.result:
                # The node explains why on rotate/result.
                self.logwarn("Rotate request refused")
                return
            self.__log_event(
                "rotate",
                f"Requested {quarter_turns:+g} quarter turns "
                f"({quarter_turns * 90:+.1f}°)")
        except Exception as e:
            self.logwarn(f"Failed to start Rotate: {e}")

    def __start_go_home(self):
        """Toggle go home — starts if idle, stops if already running."""
        self.__cancel_reset_sequence("operator used Go Home")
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

    def __update_heading_hold(self, on: bool):
        """The state motor_control reports (also after it restarts)."""
        self.__heading_hold_on = on
        self.__show_heading_hold()

    def __update_heading_hold_auto(self, waiting: bool):
        self.__heading_hold_auto = waiting
        self.__show_heading_hold()

    def __show_heading_hold(self):
        if self.__heading_hold_auto and not self.__heading_hold_on:
            text = "Straighten: AUTO (waiting for room)"
        else:
            text = "Straighten: ON" if self.__heading_hold_on else "Straighten: OFF"
        self.__heading_hold_button.setText(text)

    def __update_go_home_result(self, text: str):
        """How a Go To / Go Home ended. A failure is shown, not only logged."""
        parts = text.split(' ', 2)
        status = parts[1] if len(parts) > 1 else ''
        # A protocol reset continues after its return step, unless the
        # operator stopped it. Short delay: rotate must first see Go Home end.
        if status == 'cancelled':
            self.__cancel_reset_sequence("return stopped")
        else:
            QTimer.singleShot(500, lambda: self.__reset_step_ended("return"))
        if status in ('success', 'cancelled'):
            self.statusBar().showMessage(text, 5000)
            return
        hints = {
            'probe_failed': "the room camera did not see the robot (room lights on?). Try again.",
            'no_location': "the room camera lost the robot. Try again.",
            'no_scan': "no LIDAR scan.",
            'stuck': "the robot could not get closer (wall or obstacle).",
            'timeout': "took too long.",
        }
        msg = f"{text}: {hints.get(status, 'did not finish.')}"
        self.logwarn(msg)
        self.statusBar().showMessage("Go To / Go Home failed - " + msg, 15000)
        self.__log_event("go_home_result", text)

    def __on_heading_hold_click(self):
        if self.__heading_hold is None:
            self.logwarn("Heading hold service not available")
            return
        want = not self.__heading_hold_on
        try:
            self.__heading_hold(want)
        except Exception as e:
            self.logwarn(f"Failed to switch the heading hold: {e}")
            return
        self.__log_event("heading_hold", "on" if want else "off")

    # -- Go To: a saved point or a click on the room image, confirmed first.

    def __world_to_frame_px(self, x, y):
        """Normalised floor point -> room frame pixel (int x, y)."""
        native = self.__room_camera_native_shape
        frame = self.__room_camera_frame_shape
        u, v = room_mapping.unmap_point(self.__goto_mapper,
                                        x * self.__room_floor_map_shape[1],
                                        y * self.__room_floor_map_shape[0])
        return (int(round(u * frame[1] / native[1])),
                int(round(v * frame[0] / native[0])))

    def __goto_area_polygon(self):
        """Allowed area outline in room frame pixels (sampled: the fisheye
        bends straight lines)."""
        if self.__goto_mapper is None:
            return None
        x0, x1, y0, y1 = self.__goto_bounds
        ts = np.linspace(0.0, 1.0, 20)
        edge = ([(x0 + (x1 - x0) * t, y0) for t in ts]
                + [(x1, y0 + (y1 - y0) * t) for t in ts]
                + [(x1 - (x1 - x0) * t, y1) for t in ts]
                + [(x0, y1 - (y1 - y0) * t) for t in ts])
        pts = [self.__world_to_frame_px(x, y) for x, y in edge]
        return np.array(pts, dtype=np.int32).reshape(-1, 1, 2)

    def __on_room_image_click(self, u, v):
        if not self.__room_camera_display_rb.isChecked():
            return                      # the map view has no camera geometry
        if self.__go_to is None or self.__goto_mapper is None:
            self.logwarn("Go To not available (service or mapper missing)")
            return
        if self.__go_home_active:
            self.logwarn("Go To: stop the running Go Home / Go To first")
            return
        native = self.__room_camera_native_shape
        px, py = u * native[1], v * native[0]
        x_mm, y_mm = room_mapping.map_point(self.__goto_mapper, px, py)
        # Off the floor (past the lens horizon) the mapping does not invert.
        bx, by = room_mapping.unmap_point(self.__goto_mapper, x_mm, y_mm)
        if math.hypot(bx - px, by - py) > 2.0:
            self.logwarn("Go To: that point is not on the floor")
            return
        self.__start_go_to(x_mm / self.__room_floor_map_shape[1],
                           y_mm / self.__room_floor_map_shape[0])

    def __on_go_door_click(self):
        """Toggle: drive to the saved door point, or stop the running routine."""
        if self.__go_home_active:
            self.__start_go_home()      # running -> this stops it
            return
        if 'door' not in self.__goto_targets:
            self.logwarn("Go To: no 'door' in GOTO_TARGETS")
            return
        x, y = (float(c) for c in self.__goto_targets['door'])
        self.__start_go_to(x, y, name='door')

    def __start_go_to(self, x, y, name=''):
        """Show the clamped target on the room image, ask, then drive."""
        self.__cancel_reset_sequence("operator used Go To")
        if self.__go_to is None:
            self.logwarn("Go To service not available")
            return
        cx, cy, moved = room_mapping.clamp_target(x, y, self.__goto_bounds)
        if self.__goto_mapper is not None:
            self.__goto_target_px = self.__world_to_frame_px(cx, cy)
        floor = self.__room_floor_map_shape
        where = f"({cx * floor[1] / 1000:.2f}, {cy * floor[0] / 1000:.2f}) m"
        text = f"Drive to the {name} at {where}?" if name else f"Drive to {where}?"
        if moved:
            text += "\n\nMoved inside the allowed area, away from the walls."
        in_trial = self.__ongoing_trial
        if in_trial:
            text += ("\n\nA trial is running: the fish stops driving the robot "
                     "until Go To ends, then gets it back.")
        answer = QMessageBox.question(self, "Go To", text,
                                      QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            self.__goto_target_px = None
            return

        # Take the robot cleanly first, exactly as __start_go_home does.
        if self.__manual_control_window is not None:
            self.__motor_control_twist.publish(Twist())
            if getattr(self, '_MainWindow__velocity_timer', None) is not None:
                self.__velocity_timer.stop()
            self.__manual_control_window.close()
        if in_trial and self.__motor_set_mode is None:
            # Otherwise the fish would fight Go To for the wheels.
            self.logwarn("Go To refused: cannot take the drive from the fish "
                         "(motor_control/set_mode unavailable)")
            self.__goto_target_px = None
            return
        try:
            if in_trial:
                # motor_control ignores the fish outside "trial" mode.
                self.__motor_set_mode("go_to")
                self.__goto_in_trial = True
            if self.__motor_set_speed is not None:
                self.__motor_set_speed(1.0)
            resp = self.__go_to(x, y, name)
            if not resp.success:
                self.logwarn(f"Go To refused: {resp.message}")
                self.__goto_target_px = None
                self.__return_drive_to_fish()
                return
            self.__log_event("go_to", f"{name or 'point'} {where}"
                             + (" (in trial, fish paused)" if in_trial else ""))
        except Exception as e:
            self.logwarn(f"Failed to start Go To: {e}")
            self.__goto_target_px = None
            self.__return_drive_to_fish()

    def __on_fish_fed(self):
        """A feed while the fish drives = the fish reached its target: the
        trial's goal is done, so the program takes the drive back. Only when
        the fish has it (not the joystick, manual window, Go To/Home)."""
        fish_drives = (self.__fish_may_drive()
                       and self.__control_mode in (None, "trial")
                       and self.__manual_control_window is None
                       and not self.__go_home_active and not self.__goto_in_trial
                       and not self.__rotate_active)
        if not fish_drives:
            return
        self.__fish_done = True
        if self.__motor_set_mode is not None:
            self.__motor_set_mode("idle")
        self.__control_mode_pub.publish(StringMsg("idle"))
        self.__motor_control_vector.publish(Vector3(0, 0, 0))
        self.__log_event("fish_control_end", "Feed while the fish drove: target reached, "
                                             "program has control")
        self.statusBar().showMessage("Fed: target reached - the fish no longer drives. "
                                     "Press Reset to finish the trial.", 15000)

    def __fish_may_drive(self):
        """The fish has the drive: trial running, setup finished, not fed."""
        return self.__ongoing_trial and self.__fish_started and not self.__fish_done

    def __return_drive_to_fish(self):
        """After a Go To in a trial, give the fish the drive back, unless the
        trial was paused or reset, or the controller took over meanwhile."""
        if not self.__goto_in_trial:
            return
        self.__goto_in_trial = False
        if self.__fish_may_drive() and self.__control_mode != "joystick":
            self.__motor_set_mode("trial")
            self.__log_event("go_to_end", "fish drives again")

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
        back_button = QPushButton("Back One Hole")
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
        control_layout.addWidget(back_button, 4, 0)

        empty_button.pressed.connect(empty_feeder)
        start_load_button.pressed.connect(on_start_click)
        back_button.pressed.connect(lambda: self.__on_feed_back_click())

        self.__feeding_load_window.setLayout(control_layout)
        self.__feeding_load_window.show()

    def __init_service_checker(self):
        def checker_loop():
            # list of tuples: (attr_name, ros_service_name, srv_type)
            services = [
                ('__feed',                    'fish_feeder/feed',        Trigger),
                ('__empty_feeder',            'fish_feeder/empty',       Trigger),
                ('__feed_reverse',            'fish_feeder/reverse',     Trigger),
                ('__dim_lights',              'light_dimmer/change',     Float),
                ('__motor_control_system_check','motor_control/system_check', Check),
                ('__motor_set_speed',        'motor_control/set_speed', Float),
                ('__motor_set_mode',         'motor_control/set_mode',  String),
                ('__bypass_lidar',            'motor_control/bypass_lidar', SetBool),
                ('__go_home_enable', 'go_home/enable', SetBool),
                ('__go_to', 'go_home/go_to', GoTo),
                ('__heading_hold', 'motor_control/heading_hold', SetBool),
                ('__rotate_quarter_turns', 'rotate/quarter_turns', Float),
            ]
            misses, last = {}, {}
            while not rospy.is_shutdown():
                status = {}
                for attr, name, srv_type in services:
                    try:
                        rospy.wait_for_service(name, timeout=0.5)
                        status[attr] = rospy.ServiceProxy(name, srv_type)
                        misses[attr] = 0
                    except Exception:
                        # A short network delay is not a dead node: report
                        # it gone only after 3 misses in a row.
                        misses[attr] = misses.get(attr, 0) + 1
                        status[attr] = (last.get(attr)
                                        if misses[attr] < 3 else None)
                last = status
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
        left = [self.__trial_up_auto_reset_s]

        def text():
            return (f"Trial time is up.\nReset in {left[0]} s unless you press Snooze."
                    "\n(Reset ends this trial and sets up the next one.)")
        box.setText(text())
        reset_btn = box.addButton("Reset", QMessageBox.AcceptRole)
        snooze_btn = box.addButton("Snooze +1 min", QMessageBox.RejectRole)
        box.setWindowModality(Qt.NonModal)
        countdown = QTimer(box)

        def tick():
            left[0] -= 1
            if left[0] > 0:
                box.setText(text())
                return
            countdown.stop()
            if self.__trial_popup is box:
                self.__trial_popup = None
                box.close()
                self.__log_event("trial_time_up_reset",
                                 "No Snooze: trial reset automatically")
                self.__on_reset_click()
        countdown.timeout.connect(tick)
        countdown.start(1000)

        def handle(btn):
            countdown.stop()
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
            now = time.monotonic()
            self.__velocity_deadline = now + self.JOG_HOLD_S
            if self.__velocity_started is None:
                self.__velocity_started = now
        else:
            self.__velocity.linear.x = 0
            self.__velocity.linear.y = 0
            self.__velocity.angular.z = 0
            self.__velocity_deadline = 0.0
            self.__velocity_started = None
            self.__velocity_zero_bursts = 5   # flush zeros, then fall silent

    def __jog_alive(self):
        """Is a jog intent verifiably still held?

        The held-set alone cannot be trusted: a release is never delivered if
        the dialog loses focus mid-hold, so it must still own the keyboard.
        """
        window = self.__manual_control_window
        return (window is not None and window.isActiveWindow()
                and (bool(self.__keys_held) or self.__jog_buttons_down > 0))

    def __publish_velocity(self):
        """Feed motor_control only while the operator is demonstrably holding.

        This used to republish unconditionally, which kept motor_control's 1 s
        watchdog permanently fed: one missed release meant a spin forever, with
        LIDAR safety bypassed since rotation skips __check_blocking. Falling
        silent once stopped makes that watchdog a real backstop.
        """
        moving = (self.__velocity.linear.x or self.__velocity.linear.y
                  or self.__velocity.angular.z)

        if moving:
            now = time.monotonic()
            started = self.__velocity_started
            if started is not None and now - started > self.JOG_MAX_S:
                self.logwarn(
                    f"Manual jog exceeded {self.JOG_MAX_S:.0f}s of continuous "
                    "motion - stopping. Release and press again to continue.")
                self.__keys_held.clear()
                self.__jog_buttons_down = 0
                self.__update_velocity(False)
                moving = False
            elif self.__jog_alive():
                self.__velocity_deadline = now + self.JOG_HOLD_S
            elif now >= self.__velocity_deadline:
                self.__keys_held.clear()
                self.__jog_buttons_down = 0
                self.__update_velocity(False)
                moving = False

        if moving:
            self.__motor_control_twist.publish(self.__velocity)
        elif self.__velocity_zero_bursts > 0:
            self.__velocity_zero_bursts -= 1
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
        raw = (location.world.x, location.world.y)
        if raw != self.__foma_world_raw:
            self.__foma_world_raw = raw
            self.__foma_seen_t = time.monotonic()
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

        # Shown by the display timer: a ROS thread must not touch a label.
        self.__foma_label_text = (
            f"({round(location.world.x * self.__room_floor_map_shape[1])}, {round(location.world.y * self.__room_floor_map_shape[0])})",
            f"({round(self.__foma_img_location.x)}, {round(self.__foma_img_location.y)})")

        # Display timer already redraws at 25 Hz; no need to push another
        # frame here. The dot will appear on the next paint with no growing
        # backlog.

    def __update_foma_speed(self, speed: TwistStamped):
        self.__foma_speed = speed.twist

    def __update_blocked_directions(self, blocked: Int16MultiArray):
        self.__blocked_directions = blocked.data
        self.__lidar_seen_t = time.monotonic()

    LIDAR_SILENT_S = 0.5    # no lidar/blocked this long = lidar_node not publishing

    def __refresh_lidar_status(self):
        """GUI thread. Green only when the node publishes and reports ok;
        otherwise red, and the stale obstacle overlay is cleared."""
        silent = (self.__lidar_seen_t is None
                  or time.monotonic() - self.__lidar_seen_t > self.LIDAR_SILENT_S)
        if silent:
            state = ("lidar_node not publishing" if self.__lidar_status is None
                     or self.__lidar_status == 'ok' else self.__lidar_status)
        else:
            state = self.__lidar_status or 'ok'
        if state != 'ok':
            self.__blocked_directions = None
        if state == self.__lidar_label_state:
            return
        self.__lidar_label_state = state
        text = {'ok': 'OK', 'connecting': 'Connecting...', 'reconnecting': 'Lost - reconnecting',
                'sensor_lost': 'Sensor not measuring'}.get(state, state)
        self.__lidar_status_value_label.setText(text)
        self.__lidar_status_value_label.setStyleSheet(
            "color: green;" if state == 'ok' else "color: red; font-weight: bold;")

    def __update_left_display(self, frame: np.ndarray):
        # 1) nothing to do if no frame
        if frame is None:
            return
        # Draw on a copy: the display refreshes at 25 Hz, the camera sends
        # 20 frames/s, so the same image is shown more than once. Drawing on
        # the original stacked the overlays (two arrows in two directions).
        frame = frame.copy()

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
        if frame is None:
            return
        frame = frame.copy()     # same image may be shown twice: never draw on it
        if self.__room_camera_display_rb.isChecked() and frame is not None:
            if self.__foma_img_location is not None:
                cx = int(self.__foma_img_location.x)
                cy = int(self.__foma_img_location.y)
                # Gray: not detected now, last position held.
                fresh = time.monotonic() - self.__foma_seen_t < 1.0
                cv2.circle(frame, (cx, cy), 5, (0, 255, 0) if fresh else (150, 150, 150), -1)
            if self.__goto_target_px is not None and self.__goto_area_px is not None:
                cv2.polylines(frame, [self.__goto_area_px], True, (255, 200, 0), 1, cv2.LINE_AA)
            if self.__goto_target_px is not None:
                cv2.drawMarker(frame, self.__goto_target_px, (255, 0, 255),
                               cv2.MARKER_CROSS, 24, 2, cv2.LINE_AA)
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

        # 1c) fish_feeder/reverse
        reverse_proxy = status.get('__feed_reverse')
        if self.__feed_reverse is None and reverse_proxy is not None:
            self.loginfo("Feeder reverse service available - enabling Feed Back")
            self.__feed_back_button.setDisabled(False)
            self.__feed_reverse = reverse_proxy
        elif self.__feed_reverse is not None and reverse_proxy is None:
            self.logerr("Feeder reverse service unavailable - disabling Feed Back")
            self.__feed_back_button.setDisabled(True)
            self.__feed_reverse = None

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
            # If the node died mid-run the latched topic never updates, so the
            # toggle would read "Stop" forever.
            self.__update_go_home_state(False)

        # Store the heading hold service proxy when available.
        hold_proxy = status.get('__heading_hold')
        if self.__heading_hold is None and hold_proxy is not None:
            self.__heading_hold = hold_proxy
            self.__heading_hold_button.setDisabled(False)
        elif self.__heading_hold is not None and hold_proxy is None:
            self.__heading_hold = None
            self.__heading_hold_button.setDisabled(True)

        # Store the Go To service proxy when available.
        go_to_proxy = status.get('__go_to')
        if self.__go_to is None and go_to_proxy is not None:
            self.loginfo("Go To service available")
            self.__go_to = go_to_proxy
            self.__go_door_button.setDisabled(False)
        elif self.__go_to is not None and go_to_proxy is None:
            self.logerr("Go To service unavailable")
            self.__go_to = None
            self.__go_door_button.setDisabled(True)

        # Store the Rotate service proxy when available.
        rotate_proxy = status.get('__rotate_quarter_turns')
        if self.__rotate_quarter_turns is None and rotate_proxy is not None:
            self.loginfo("Rotate service available")
            self.__rotate_quarter_turns = rotate_proxy
            self.__rotate_button.setDisabled(False)
            self.__rotate_input.setDisabled(False)
        elif self.__rotate_quarter_turns is not None and rotate_proxy is None:
            self.logerr("Rotate service unavailable")
            self.__rotate_quarter_turns = None
            self.__rotate_button.setDisabled(True)
            self.__rotate_input.setDisabled(True)
            self.__update_rotate_state(False)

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

    def __on_feed_back_click(self):
        """Turn the feeder back one hole (the counter drops via feed_dec)."""
        if self.__feed_reverse is not None:
            self.__feed_reverse()
            self.__log_event("feeding_reverse", "Manual feed back triggered")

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
        form.addRow("Start position", return_combo)

        cx_spin = QDoubleSpinBox(); cx_spin.setRange(0.0, 1.0); cx_spin.setSingleStep(0.01)
        cy_spin = QDoubleSpinBox(); cy_spin.setRange(0.0, 1.0); cy_spin.setSingleStep(0.01)
        cx_spin.setValue(float(base["reset"]["custom_xy"][0]))
        cy_spin.setValue(float(base["reset"]["custom_xy"][1]))
        custom_row = QHBoxLayout(); custom_row.addWidget(cx_spin); custom_row.addWidget(cy_spin)
        custom_w = QWidget(); custom_w.setLayout(custom_row)
        form.addRow("Custom x,y", custom_w)

        rot = base["reset"]["rotate"]
        rot_enable = QCheckBox("Rotate before the trial"); rot_enable.setChecked(bool(rot["enabled"]))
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
        form.addRow("Lights during setup", lights_combo)
        trial_lights_combo = QComboBox(); trial_lights_combo.addItems(protocol_mod.LIGHTS_STATE_CHOICES)
        trial_lights_combo.setCurrentText(lights["trial_state"])
        form.addRow("Lights for the fish", trial_lights_combo)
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
                        "trial_state": trial_lights_combo.currentText(),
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
        self.__cancel_reset_sequence("trial started")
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
            last = os.path.join(session_path, f"trial_{trial_count}")
            self.__trial_folder = last if os.path.isdir(last) else None
            self.__last_trial_duration = ""
            self.__notes_button.setDisabled(self.__trial_folder is None)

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
                trial_h5_path = os.path.join(session_path, entry, "trial_data.h5")
                if not os.path.isfile(trial_events_path) and os.path.isfile(trial_h5_path):
                    # trial already packed into HDF5 by the post-process
                    try:
                        from etc import trial_data
                        total_fed += sum(1 for _t, et, _d in trial_data.read_events(os.path.join(session_path, entry))
                                         if et == 'feeding')
                    except Exception as e:
                        self.logwarn(f"Could not read {trial_h5_path}: {e}")
                elif os.path.isfile(trial_events_path):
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

        self.__begin_trial()

    def __begin_trial(self):
        """Open the trial folder, start recording, then run the protocol
        setup; the fish gets control when the setup has finished."""
        self.__motor_set_mode("idle")
        self.__control_mode_pub.publish(StringMsg("idle"))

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
        self.__notes_button.setDisabled(False)

        if self.__go_home_enable is not None:
            try:
                self.__go_home_enable(False)
            except Exception as e:
                self.logwarn(f"Failed disabling go_home: {e}")

        self.__fish_done = False            # new trial: the fish drives again
        self.__fish_started = False
        self.__ongoing_trial = True
        
        # Call all writer services with trial folder path
        for writer_service in self.__writer_services:
            try:
                writer_service("start", trial_folder, rospy.Time.now())
            except rospy.ServiceException as e:
                rospy.logerr(f"Writer service call failed: {e}")

        # Now that event_writer is subscribed, log the trial-start event
        self.__log_event("trial_start", f"Trial {self.__current_trial} started")

        self.__trial_cap_seconds = self.__trial_cap_default
        self.__trial_cap_reached = False
        self.__trial_timer_value_label.setText("00:00")

        self.__start_setup()

    def __start_setup(self):
        """Protocol setup: lights 'state', return, rotate; then the fish."""
        self.__start_reset_sequence()
        if not self.__reset_steps:
            self.__give_fish_control()      # nothing to move: no light flicker
            return
        self.__setup_running = True
        self.__log_event("setup_start", f"Trial {self.__current_trial} setup")
        self.__session_log("setup_start", f"trial={self.__current_trial}")
        self.__apply_lights("state")        # logged after setup_start
        self.statusBar().showMessage("Setting up the trial (protocol)...", 10000)
        self.__reset_next_step()

    def __give_fish_control(self):
        """Setup done: lights 'trial_state', the fish drives, timer runs."""
        self.__setup_running = False
        if not self.__ongoing_trial:
            return
        self.__fish_started = True
        self.__apply_lights("trial_state")
        self.__control_mode_pub.publish(StringMsg("trial"))
        self.__motor_set_mode("trial")
        self.__motor_set_speed(1.0)
        if self.__trial_start_time is None:
            self.__trial_start_time = time.time()
            self.__trial_timer_value_label.setText("00:00")
            self.__trial_timer.start(1000)
        self.__log_event("fish_control_start", f"Trial {self.__current_trial}: fish drives")
        self.__session_log("fish_control_start", f"trial={self.__current_trial}")
        self.statusBar().showMessage("The fish drives.", 5000)

    def __on_continue_click(self):
        self.__start_button.setDisabled(True)
        self.__pause_button.setDisabled(False)
        self.__reset_button.setDisabled(False)
        self.__close_button.setDisabled(True)
        self.__notes_button.setDisabled(False)

        self.__ongoing_trial = True
        if not self.__fish_started:
            # Paused during setup: run the setup again from the start.
            self.__log_event("trial_continue", "Trial resumed by user: setup again")
            self.__start_setup()
            return
        if self.__fish_done:
            # The fish already reached its target in this trial (fed).
            self.__motor_set_mode("idle")
            self.__control_mode_pub.publish(StringMsg("idle"))
        else:
            self.__control_mode_pub.publish(StringMsg("trial"))
            self.__motor_set_mode("trial")
        # Pause set the speed to 0: without this the fish cannot drive.
        if self.__motor_set_speed is not None:
            self.__motor_set_speed(1.0)
        
        # Log continue event
        self.__log_event("trial_continue", "Trial resumed by user")
        
    def __cancel_rotation(self, why):
        """Stop a running quarter turn (Pause, Reset). Speed 0 alone only
        stalls it, and the turn then raises its power against the stall."""
        if not self.__rotate_active or self.__rotate_quarter_turns is None:
            return
        try:
            self.__rotate_quarter_turns(0.0)      # 0 = cancel
            self.__log_event("rotate", f"Rotation cancelled: {why}")
        except Exception as e:
            self.logwarn(f"Failed to stop Rotate: {e}")

    def __on_pause_click(self):
        self.__start_button.setDisabled(False)
        self.__pause_button.setDisabled(True)
        self.__reset_button.setDisabled(False)
        self.__close_button.setDisabled(False)

        self.__start_button.setText("Continue")
        self.__start_button.clicked.disconnect()
        self.__start_button.clicked.connect(self.__on_continue_click)

        self.__ongoing_trial = False

        # Stop a running Go To / Go Home (speed 0 alone only stalls it).
        if self.__go_home_active and self.__go_home_enable is not None:
            try:
                self.__go_home_enable(False)
            except Exception as e:
                self.logwarn(f"Failed to stop Go To: {e}")

        self.__cancel_reset_sequence("trial paused")
        self.__cancel_rotation("trial paused")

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
        self.__last_trial_duration = self.__trial_timer_value_label.text()
        self.__trial_start_time = None
        self.__trial_cap_reached = False
        self.__trial_cap_seconds = self.__trial_cap_default
        self.__trial_timer_value_label.setText("00:00")
        if self.__trial_popup is not None:
            self.__trial_popup.close()
            self.__trial_popup = None

        self.__cancel_reset_sequence("trial reset")
        self.__setup_running = False
        self.__cancel_rotation("trial reset")
        self.__motor_set_mode("idle")
        # Zero now: the fish's last command would run on for up to 1 s.
        self.__motor_control_vector.publish(Vector3(0, 0, 0))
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

        # Optional free-text note, saved into this trial's folder
        self.__open_trial_notes()

        # Then the next trial starts by itself: its own setup (lights, move,
        # rotate) and the fish. To end the session: Pause, then Close.
        if self.__session_folder is not None:
            self.__current_trial += 1
            self.__trial_num_value_label.setText(str(self.__current_trial))
            self.__begin_trial()

    def __open_trial_notes(self):
        """Edit the note of the running trial, or of the last one.  Save writes
        notes.txt and the trial's row in session_notes.csv, empty removes
        both, Skip changes nothing."""
        folder = self.__trial_folder
        if folder is None or not os.path.isdir(folder):
            return
        notes_path = os.path.join(folder, "notes.txt")
        csv_path = os.path.join(os.path.dirname(folder), "session_notes.csv")

        existing = ""
        if os.path.isfile(notes_path):
            try:
                with open(notes_path, 'r', encoding='utf-8') as f:
                    existing = f.read().split("---\n", 1)[-1].rstrip("\n")
            except Exception as e:
                self.logwarn(f"Could not read {notes_path}: {e}")

        trial_name = os.path.basename(folder)
        running = self.__ongoing_trial
        dialog = QDialog(self)
        dialog.setWindowTitle(f"{trial_name} notes")
        dialog.resize(500, 300)
        layout = QVBoxLayout(dialog)
        layout.addWidget(QLabel(f"Notes for {trial_name}"
                                f"{' (running now)' if running else ''} (optional):"))
        text_edit = QPlainTextEdit()
        text_edit.setPlainText(existing)
        layout.addWidget(text_edit)
        buttons = QHBoxLayout()
        save_btn = QPushButton("Save")
        skip_btn = QPushButton("Skip")
        save_btn.clicked.connect(dialog.accept)
        skip_btn.clicked.connect(dialog.reject)
        buttons.addWidget(save_btn)
        buttons.addWidget(skip_btn)
        layout.addLayout(buttons)
        text_edit.setFocus()

        if dialog.exec_() != QDialog.Accepted:
            return
        note = text_edit.toPlainText().strip()
        if not note and not existing:
            return

        # Read the table first: if that fails, write nothing (never lose rows).
        header = ["trial", "subject_id", "duration", "written", "note"]
        rows = []
        if os.path.isfile(csv_path):
            try:
                with open(csv_path, 'r', newline='', encoding='utf-8') as f:
                    rows = [r for r in csv.DictReader(f) if r.get("trial") != trial_name]
            except Exception as e:
                QMessageBox.warning(self, "Notes", f"Could not read {csv_path}, "
                                    f"nothing saved:\n{e}")
                return

        written = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        subject_id = self.__subject_id_value_label.text()
        duration = (self.__trial_timer_value_label.text() if running
                    else self.__last_trial_duration)
        try:
            if note:
                with open(notes_path, 'w', encoding='utf-8') as f:
                    f.write(f"Trial: {trial_name}\n"
                            f"Subject ID: {subject_id}\n"
                            f"Duration: {duration}{' (running)' if running else ''}\n"
                            f"Written: {written}\n"
                            f"---\n{note}\n")
                rows.append({"trial": trial_name, "subject_id": subject_id,
                             "duration": duration, "written": written,
                             "note": note})
                rospy.loginfo(f"Saved trial notes: {notes_path}")
            elif os.path.isfile(notes_path):
                os.remove(notes_path)
                rospy.loginfo(f"Removed trial notes: {notes_path}")
        except Exception as e:
            QMessageBox.warning(self, "Notes", f"Could not save notes:\n{e}")
            return

        try:
            with open(csv_path, 'w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=header)
                writer.writeheader()
                writer.writerows(rows)
        except Exception as e:
            QMessageBox.warning(self, "Notes", f"Could not update session_notes.csv:\n{e}")

    def __reset_cfg(self, *keys):
        """Read a reset.* value from the active protocol, falling back to
        defaults when no protocol is loaded."""
        node = (self.__active_protocol or protocol_mod.default_protocol())["reset"]
        for k in keys:
            node = node[k]
        return node

    def __apply_lights(self, key):
        """Set lights per protocol reset.lights[key] ('state' = during setup,
        'trial_state' = when the fish drives): off/on/dim, 0..255 scale."""
        state = self.__reset_cfg("lights", key)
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
                self.logwarn(f"Failed setting lights ({key}): {e}")
        self.__log_event("light_control", f"Brightness set to {brightness}/255 ({key}:{state})")
        self.__session_log("lights", f"{key}={state} brightness={brightness}")
        # Show it without the slider sending a second, full-brightness command.
        self.__lights_slider.blockSignals(True)
        self.__lights_slider.setValue(1 if brightness > 0 else 0)
        self.__lights_slider.blockSignals(False)

    # ---- protocol setup sequence: return -> rotate -> fish -----------------
    # Go Home / Go To and the quarter turn cannot run at once (each cancels or
    # refuses the other), so they run one after the other, driven by
    # go_home/enabled and rotate/active turning False.

    def __start_reset_sequence(self):
        self.__reset_steps = []
        where = self.__reset_cfg("return_to")
        if where != "manual":
            self.__reset_steps.append(("return", where))
        if self.__reset_cfg("rotate", "enabled"):
            self.__reset_steps.append(("rotate", None))
        self.__reset_step_running = None

    def __cancel_reset_sequence(self, why):
        if getattr(self, '_MainWindow__reset_steps', None) or \
                getattr(self, '_MainWindow__reset_step_running', None):
            self.__log_event("reset_sequence", f"cancelled: {why}")
            self.__session_log("reset_sequence", f"cancelled: {why}")
        self.__reset_steps = []
        self.__reset_step_running = None
        if getattr(self, '_MainWindow__setup_running', False):
            self.__setup_running = False
            self.statusBar().showMessage(
                f"Setup stopped ({why}). Pause, then Continue to set up again.", 15000)

    def __reset_next_step(self):
        """Start the next reset step; called again when the running one ends."""
        self.__reset_step_running = None
        while self.__reset_steps:
            kind, arg = self.__reset_steps.pop(0)
            started = (self.__apply_reset_return(arg) if kind == "return"
                       else self.__apply_reset_rotation())
            if started:
                self.__reset_step_running = kind
                return
        if self.__setup_running:
            self.__give_fish_control()

    def __reset_step_ended(self, kind):
        """GUI thread: go_home/enabled or rotate/active went False."""
        if getattr(self, '_MainWindow__reset_step_running', None) == kind:
            self.__reset_next_step()

    def __return_target(self, where):
        """(x, y) normalised floor point for return_to, or None for centre."""
        import random
        if where == "custom":
            x, y = self.__reset_cfg("custom_xy")
            return float(x), float(y)
        if where == "random":
            lo, hi = protocol_mod.RANDOM_RETURN_MARGIN, 1.0 - protocol_mod.RANDOM_RETURN_MARGIN
            return random.uniform(lo, hi), random.uniform(lo, hi)
        return None

    def __apply_reset_return(self, where):
        """center: Go Home. custom / random: Go To that floor point (go_home
        clamps it to the allowed area). True if a routine started."""
        target = self.__return_target(where)
        try:
            if self.__motor_set_speed is not None:
                self.__motor_set_speed(1.0)
            if target is None:
                if self.__go_home_enable is None:
                    self.logwarn("Reset return: go_home not available")
                    return False
                self.__go_home_enable(True)
                text = "center via Go Home"
            else:
                if self.__go_to is None:
                    self.logwarn("Reset return: go_to not available")
                    return False
                resp = self.__go_to(target[0], target[1], "")
                if not resp.success:
                    self.logwarn(f"Reset return refused: {resp.message}")
                    return False
                text = f"{where} ({resp.x:.3f}, {resp.y:.3f}) via Go To"
        except Exception as e:
            self.logwarn(f"Failed return-to-{where}: {e}")
            return False
        self.__log_event("reset_return", text)
        self.__session_log("reset_return", text)
        return True

    def __apply_reset_rotation(self):
        """Closed-loop quarter turns (rotate/quarter_turns) per protocol
        reset.rotate. GUI convention: negative quarter turns = CW. True if
        the turn was accepted."""
        import random
        rot = self.__reset_cfg("rotate")
        if self.__rotate_quarter_turns is None:
            self.logwarn("Reset rotation: rotate service not available")
            return False
        n = rot["num_rotations"]
        if n == "random":
            n = random.randint(1, 4)
        direction = rot["direction"]
        if direction == "random":
            direction = random.choice(("cw", "ccw"))
        quarters = n * (4 if rot["steps"] == "full" else 1)
        signed = -quarters if direction == "cw" else quarters
        try:
            if self.__motor_set_speed is not None:
                self.__motor_set_speed(1.0)
            resp = self.__rotate_quarter_turns(float(signed))
            if resp is not None and not resp.result:
                self.logwarn("Reset rotation refused (see rotate/result)")
                return False
        except Exception as e:
            self.logwarn(f"Reset rotation failed: {e}")
            return False
        text = f"{direction} {n}x{rot['steps']} ({quarters * 90} deg)"
        self.__log_event("reset_rotation", text)
        self.__session_log("reset_rotation", text)
        return True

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
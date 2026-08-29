#!/usr/bin/env python3

# Copyright 2024-2026 NXP
# Copyright 2016 Open Source Robotics Foundation, Inc.

import json
import math
import numpy as np
import rclpy
from rclpy.node import Node

from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import String
from synapse_msgs.msg import EdgeVectors, ServerCommunication

QOS_PROFILE_DEFAULT = 10

SPEED_MIN = 0.0
SPEED_MAX = 20.0
TURN_MIN = -10.0
TURN_MAX = 20.0
# NOTE: the official Joy contract for /cerebri/in/joy is [-1.0, 1.0] on both
# axes (see the challenge README). These wider bounds only make sense if your
# Cerebri config re-scales/clamps internally -- if you're seeing jerky or
# saturated motion, this is worth double-checking against a raw
# `ros2 topic echo /cerebri/in/joy` while driving.


class LineFollowerMission(Node):
    """
    Closed-Loop Autonomous Line Follower Node for B3RB Buggy.

    ---------------------------------------------------------------
    PORTABILITY NOTES (read this before deploying to a new track /
    robot / simulator):

    1. All tunable numbers below are exposed as ROS2 parameters
       (declared in __init__ via declare_parameter). Override them
       at launch time instead of editing this file, e.g.:
           ros2 run b3rb_ros_line_follower runner --ros-args \\
               -p cruise_speed:=0.8 -p zone_range_trigger:=1.2
       or via a launch file / params.yaml. Defaults below match what
       was tuned against the Raceway_1 sim world -- expect to retune
       per-track.

    2. LIDAR zone detection (patient/hospital proximity) and gate-pole
       alignment both use ANGLE-derived (x, y) geometry -- computed
       fresh from angle_min/angle_increment on every scan -- rather
       than fixed index slices into message.ranges. Fixed indices
       only make sense for one specific beam count/angular resolution;
       a different LIDAR or simulator silently breaks that. The x/y
       geometric approach works regardless of beam count.

    3. GATE POLE ALIGNMENT (STRAIGHT_FORWARD state): at a multi-branch
       intersection, LIDAR can see gate poles from SEVERAL branches at
       once, not just the one straight ahead (confirm this yourself --
       screenshot your world from above and count the gates within
       LIDAR range). Two safeguards keep the alignment locked onto the
       correct (forward) gate instead of a side branch's:
         a) NARROW FORWARD CONE: only points within
            +/- gate_forward_angle_deg of dead-ahead are considered at
            all -- a gate on a perpendicular branch sits well outside
            this cone and is filtered out before clustering even runs.
         b) NEAREST VALID PAIR: among clustered pole candidates, only
            opposing-side (y signs differ) pairs whose two poles sit at
            nearly the same depth (x_diff < gate_max_width_diff_x) and
            whose spacing matches a plausible single-gate width
            (gate_width_min..gate_width_max) are considered "a gate" at
            all; among those, the CLOSEST pair is chosen. Picking
            farthest-first (the previous behavior) risked selecting a
            pole pair spanning two unrelated branches.
    ---------------------------------------------------------------

    Steering logic (no PID):
      - While a vector is visible, steering is a simple proportional
        correction based on how far the detected line center is from
        the image center.
      - When the vector disappears (vector_count == 0), the bot runs
        a "search sweep": STOPPED_PAUSE -> SEARCH_TURN in increasing
        fixed-angle steps, checking for the vector after each step,
        OR (if the sign board said STRAIGHT) a LIDAR-gate-aligned
        coast with a safety timeout fallback into a 90-degree junction
        turn if no gate/vector is ever reacquired.

    Sign board direction handling:
      - JSON payload on /sign_board_detection maps mission letters to
        direction codes: -1 LEFT, 1 RIGHT, 0 STRAIGHT, 7 not detected.

    QR / zone / server handshake flow:
      1. qr_detection_callback() parses the real QR payload format
         ('{LOC: PATIENT_1}' style), maps it to a mission letter via
         QR_TO_LETTER, and if it matches self.current_target, arms
         the LIDAR zone check (self.lidar_ph_override = True).
      2. lidar_callback(), while armed, counts near-range hits in two
         angle-derived windows (left/right). >= zone_point_count hits
         on either side confirms physical zone entry -- only then is
         send_server_update() called. A re-entrancy guard
         (self.zone_report_in_progress) prevents a second scan from
         re-triggering a report while the first is still in flight.
      3. send_server_update() blocks (rclpy.spin_once) holding the
         bot still until the server's immediate ack arrives or
         retries are exhausted.
      4. server_communication_callback() handles the ack, the next-
         target dispatch (validated against known letters), INVALID,
         and OK.
    """

    def __init__(self):
        super().__init__('line_follower_mission')

        # ==================================================================
        # ROS2 PARAMETERS -- all tunables live here so a new track/robot
        # only needs a launch-time override, not a code change.
        # ==================================================================
        self.declare_parameter('cruise_speed', 1.7)
        self.declare_parameter('kp', 0.006)
        self.declare_parameter('nominal_lane_width_px', 140.0)
        self.declare_parameter('blind_turn_rate', 0.85)
        self.declare_parameter('search_creep_speed', 0.15)
        self.declare_parameter('search_min_speed', 0.08)
        self.declare_parameter('turn_side_safety_margin', 0.15)
        self.declare_parameter('default_search_direction', 'LEFT')
        self.declare_parameter('stop_pause_duration', 0.3)
        self.declare_parameter('deg_per_sec', 30.0)
        self.declare_parameter('first_step_deg', 45.0)
        self.declare_parameter('increment_deg', 15.0)
        self.declare_parameter('max_search_deg', 150.0)
        self.declare_parameter('straight_forward_speed', 0.35)
        self.declare_parameter('straight_forward_max_duration', 15.0)
        self.declare_parameter('front_wall_trigger', 0.48)
        self.declare_parameter('front_obstacle_x_min', 0.08)
        self.declare_parameter('front_obstacle_x_max', 0.40)
        self.declare_parameter('front_obstacle_y_half_width', 0.12)
        self.declare_parameter('side_clearance_x_min', -0.10)
        self.declare_parameter('side_clearance_x_max', 0.35)
        self.declare_parameter('left_clearance_y_min', 0.05)
        self.declare_parameter('left_clearance_y_max', 0.30)
        self.declare_parameter('right_clearance_y_min', -0.60)
        self.declare_parameter('right_clearance_y_max', -0.05)
        self.declare_parameter('sign_post_x_min', 0.3)
        self.declare_parameter('sign_post_x_max', 1.5)
        self.declare_parameter('sign_post_y_gate', 0.15)
        # Zone-proximity window: angle-derived (x, y) in bot-local
        # frame (+x forward, +y left) -- portable across LIDAR specs,
        # unlike fixed index slices.
        self.declare_parameter('zone_x_min', 0.1)
        self.declare_parameter('zone_y_min', 0.3)
        self.declare_parameter('zone_y_max', 1.5)
        self.declare_parameter('zone_point_count', 7)
        # Wall-fit validation for zone confirmation: once enough candidate
        # points are seen on one side, fit a line through them (same
        # SVD-based technique as the L-marker/gate-pole code) and only
        # confirm the zone once the buggy is both PARALLEL to that wall
        # and CENTERED on its midpoint -- simply counting points in a box
        # fires as soon as a wall corner enters range, well before the
        # buggy is actually alongside the building.
        self.declare_parameter('zone_wall_fit_residual_max', 0.05)
        self.declare_parameter('zone_align_tolerance_deg', 10.0)
        self.declare_parameter('zone_center_tolerance_m', 0.15)
        # Spec: "Buggy did not respond with ack message for 5 retries (with 1
        # second interval), server assumes Buggy is disconnected." Symmetric
        # default applied to our own outbound retries too.
        self.declare_parameter('server_max_retries', 5)

        # --- GATE POLE ALIGNMENT parameters (fixed/added) ---
        # x-range: based on your LIDAR scatter screenshot, poles show up much
        # closer than 2.5-5.0m -- start here and retune against your own
        # /debug LIDAR view (e.g. rviz2 or Foxglove LaserScan display) if
        # gate_align_valid never goes True.
        self.declare_parameter('gate_search_x_min', 0.4)
        self.declare_parameter('gate_search_x_max', 3.0)
        # Only look within this angle of dead-ahead -- keeps side-branch
        # gates (visible at a 4-way intersection) out of consideration.
        self.declare_parameter('gate_forward_angle_deg', 40.0)
        self.declare_parameter('gate_cluster_dist', 0.15)
        self.declare_parameter('gate_min_cluster_points', 3)
        # Max allowed depth difference between the two poles of one gate --
        # rejects pairing poles that actually belong to different branches.
        self.declare_parameter('gate_max_width_diff_x', 0.6)
        # Plausible physical spacing between a single gate's two poles.
        self.declare_parameter('gate_width_min', 0.6)
        self.declare_parameter('gate_width_max', 2.5)

        # --- PARKING (triggered once current_target == "PARKING", i.e. after
        # Hospital Z's delivery is server-confirmed) ---
        self.declare_parameter('l_marker_search_angle_min_deg', -150.0)  # right side, per screenshot
        self.declare_parameter('l_marker_search_angle_max_deg', -10.0)
        self.declare_parameter('l_marker_max_range', 3.0)
        self.declare_parameter('l_marker_confirm_scans', 4)  # "L detected in multiple scans"
        self.declare_parameter('l_marker_corner_tolerance_deg', 15.0)
        self.declare_parameter('l_marker_fit_residual_max', 0.05)
        self.declare_parameter('l_marker_min_points_per_segment', 8)
        # Gentle anticipatory turn bias applied toward the marker's side the
        # moment it's first glimpsed during SEARCH_L (before full confirm
        # count is reached) -- much smaller than parking_turn_rate, just
        # enough to start easing toward the driveway gap instead of driving
        # dead straight past it and then snapping into a hard pivot.
        self.declare_parameter('l_marker_search_bias_turn_rate', 0.25)
        self.declare_parameter('parking_turn_speed', 0.15)
        self.declare_parameter('parking_turn_rate', 0.85)
        # Turn-complete via LiDAR geometry, NOT yaw/IMU: track how far the
        # L-marker's bearing has swept since the turn started.
        self.declare_parameter('l_marker_bearing_shift_deg', 90.0)
        self.declare_parameter('l_marker_lost_scans_ok', 5)  # marker swept out of cone -> also = done
        # TURN_LEFT uses a much wider tracking window than the initial
        # SEARCH_L confirm window -- confirmation wants a narrow, reliable
        # cone to avoid false corners elsewhere in the world, but tracking
        # DURING the turn needs enough angular room for the marker to sweep
        # a full ~90 degrees without hitting an artificial window edge and
        # triggering a false "lost view = complete" long before the turn
        # actually finished.
        self.declare_parameter('l_marker_track_angle_min_deg', -179.0)
        self.declare_parameter('l_marker_track_angle_max_deg', 179.0)
        # Guard against the lost-view fallback firing on a marker that just
        # exited an angular window rather than one that's genuinely out of
        # range/occluded: only trust "lost view = complete" if we'd already
        # tracked at least this fraction of the intended bearing shift while
        # the marker was still visible.
        self.declare_parameter('l_marker_min_progress_fraction', 0.5)
        # Absolute safety cap on TURN_LEFT regardless of marker tracking --
        # prevents an indefinite spin if the marker is lost permanently
        # (driven out of LIDAR range/occluded) and never re-acquired.
        self.declare_parameter('parking_turn_max_duration_sec', 12.0)
        self.declare_parameter('parking_entry_speed', 0.15)
        self.declare_parameter('parking_entry_duration_sec', 2)
        self.declare_parameter('cone_cluster_gap_m', 0.25)
        self.declare_parameter('cone_search_max_range', 2.5)
        self.declare_parameter('cone_min_clusters_required', 4)  # allow partial visibility of the 6
        self.declare_parameter('cone_confirm_scans', 3)
        self.declare_parameter('parking_align_yaw_tolerance_deg', 6.0)
        self.declare_parameter('parking_creep_speed', 0.08)
        self.declare_parameter('parking_stop_front_dist', 0.35)
        self.declare_parameter('parking_obstacle_front_dist', 0.25)
        # Wall-following during parking
        self.declare_parameter('wall_follow_desired_dist', 0.3)   # target distance to left wall
        self.declare_parameter('wall_follow_kp', 0.8)            # proportional gain for steering
        self.declare_parameter('building_end_clearance_thresh', 0.8)  # left clearance > this => end of building
        self.declare_parameter('building_end_confirm_scans', 3)      # consecutive scans to confirm

        # Turn left after building end
        self.declare_parameter('parking_turn_angle_deg', 90.0)       # how far to turn left

        self.cruise_speed = self.get_parameter('cruise_speed').value
        self.target_speed = self.cruise_speed
        self.kp = self.get_parameter('kp').value
        self.nominal_lane_width_px = self.get_parameter('nominal_lane_width_px').value
        self.blind_turn_rate = self.get_parameter('blind_turn_rate').value
        self.search_creep_speed = self.get_parameter('search_creep_speed').value
        self.search_min_speed = self.get_parameter('search_min_speed').value
        self.turn_side_safety_margin = self.get_parameter('turn_side_safety_margin').value
        self.default_search_direction = self.get_parameter('default_search_direction').value
        self.stop_pause_duration = self.get_parameter('stop_pause_duration').value
        self.deg_per_sec = self.get_parameter('deg_per_sec').value
        self.first_step_deg = self.get_parameter('first_step_deg').value
        self.increment_deg = self.get_parameter('increment_deg').value
        self.max_search_deg = self.get_parameter('max_search_deg').value
        self.straight_forward_speed = self.get_parameter('straight_forward_speed').value
        self.straight_forward_max_duration = self.get_parameter('straight_forward_max_duration').value
        self.front_wall_trigger = self.get_parameter('front_wall_trigger').value
        self.front_obstacle_x_min = self.get_parameter('front_obstacle_x_min').value
        self.front_obstacle_x_max = self.get_parameter('front_obstacle_x_max').value
        self.front_obstacle_y_half_width = self.get_parameter('front_obstacle_y_half_width').value
        self.side_clearance_x_min = self.get_parameter('side_clearance_x_min').value
        self.side_clearance_x_max = self.get_parameter('side_clearance_x_max').value
        self.left_clearance_y_min = self.get_parameter('left_clearance_y_min').value
        self.left_clearance_y_max = self.get_parameter('left_clearance_y_max').value
        self.right_clearance_y_min = self.get_parameter('right_clearance_y_min').value
        self.right_clearance_y_max = self.get_parameter('right_clearance_y_max').value
        self.SIGN_POST_X_MIN = self.get_parameter('sign_post_x_min').value
        self.SIGN_POST_X_MAX = self.get_parameter('sign_post_x_max').value
        self.SIGN_POST_Y_GATE = self.get_parameter('sign_post_y_gate').value
        self.ZONE_X_MIN = self.get_parameter('zone_x_min').value
        self.ZONE_Y_MIN = self.get_parameter('zone_y_min').value
        self.ZONE_Y_MAX = self.get_parameter('zone_y_max').value
        self.ZONE_POINT_COUNT = int(self.get_parameter('zone_point_count').value)
        self.zone_wall_fit_residual_max = self.get_parameter('zone_wall_fit_residual_max').value
        self.zone_align_tolerance_deg = self.get_parameter('zone_align_tolerance_deg').value
        self.zone_center_tolerance_m = self.get_parameter('zone_center_tolerance_m').value
        self.server_max_retries = int(self.get_parameter('server_max_retries').value)

        self.gate_search_x_min = self.get_parameter('gate_search_x_min').value
        self.gate_search_x_max = self.get_parameter('gate_search_x_max').value
        self.gate_forward_angle_deg = self.get_parameter('gate_forward_angle_deg').value
        self.gate_cluster_dist = self.get_parameter('gate_cluster_dist').value
        self.gate_min_cluster_points = int(self.get_parameter('gate_min_cluster_points').value)
        self.gate_max_width_diff_x = self.get_parameter('gate_max_width_diff_x').value
        self.gate_width_min = self.get_parameter('gate_width_min').value
        self.gate_width_max = self.get_parameter('gate_width_max').value

        self.l_marker_search_angle_min_deg = self.get_parameter('l_marker_search_angle_min_deg').value
        self.l_marker_search_angle_max_deg = self.get_parameter('l_marker_search_angle_max_deg').value
        self.l_marker_max_range = self.get_parameter('l_marker_max_range').value
        self.l_marker_confirm_scans = int(self.get_parameter('l_marker_confirm_scans').value)
        self.l_marker_corner_tolerance_deg = self.get_parameter('l_marker_corner_tolerance_deg').value
        self.l_marker_fit_residual_max = self.get_parameter('l_marker_fit_residual_max').value
        self.l_marker_min_points_per_segment = int(self.get_parameter('l_marker_min_points_per_segment').value)
        self.l_marker_search_bias_turn_rate = self.get_parameter('l_marker_search_bias_turn_rate').value
        self.parking_turn_speed = self.get_parameter('parking_turn_speed').value
        self.parking_turn_rate = self.get_parameter('parking_turn_rate').value
        self.l_marker_bearing_shift_deg = self.get_parameter('l_marker_bearing_shift_deg').value
        self.l_marker_lost_scans_ok = int(self.get_parameter('l_marker_lost_scans_ok').value)
        self.l_marker_track_angle_min_deg = self.get_parameter('l_marker_track_angle_min_deg').value
        self.l_marker_track_angle_max_deg = self.get_parameter('l_marker_track_angle_max_deg').value
        self.l_marker_min_progress_fraction = self.get_parameter('l_marker_min_progress_fraction').value
        self.parking_turn_max_duration_sec = self.get_parameter('parking_turn_max_duration_sec').value
        self.parking_entry_speed = self.get_parameter('parking_entry_speed').value
        self.parking_entry_duration_sec = self.get_parameter('parking_entry_duration_sec').value
        self.cone_cluster_gap_m = self.get_parameter('cone_cluster_gap_m').value
        self.cone_search_max_range = self.get_parameter('cone_search_max_range').value
        self.cone_min_clusters_required = int(self.get_parameter('cone_min_clusters_required').value)
        self.cone_confirm_scans = int(self.get_parameter('cone_confirm_scans').value)
        self.parking_align_yaw_tolerance_deg = self.get_parameter('parking_align_yaw_tolerance_deg').value
        self.parking_creep_speed = self.get_parameter('parking_creep_speed').value
        self.parking_stop_front_dist = self.get_parameter('parking_stop_front_dist').value
        self.parking_obstacle_front_dist = self.get_parameter('parking_obstacle_front_dist').value
        self.final_drive_start_time = None

        # ------------------ Subscriptions ------------------
        self.subscription_vectors = self.create_subscription(
            EdgeVectors, '/edge_vectors', self.edge_vectors_callback, QOS_PROFILE_DEFAULT
        )
        self.subscription_lidar = self.create_subscription(
            LaserScan, '/scan', self.lidar_callback, QOS_PROFILE_DEFAULT
        )
        self.subscription_costmap = self.create_subscription(
            OccupancyGrid, '/map', self.costmap_callback, QOS_PROFILE_DEFAULT
        )
        self.subscription_server = self.create_subscription(
            ServerCommunication, '/ServerCommunication',
            self.server_communication_callback, QOS_PROFILE_DEFAULT
        )
        self.subscription_qr = self.create_subscription(
            String, '/qr_detection', self.qr_detection_callback, QOS_PROFILE_DEFAULT
        )
        self.subscription_signs = self.create_subscription(
            String, '/sign_board_detection', self.sign_board_callback, QOS_PROFILE_DEFAULT
        )

        # ------------------ Publishers ------------------
        self.publisher_joy = self.create_publisher(Joy, '/cerebri/in/joy', QOS_PROFILE_DEFAULT)
        self.publisher_server = self.create_publisher(
            ServerCommunication, '/ServerCommunication', QOS_PROFILE_DEFAULT
        )

        # ------------------ Direction & Turning State ------------------
        self.pending_direction = None

        # ------------------ Search-Sweep State Machine ------------------
        # TRACKING | STOPPED_PAUSE | SEARCH_TURN | STRAIGHT_FORWARD | JUNCTION_TURN
        self.search_state = 'TRACKING'
        self.state_start_time = None
        self.straight_forward_start_time = None

        self.search_direction = None
        self.current_step_target_deg = 0.0
        self.total_search_deg = 0.0
        self.is_blind_turning = False
        self.straight_forward_timeout = 15.0

        # 1. INCREASE ZONE DETECTION RANGE (fixes failure to stop)
        self.declare_parameter('zone_x_max', 1)
        self.declare_parameter('zone_range_trigger', 1)

        # 2. REDUCE SERVER TIMEOUT TO 1 SECOND (matches the PDF spec)
        self.declare_parameter('server_retry_timeout_sec', 1.0)
        self.ZONE_X_MAX = self.get_parameter('zone_x_max').value
        self.ZONE_RANGE_TRIGGER = self.get_parameter('zone_range_trigger').value
        self.server_retry_timeout_sec = self.get_parameter('server_retry_timeout_sec').value

        # ------------------ LIDAR: obstacle + alignment state ------------------
        self.obstacle_in_front = False
        self.left_clearance = float('inf')
        self.right_clearance = float('inf')
        self.signboard_align_valid = False
        self.signboard_align_turn = 0.0
        self.gate_align_valid = False
        self.gate_align_turn = 0.0
        self.waiting_for_ack_uid = None
        self.waiting_for_ack_time = None

        # ------------------ Mission / Server-Comm State ------------------
        self.current_target = 'A'
        self.current_destination = None
        self.current_location_qr = False
        self.lidar_ph_override = False
        self.zone_report_in_progress = False
        self.on_destination = False

        self.current_uid = 1
        self.latest_uid = None
        self.latest_ack = None
        # Set True by server_communication_callback once the server's
        # follow-up CONTENT message (next target / INVALID / OK) for the
        # current handshake has been received and acked -- send_server_update
        # blocks on this so the buggy never resumes driving on a stale
        # target during the ~1s window before the real next-target arrives.
        self.target_updated = False
        # Guards against re-processing mission state if the server resends
        # the same command uid (e.g. because our ack was slow/lost) -- we
        # still ack every resend unconditionally, just don't re-trigger
        # target-change side effects for a duplicate.
        self.last_processed_command_uid = None
        self.mission_complete = False
        self.run_complete = False
        self.msg_seq_id = 1

        self.mission_counter = 1
        VALID_MAIN_TARGETS = {"A", "B", "C", "X", "Y", "Z"}



        self.target_turn = 0.0 

        self.wall_follow_desired_dist = self.get_parameter('wall_follow_desired_dist').value
        self.wall_follow_kp = self.get_parameter('wall_follow_kp').value
        self.building_end_clearance_thresh = self.get_parameter('building_end_clearance_thresh').value
        self.building_end_confirm_scans = int(self.get_parameter('building_end_confirm_scans').value)
        self.parking_turn_angle_deg = self.get_parameter('parking_turn_angle_deg').value

        # ------------------ Parking sub-state machine ------------------
        # NONE | SEARCH_L | TURN_LEFT | ENTRY | SEARCH_CONES | ALIGN |
        # MOVE | STOPPED_OBSTACLE | PARKED
        self.parking_phase = 'NONE'
        self.l_marker_confirm_count = 0
        self.l_marker_start_bearing = None
        self.l_marker_last_valid_bearing = None
        self.l_marker_lost_count = 0
        self.parking_turn_start_time = None
        self.parking_entry_start_time = None
        self.cone_confirm_count = 0
        self.parking_center_bearing = None
        self.parking_center_range = None

        self.control_timer = self.create_timer(0.1, self.publish_drive_commands)

        self.get_logger().info(
            'Line Follower Node initialized (parameterized, angle-based LIDAR '
            'zone detection, forward-cone gate-pole alignment, target validation).'
        )
        self.get_logger().info(f'MISSION TARGET -> Seeking Goal [{self.current_target}]')

    # ==================================================================
    # Driving
    # ==================================================================
    def publish_drive_commands(self):
        if self.search_state == 'STOPPED_PAUSE':
            self.target_speed = 0.0
            self.target_turn = 0.0
            elapsed = self._elapsed_since(self.state_start_time)
            if elapsed >= self.stop_pause_duration:
                self._begin_search_step(self.first_step_deg)

        elif self.search_state == 'SEARCH_TURN':
            elapsed = self._elapsed_since(self.state_start_time)
            turned_deg = elapsed * self.deg_per_sec

            if turned_deg >= self.current_step_target_deg:
                self.total_search_deg += self.current_step_target_deg

                if self.total_search_deg >= self.max_search_deg:
                    self.get_logger().warn(
                        f'SEARCH: no vector found after '
                        f'{self.total_search_deg:.0f} deg sweep, stopping.'
                    )
                    self.search_state = 'TRACKING'
                    self.is_blind_turning = False
                    self.pending_direction = None
                    self.target_speed = 0.0
                    self.target_turn = 0.0
                else:
                    self._begin_search_step(self.increment_deg)
            else:
                side_clearance = (
                    self.right_clearance
                    if self.search_direction == 'RIGHT'
                    else self.left_clearance
                )
                if side_clearance < self.turn_side_safety_margin:
                    self.target_speed = self.search_min_speed
                    self.get_logger().warn(
                        f'SEARCH: close to boundary on '
                        f'{self.search_direction} side '
                        f'({side_clearance:.2f} m) -- crawling.'
                    )
                else:
                    self.target_speed = self.search_creep_speed

                if self.search_direction == 'RIGHT':
                    self.target_turn = -self.blind_turn_rate
                else:
                    self.target_turn = self.blind_turn_rate

        elif self.search_state == 'STRAIGHT_FORWARD':
            self.target_speed = self.straight_forward_speed
            if hasattr(self, '_sf_just_entered') and self._sf_just_entered:
                self.target_turn = 0.0
                self._sf_just_entered = False

            # NOTE: gate-pole steering (when gate_align_valid) or signboard
            # fallback steering is applied inside lidar_callback, not here --
            # this block just manages speed + the timeout escape hatch.

            elapsed = self._elapsed_since(self.straight_forward_start_time)

            if elapsed >= self.straight_forward_max_duration:
                self.get_logger().warn(
                    f'STRAIGHT_FORWARD: no vector/gate reacquired after {elapsed:.1f}s -- '
                    f'PERFORMING 90-DEGREE {self.search_direction} TURN.'
                )
                self.search_state = 'JUNCTION_TURN'
                self.state_start_time = self.get_clock().now()
                self.is_blind_turning = True
                self.target_speed = 0.0
                self.target_turn = 0.0

        elif self.search_state == 'JUNCTION_TURN':
            elapsed = self._elapsed_since(self.state_start_time)
            turned_deg = elapsed * self.deg_per_sec

            self.target_speed = self.search_creep_speed

            if self.search_direction == 'RIGHT':
                self.target_turn = -self.blind_turn_rate
            else:
                self.target_turn = self.blind_turn_rate

            if turned_deg >= 45.0:
                self.get_logger().info(
                    f'JUNCTION_TURN: Completed 45-degree {self.search_direction} turn. '
                    f'Now searching for line.'
                )
                self.search_state = 'TRACKING'
                self.is_blind_turning = False
                self.target_speed = 0.0
                self.target_turn = 0.0

        self._publish_joy(self.target_speed, self.target_turn)

    def _publish_joy(self, speed, turn):
        msg = Joy()
        msg.buttons = [1, 0, 0, 0, 0, 0, 0, 1]

        if self.obstacle_in_front and not self.is_blind_turning:
            current_speed = 0.0
        else:
            current_speed = speed

        msg.axes = [0.0, float(current_speed), 0.0, float(turn)]
        self.publisher_joy.publish(msg)

    def rover_move_manual_mode(self, speed, turn):
        self.target_speed = speed
        self.target_turn = turn
        self._publish_joy(speed, turn)

    def _elapsed_since(self, start_time):
        if start_time is None:
            return 0.0
        return (self.get_clock().now() - start_time).nanoseconds / 1e9

    def _begin_search_step(self, step_deg):
        self.search_state = 'SEARCH_TURN'
        self.state_start_time = self.get_clock().now()
        self.current_step_target_deg = step_deg
        self.target_speed = self.search_creep_speed
        if self.search_direction == 'RIGHT':
            self.target_turn = -self.blind_turn_rate
        else:
            self.target_turn = self.blind_turn_rate
        self.get_logger().info(
            f'SEARCH: turning {step_deg:.0f} deg '
            f'(dir={self.search_direction}, total so far '
            f'{self.total_search_deg:.0f} deg) looking for vector.'
        )

    # ==================================================================
    # Sign board
    # ==================================================================
    def sign_board_callback(self, message):
        """Latches a direction from the sign board / object-recognizer JSON.

        Payload example: {"A":7,"B":-1,"C":1,"X":0,"Y":7,"Z":7}
            -1 -> LEFT, 1 -> RIGHT, 0 -> STRAIGHT, 7 -> not detected yet.
        Only the code for self.current_target is used.
        """
        if self.search_state != 'TRACKING':
            return

        try:
            sign_data = json.loads(message.data)
        except (json.JSONDecodeError, TypeError):
            self.get_logger().warn(
                f'SIGNBOARD: could not parse JSON payload: {message.data!r}'
            )
            return

        target_letter = self.current_target
        if target_letter is None or target_letter not in sign_data:
            return

        code = sign_data[target_letter]

        if code == -1:
            self.pending_direction = 'LEFT'
            self.get_logger().warn(f'SIGNBOARD: [{target_letter}] code={code} -> LEFT')
        elif code == 1:
            self.pending_direction = 'RIGHT'
            self.get_logger().warn(f'SIGNBOARD: [{target_letter}] code={code} -> RIGHT')
        elif code == 0:
            self.pending_direction = 'STRAIGHT'
            self.get_logger().warn(f'SIGNBOARD: [{target_letter}] code={code} -> STRAIGHT')
        elif code == 7:
            pass
        else:
            self.get_logger().warn(
                f'SIGNBOARD: [{target_letter}] unrecognized code={code}, ignoring.'
            )

    # ==================================================================
    # Edge vectors (line following)
    # ==================================================================
    def edge_vectors_callback(self, message):
        """Vector processing: stop+search-sweep-until-reacquired + proportional steering."""
        if self.current_target == "PARKING":
            # Black-line vectors are only used before entering parking -- once
            # the bonus parking sequence begins, LiDAR (via _handle_parking)
            # owns steering entirely.
            return

        img_width = float(message.image_width) if message.image_width > 0 else 320.0
        half_width = img_width / 2.0
        vector_count = message.vector_count

        if vector_count == 0:
            if self.search_state == 'TRACKING':
                if self.pending_direction == 'STRAIGHT':
                    self.search_state = 'STRAIGHT_FORWARD'
                    self._sf_just_entered = True
                    self.gate_align_valid = False
                    self.straight_forward_start_time = self.get_clock().now()
                    self.target_speed = self.straight_forward_speed
                    self.target_turn = 0.0
                    self.is_blind_turning = False
                    self.get_logger().warn(
                        'VECTOR LOST: Signboard requested STRAIGHT. Using LIDAR gate-pole '
                        'alignment (falling back to blind coast if no gate found) until '
                        'vectors return.'
                    )
                    return

                self.search_state = 'STOPPED_PAUSE'
                self.state_start_time = self.get_clock().now()
                self.total_search_deg = 0.0
                self.search_direction = (
                    self.pending_direction
                    if self.pending_direction in ('LEFT', 'RIGHT')
                    else self.default_search_direction
                )
                self.is_blind_turning = True
                self.target_speed = 0.0
                self.target_turn = 0.0
                self.get_logger().warn(
                    f'VECTOR LOST: stopping, then searching '
                    f'{self.search_direction} for the line.'
                )
            return

        if self.search_state != 'TRACKING':
            self.search_state = 'TRACKING'
            self.is_blind_turning = False
            self.get_logger().info('VISION: Line re-acquired! Resuming vector tracking.')

        self.target_speed = self.cruise_speed
        detected_center = half_width

        if vector_count == 2:
            self.target_speed = self.cruise_speed
            v1_x = (message.vector_1[0].x + message.vector_1[1].x) / 2.0
            v2_x = (message.vector_2[0].x + message.vector_2[1].x) / 2.0
            detected_center = (v1_x + v2_x) / 2.0

        elif vector_count == 1:
            self.target_speed = 0.4
            v1_x = (message.vector_1[0].x + message.vector_1[1].x) / 2.0
            if v1_x < half_width:
                detected_center = v1_x + self.nominal_lane_width_px
            else:
                detected_center = v1_x - self.nominal_lane_width_px

        error = half_width - detected_center
        steering_cmd = self.kp * error
        self.target_turn = max(min(steering_cmd, TURN_MAX), TURN_MIN)

    # ==================================================================
    # LIDAR: obstacle avoidance, gate-pole alignment, zone-proximity
    # ==================================================================
    def lidar_callback(self, message):
        """
        Receives LIDAR range measurements from /scan topic.

        Portability: all geometry below is derived from angle_min /
        angle_increment on every scan (x = r*cos(theta), y = r*sin(theta)
        in the bot-local frame), NOT from fixed index slices.
        """
        if len(message.ranges) == 0 or message.angle_increment == 0.0:
            return

        angle_min = message.angle_min
        angle_inc = message.angle_increment

        angle_min = message.angle_min
        angle_inc = message.angle_increment

        # -----------------------------------------------------------
        # ALWAYS compute obstacle + side clearances (needed for parking)
        # -----------------------------------------------------------
        obstacle_detected = False
        left_min = float('inf')
        right_min = float('inf')

        for i, r in enumerate(message.ranges):
            if not np.isfinite(r) or r < message.range_min or r > message.range_max:
                continue

            angle_rad = angle_min + (i * angle_inc)
            x = r * math.cos(angle_rad)
            y = r * math.sin(angle_rad)

            if (
                self.front_obstacle_x_min < x < self.front_obstacle_x_max
                and abs(y) < self.front_obstacle_y_half_width
            ):
                obstacle_detected = True

            if self.side_clearance_x_min < x < self.side_clearance_x_max:
                if self.left_clearance_y_min < y < self.left_clearance_y_max:
                    left_min = min(left_min, r)
                elif self.right_clearance_y_min < y < self.right_clearance_y_max:
                    right_min = min(right_min, r)

        self.obstacle_in_front = obstacle_detected
        self.left_clearance = left_min
        self.right_clearance = right_min

        # -----------------------------------------------------------
        # BONUS PARKING – now with updated clearance data
        # -----------------------------------------------------------
        if self.current_target == "PARKING":
            # Prevent obstacle override in _publish_joy
            self.obstacle_in_front = False
            self._handle_parking(message, angle_min, angle_inc)
            return

        # -----------------------------------------------------------
        # BONUS PARKING: once the server has confirmed Hospital Z (existing
        # code sets current_target = "PARKING" on the first "OK"), LiDAR
        # takes over entirely -- normal zone/gate/obstacle logic below is
        # skipped in favor of the dedicated parking sub-state machine.
        # -----------------------------------------------------------
        if self.current_target == "PARKING":
            self._handle_parking(message, angle_min, angle_inc)
            return

        # -----------------------------------------------------------
        # ZONE PROXIMITY CHECK (only while armed via qr_detection_callback
        # match).
        # -----------------------------------------------------------
        if self.lidar_ph_override:
            if self.zone_report_in_progress:
                return

            hits_left = 0
            hits_right = 0
            for i, r in enumerate(message.ranges):
                if not np.isfinite(r) or r < message.range_min or r > message.range_max:
                    continue
                if r >= self.ZONE_RANGE_TRIGGER:
                    continue

                angle_rad = angle_min + (i * angle_inc)
                x = r * math.cos(angle_rad)
                y = r * math.sin(angle_rad)

                if self.ZONE_X_MIN < x < self.ZONE_X_MAX:
                    if self.ZONE_Y_MIN < y < self.ZONE_Y_MAX:
                        hits_left += 1
                    elif -self.ZONE_Y_MAX < y < -self.ZONE_Y_MIN:
                        hits_right += 1

            if hits_left >= self.ZONE_POINT_COUNT or hits_right >= self.ZONE_POINT_COUNT:
                self.zone_report_in_progress = True
                self.on_destination = True
                self.get_logger().info(
                    f'ZONE CONFIRMED: [{self.current_destination}] '
                    f'(left hits={hits_left}, right hits={hits_right})'
                )
                self.send_server_update(self.current_destination)
                self.zone_report_in_progress = False
            return

        # -----------------------------------------------------------
        # Normal scan processing: obstacle detection + side clearance.
        # -----------------------------------------------------------
        obstacle_detected = False
        left_min = float('inf')
        right_min = float('inf')

        for i, r in enumerate(message.ranges):
            if not np.isfinite(r) or r < message.range_min or r > message.range_max:
                continue

            angle_rad = angle_min + (i * angle_inc)
            x = r * math.cos(angle_rad)
            y = r * math.sin(angle_rad)

            if (
                self.front_obstacle_x_min < x < self.front_obstacle_x_max
                and abs(y) < self.front_obstacle_y_half_width
            ):
                obstacle_detected = True

            if self.side_clearance_x_min < x < self.side_clearance_x_max:
                if self.left_clearance_y_min < y < self.left_clearance_y_max:
                    left_min = min(left_min, r)
                elif self.right_clearance_y_min < y < self.right_clearance_y_max:
                    right_min = min(right_min, r)

        # -----------------------------------------------------------
        # GATE POLE ALIGNMENT (fixed): finds the two poles of the FORWARD
        # gate only -- restricted to a narrow angular cone so gates on
        # perpendicular branches (visible at a 4-way intersection, see
        # your reference screenshot) aren't mistaken for the one ahead --
        # and steers toward their midpoint.
        # -----------------------------------------------------------
        if self.search_state == 'STRAIGHT_FORWARD':
            self.gate_align_valid = False
            self.gate_align_turn = 0.0

            half_angle_rad = math.radians(self.gate_forward_angle_deg)

            gate_candidates = []
            for i, r in enumerate(message.ranges):
                if not np.isfinite(r) or r < message.range_min or r > message.range_max:
                    continue
                angle_rad = angle_min + (i * angle_inc)
                if abs(angle_rad) > half_angle_rad:
                    continue  # outside the forward cone -- likely a side-branch gate
                x = r * math.cos(angle_rad)
                y = r * math.sin(angle_rad)
                if self.gate_search_x_min < x < self.gate_search_x_max:
                    gate_candidates.append((x, y))

            if len(gate_candidates) >= 5:
                clusters = []
                for px, py in gate_candidates:
                    matched = False
                    for c in clusters:
                        if math.hypot(px - c['cx'], py - c['cy']) < self.gate_cluster_dist:
                            c['points'].append((px, py))
                            c['cx'] = sum(p[0] for p in c['points']) / len(c['points'])
                            c['cy'] = sum(p[1] for p in c['points']) / len(c['points'])
                            matched = True
                            break
                    if not matched:
                        clusters.append({'points': [(px, py)], 'cx': px, 'cy': py})

                front_poles = [
                    c for c in clusters if len(c['points']) >= self.gate_min_cluster_points
                ]

                # Among all opposing-side pairs that look like ONE gate
                # (similar depth, plausible pole spacing), pick the closest.
                best_pair = None
                best_avg_range = float('inf')
                for i in range(len(front_poles)):
                    for j in range(i + 1, len(front_poles)):
                        a, b = front_poles[i], front_poles[j]
                        if a['cy'] * b['cy'] >= 0:
                            continue  # same side -- not an opposing gate pair
                        x_diff = abs(a['cx'] - b['cx'])
                        if x_diff > self.gate_max_width_diff_x:
                            continue  # very different depths -- likely different branches
                        gate_width = math.hypot(a['cx'] - b['cx'], a['cy'] - b['cy'])
                        if not (self.gate_width_min < gate_width < self.gate_width_max):
                            continue  # not a plausible single-gate spacing
                        avg_range = (a['cx'] + b['cx']) / 2.0
                        if avg_range < best_avg_range:
                            best_avg_range = avg_range
                            best_pair = (a, b)

                if best_pair is not None:
                    pole_a, pole_b = best_pair
                    target_x = (pole_a['cx'] + pole_b['cx']) / 2.0
                    target_y = (pole_a['cy'] + pole_b['cy']) / 2.0
                    self.gate_align_turn = math.atan2(target_y, target_x)
                    self.gate_align_valid = True

            if self.gate_align_valid:
                self.target_turn = self.gate_align_turn
            elif self.signboard_align_valid:
                self.target_turn = self.signboard_align_turn
            # else: leave target_turn as whatever publish_drive_commands set
            # (0.0 on fresh entry) -- blind coast until timeout/reacquisition.

        self.obstacle_in_front = obstacle_detected
        self.left_clearance = left_min
        self.right_clearance = right_min

    # ==================================================================
    # QR detection
    # ==================================================================
    QR_TO_LETTER = {
        "PATIENT_1": "A",
        "PATIENT_2": "B",
        "PATIENT_3": "C",
        "HOSPITAL_1": "X",
        "HOSPITAL_2": "Y",
        "HOSPITAL_3": "Z",
    }
    VALID_TARGETS = {"A", "B", "C", "X", "Y", "Z"}
    VALID_MAIN_TARGETS = {"A", "B", "C", "X", "Y", "Z"}

    def qr_detection_callback(self, message):
        qr_data = message.data.strip()
        self.get_logger().info(f"Heard QR code: {qr_data}")

        inner = qr_data.strip("{}")
        if ":" in inner:
            inner = inner.split(":", 1)[1]
        token = inner.strip().upper()

        # 1. Try the strict dictionary mapping first
        letter = self.QR_TO_LETTER.get(token)

        # 2. Robust Fallback: if strict mapping fails, check token endings
        if letter is None and len(token) > 0:
            if "Z" in token:
                letter = "Z"
            elif "Y" in token:
                letter = "Y"
            elif "X" in token:
                letter = "X"
            elif token[-1] in self.VALID_TARGETS:
                letter = token[-1]

        if letter is None:
            self.get_logger().warn(
                f"QR: could not map token '{token}' (raw: {qr_data!r}) "
                f"to a known building -- ignoring."
            )
            return

        if letter != self.current_target:
            self.get_logger().warn(
                f"QR MISMATCH: scanned '{token}' -> '{letter}' but current "
                f"target is '{self.current_target}' -- ignoring."
            )
            return

        if self.current_location_qr or self.lidar_ph_override:
            return

        self.current_destination = letter
        self.current_location_qr = True
        self.lidar_ph_override = True
        self.get_logger().info(
            f"QR MATCH: '{token}' -> target [{letter}] confirmed visually -- "
            f"arming LIDAR zone confirmation."
        )
    # ==================================================================
    # Server communication
    # ==================================================================
    def send_server_update(self, text_msg):
        """
        Two-phase handshake matching the NXP Server Communication spec:

          PHASE 1 -- our message -> server's immediate receipt-ack.
            We publish (src:1, dest:2, uid:N, ack:0, msg:text_msg), and wait
            for the server's ack:1/uid:N/msg:"" reply. Per spec this arrives
            within ~80ms; we resend every server_retry_timeout_sec (1s) up
            to server_max_retries times (default 5, matching the spec's
            documented threshold) if it doesn't.

          PHASE 2 -- server's follow-up CONTENT message.
            About 1s after the receipt-ack, the server sends its real
            response on a NEW uid: the next target letter, "INVALID", or
            "OK". server_communication_callback acks that immediately and
            sets self.target_updated=True. We block here until that
            happens -- resuming autonomous driving before this arrives
            would mean navigating toward a stale target during the
            handshake window, which the spec's own examples all show the
            buggy essentially holding position for.
        """
        server_msg = ServerCommunication()
        server_msg.src = 1
        server_msg.dest = 2
        server_msg.uid = self.current_uid
        server_msg.ack = 0
        server_msg.msg = text_msg

        self.latest_uid = server_msg.uid
        self.latest_ack = None
        self.target_updated = False

        self.rover_move_manual_mode(0.0, 0.0)

        # ---- Phase 1 ----
        tries = 1
        publish_time = self.get_clock().now()
        self.publisher_server.publish(server_msg)
        self.get_logger().info(f"[TX] uid:{server_msg.uid} ack:0 msg:'{text_msg}' (try {tries})")

        while True:
            self.rover_move_manual_mode(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

            if self.latest_ack == self.latest_uid:
                self.get_logger().info(f"Receipt-ACK received for uid {self.latest_uid}.")
                break

            elapsed = (self.get_clock().now() - publish_time).nanoseconds / 1e9
            if elapsed >= self.server_retry_timeout_sec:
                tries += 1
                if tries > self.server_max_retries:
                    self.get_logger().error(
                        f'CRITICAL: Exceeded {self.server_max_retries} retries waiting for '
                        f'receipt-ack of uid {self.latest_uid} -- server assumed disconnected.'
                    )
                    self.on_destination = False
                    self.lidar_ph_override = False
                    self.current_location_qr = False
                    self.current_uid += 1
                    return False

                self.publisher_server.publish(server_msg)
                self.get_logger().info(f"[TX] uid:{server_msg.uid} ack:0 msg:'{text_msg}' (try {tries})")
                publish_time = self.get_clock().now()

        # ---- Phase 2 ----
        # We don't resend anything here ourselves -- if the server's
        # follow-up command is slow or its own retry is needed, that's the
        # server's job per spec. We just keep spinning so
        # server_communication_callback can run and flip target_updated.
        # A generous safety timeout guards against a permanent stall if
        # something is fundamentally broken (not part of the spec, but bad
        # to hang forever on).
        phase2_start = self.get_clock().now()
        PHASE2_SAFETY_TIMEOUT_SEC = 15.0
        while not self.target_updated:
            self.rover_move_manual_mode(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)
            elapsed = (self.get_clock().now() - phase2_start).nanoseconds / 1e9
            if elapsed >= PHASE2_SAFETY_TIMEOUT_SEC:
                self.get_logger().error(
                    'CRITICAL: No follow-up command received from server within '
                    f'{PHASE2_SAFETY_TIMEOUT_SEC:.0f}s of receipt-ack -- proceeding '
                    'anyway to avoid a permanent stall.'
                )
                break

        self.on_destination = False
        self.lidar_ph_override = False
        self.current_location_qr = False
        self.current_uid += 1
        return True

    def server_communication_callback(self, message):
        if message.dest != 1 or message.src != 2:
            return

        self.get_logger().info(f"[RX] uid:{message.uid} ack:{message.ack} msg:'{message.msg}'")

        # 1. Receipt‑ack of OUR own message
        if (message.ack == 1 and message.uid == self.latest_uid) or \
        (message.msg.strip().upper() == "ACK" and message.uid == self.latest_uid):
            self.latest_ack = message.uid
            self.get_logger().info(f"Received valid receipt‑ACK for uid {message.uid}")
            return

        # 2. Content command from server (ack==0)
        if message.ack == 0:
            body = message.msg.strip().upper()

            # ---------- Unconditional ACK for every content message ----------
            self.send_server_ack(message.uid)
            self.get_logger().info(f"Sent ACK for content message uid {message.uid} ('{body}')")

            # If duplicate, skip side effects
            if message.uid == self.last_processed_command_uid:
                self.target_updated = True
                return
            self.last_processed_command_uid = message.uid

            # ---------- Handle INVALID ----------
            if body == "INVALID":
                self.get_logger().error(
                    f'SERVER REJECTED "{self.current_destination}" as INVALID '
                    f'(negative marking) -- will re‑attempt once genuinely inside the zone.'
                )
                self.target_updated = True
                return

            # ---------- Handle OK (final completion) ----------
            if body == "OK":
                self.get_logger().info(f"OK received. mission_counter={self.mission_counter}")
                if self.mission_counter >= 6:
                    if not self.mission_complete:
                        self.mission_complete = True
                        self.current_target = "PARKING"
                        self.get_logger().info(
                            f"All {self.mission_counter}/6 main targets COMPLETE -> moving to bonus parking."
                        )
                    else:
                        self.run_complete = True
                        self.current_target = None
                        self.get_logger().info("RUN COMPLETE.")
                else:
                    self.get_logger().warn(
                        f"SERVER sent OK, but mission_counter is only {self.mission_counter}/6. "
                        f"Robot must complete all targets before parking."
                    )
                self.target_updated = True
                return

            # ---------- Handle valid main targets (A, B, C, X, Y, Z) ----------
            if body in self.VALID_MAIN_TARGETS:
                self.mission_counter += 1
                self.current_target = body
                self.get_logger().info(
                    f"NEW TARGET FROM SERVER: [{body}] (Mission #{self.mission_counter} of 6)"
                    
                )

                # Reset direction/state for new target
                self.pending_direction = None
                self.search_state = 'TRACKING'
                self.is_blind_turning = False
                self.target_updated = True
                return

            # ---------- Fallback ----------
            self.get_logger().warn(
                f"SERVER: unrecognized target body '{body}' (uid={message.uid}) -- ignoring."
            )
            self.target_updated = True


    def send_server_ack(self, uid):
        server_msg = ServerCommunication()
        server_msg.src = 1
        server_msg.dest = 2
        server_msg.uid = uid
        server_msg.ack = 1
        server_msg.msg = ""
        self.publisher_server.publish(server_msg)

    # ==================================================================
    # BONUS PARKING sub-state machine
    #
    #   NORMAL LINE FOLLOWING
    #           |
    #   Hospital Z confirmed (current_target == "PARKING")
    #           |
    #   SEARCH_L  -- L detected in >= l_marker_confirm_scans consecutive scans
    #           |
    #   TURN_LEFT -- turn-complete via LiDAR bearing-sweep tracking (no IMU):
    #                monitor the L-marker's bearing in the robot frame; once
    #                it has swept l_marker_bearing_shift_deg (or gone out of
    #                the search cone for l_marker_lost_scans_ok scans, which
    #                also implies "swept past"), the turn is done.
    #           |
    #   ENTRY -- drive straight a short fixed duration into the lot
    #           |
    #   SEARCH_CONES -- cluster LiDAR returns into cone candidates, require
    #                    a stable count over cone_confirm_scans consecutive
    #                    scans before trusting it (same debounce principle
    #                    used for the sign board and the L-marker)
    #           |
    #   ALIGN -- rotate to face the centroid of the detected cone clusters
    #           |
    #   MOVE / STOPPED_OBSTACLE -- creep forward, watching front clearance;
    #                               stop and wait if something's too close,
    #                               resume once clear
    #           |
    #   PARKED -- stop, send "PARKED" to the server
    # ==================================================================

    def _handle_parking(self, message, angle_min, angle_inc):
        self.search_state = 'TRACKING'

        if self.parking_phase == 'NONE':
            self.parking_phase = 'ENTRY'
            self.parking_entry_start_time = self.get_clock().now()
            self.get_logger().info('PARKING: Starting entry into parking area.')
            return

        if self.parking_phase == 'ENTRY':
            elapsed = self._elapsed_since(self.parking_entry_start_time)
            self.target_speed = self.parking_entry_speed
            self.target_turn = 0.0
            if elapsed >= self.parking_entry_duration_sec:
                self.parking_phase = 'DRIVE_ALONG'
                self.building_end_scan_count = 0
                self.get_logger().info('PARKING: Entry complete – wall-following.')
            return

        if self.parking_phase == 'DRIVE_ALONG':
            if np.isfinite(self.left_clearance):
                error = self.wall_follow_desired_dist - self.left_clearance
                self.target_turn = self.wall_follow_kp * error
                self.target_turn = max(min(self.target_turn, 1.0), -1.0)
            else:
                self.target_turn = 0.0
            self.target_speed = self.parking_entry_speed * 0.7

            if np.isfinite(self.left_clearance) and self.left_clearance > self.building_end_clearance_thresh:
                self.building_end_scan_count += 1
            else:
                self.building_end_scan_count = 0

            if self.building_end_scan_count >= self.building_end_confirm_scans:
                self.parking_phase = 'TURN_LEFT'
                self.parking_turn_start_time = self.get_clock().now()
                self.get_logger().info('PARKING: Building end detected – turning left.')
            return

        if self.parking_phase == 'TURN_LEFT':
            elapsed = self._elapsed_since(self.parking_turn_start_time)
            turn_duration = self.parking_turn_angle_deg / self.deg_per_sec
            self.target_speed = self.parking_turn_speed
            self.target_turn = self.parking_turn_rate

            if elapsed >= turn_duration:
                self.parking_phase = 'FINAL_DRIVE'
                self.final_drive_start_time = self.get_clock().now()
                self.get_logger().info('PARKING: Turn complete – driving forward.')
            return

        if self.parking_phase == 'FINAL_DRIVE':
            elapsed = self._elapsed_since(self.final_drive_start_time)
            self.target_speed = self.parking_entry_speed
            self.target_turn = 0.0
            if elapsed >= self.parking_entry_duration_sec:
                self.parking_phase = 'PARKED'
                self.target_speed = 0.0
                self.target_turn = 0.0
                self.get_logger().info('PARKING: Stopping – sending PARKED.')
                self.send_server_update("PARKED")
            return

        if self.parking_phase == 'PARKED':
            self.target_speed = 0.0
            self.target_turn = 0.0
            return
        
    def _begin_parking_entry(self):
        self.parking_phase = 'ENTRY'
        self.parking_entry_start_time = self.get_clock().now()
        self.get_logger().info('PARKING: left turn complete -- entering parking lot.')

    def _detect_l_marker(self, message, angle_min, angle_inc,
                          search_angle_min_deg=None, search_angle_max_deg=None):
        """Geometric inverted-L detector: fits two lines to LiDAR points in
        the search cone and checks whether they meet at roughly a 90-degree
        corner. Returns bearing (angle in the robot frame) to the corner,
        used both to confirm detection and to track the turn's progress.

        search_angle_min/max_deg default to the narrow SEARCH_L confirm
        window if not given -- pass the wide TURN_LEFT tracking window
        explicitly while a turn is in progress (see l_marker_track_angle_*),
        otherwise the marker falls outside the window from normal rotation
        alone, long before it has actually swept the intended angle."""
        if search_angle_min_deg is None:
            search_angle_min_deg = self.l_marker_search_angle_min_deg
        if search_angle_max_deg is None:
            search_angle_max_deg = self.l_marker_search_angle_max_deg

        points = []
        for i, r in enumerate(message.ranges):
            if not np.isfinite(r) or r < message.range_min or r > message.range_max:
                continue
            if r > self.l_marker_max_range:
                continue
            angle_rad = angle_min + i * angle_inc
            angle_deg = math.degrees(angle_rad)
            if not (search_angle_min_deg <= angle_deg <= search_angle_max_deg):
                continue
            x = r * math.cos(angle_rad)
            y = r * math.sin(angle_rad)
            points.append((x, y, angle_deg))

        if len(points) < self.l_marker_min_points_per_segment * 2:
            return {'detected': False}

        points.sort(key=lambda p: p[2])
        mid = len(points) // 2
        seg_a = [(p[0], p[1]) for p in points[:mid]]
        seg_b = [(p[0], p[1]) for p in points[mid:]]

        if len(seg_a) < self.l_marker_min_points_per_segment or len(seg_b) < self.l_marker_min_points_per_segment:
            return {'detected': False}

        heading_a, resid_a, centroid_a = self._fit_line(seg_a)
        heading_b, resid_b, centroid_b = self._fit_line(seg_b)

        if resid_a > self.l_marker_fit_residual_max or resid_b > self.l_marker_fit_residual_max:
            return {'detected': False}

        angle_diff = math.degrees(abs(heading_a - heading_b))
        angle_diff = min(angle_diff, 180.0 - angle_diff)
        if abs(angle_diff - 90.0) > self.l_marker_corner_tolerance_deg:
            return {'detected': False}

        dist_a = math.hypot(*centroid_a)
        dist_b = math.hypot(*centroid_b)
        corner_x, corner_y = (centroid_a if dist_a < dist_b else centroid_b)
        bearing = math.atan2(corner_y, corner_x)

        return {
            'detected': True,
            'corner_x': float(corner_x),
            'corner_y': float(corner_y),
            'bearing_rad': bearing,
        }

    @staticmethod
    def _fit_line(points_xy):
        """Total-least-squares line fit via SVD (robust to near-vertical
        lines, unlike a simple y=mx+b polyfit). Returns (heading_rad,
        mean_residual, centroid) -- lower residual means a cleaner/flatter
        wall-like fit."""
        pts = np.array(points_xy)
        centroid = pts.mean(axis=0)
        centered = pts - centroid
        _, _, vh = np.linalg.svd(centered)
        direction = vh[0]
        heading = math.atan2(direction[1], direction[0])
        normal = np.array([-direction[1], direction[0]])
        residuals = np.abs(centered @ normal)
        return heading, float(np.mean(residuals)), centroid

    def _cluster_cones(self, message, angle_min, angle_inc):
        """Groups LiDAR returns into obstacle blobs by range-continuity.
        Cones are small and isolated so this simple approach works cleanly
        without needing camera confirmation (camera is optional per the
        sensor table -- this works LiDAR-only)."""
        points = []
        for i, r in enumerate(message.ranges):
            if not np.isfinite(r) or r < message.range_min or r > message.range_max:
                continue
            if r > self.cone_search_max_range:
                continue
            angle_rad = angle_min + i * angle_inc
            x = r * math.cos(angle_rad)
            y = r * math.sin(angle_rad)
            points.append((x, y, math.degrees(angle_rad)))

        if not points:
            return []

        points.sort(key=lambda p: p[2])
        clusters = []
        current = [points[0]]
        for p in points[1:]:
            prev_range = math.hypot(current[-1][0], current[-1][1])
            this_range = math.hypot(p[0], p[1])
            if abs(this_range - prev_range) <= self.cone_cluster_gap_m:
                current.append(p)
            else:
                clusters.append(current)
                current = [p]
        clusters.append(current)

        centers = []
        for c in clusters:
            cx = sum(p[0] for p in c) / len(c)
            cy = sum(p[1] for p in c) / len(c)
            centers.append((cx, cy))
        return centers

    def _min_front_distance(self, message, angle_min, angle_inc, half_angle_deg=20.0):
        half_angle_rad = math.radians(half_angle_deg)
        dists = []
        for i, r in enumerate(message.ranges):
            if not np.isfinite(r) or r < message.range_min or r > message.range_max:
                continue
            angle_rad = angle_min + i * angle_inc
            if abs(angle_rad) <= half_angle_rad:
                dists.append(r)
        return min(dists) if dists else float('inf')

    def costmap_callback(self, msg):
        pass
    


def main(args=None):
    rclpy.init(args=args)
    node = LineFollowerMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
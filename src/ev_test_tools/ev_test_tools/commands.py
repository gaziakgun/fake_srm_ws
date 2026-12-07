"""SIM ONLY. The commands of /home/gazi/ev_classifier_work/MANUAL_RUN.md, verbatim.

check_against_doc() verifies at panel start that every command below still appears
verbatim in MANUAL_RUN.md (a mismatch is shown in the panel log)."""
import os
import re

DOC = '/home/gazi/ev_classifier_work/MANUAL_RUN.md'
WORK = '/home/gazi/ev_classifier_work'
YIELD_REPO = '/home/gazi/v2x_emergency_ws/src/cuip_v2x_emergency_yield'
SIM_PROFILE = 'sim_ev_classifier.yaml'

SOURCE_LINES = [
    'source /opt/ros/humble/setup.bash',
    'source /home/gazi/cuip_aai_ws/install/setup.bash',
    'source /home/gazi/v2x_emergency_ws/install/setup.bash',
    'source /home/gazi/fake_srm_ws/install/setup.bash',
    'export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
    'unset CYCLONEDDS_URI',
]
ADAPI_OVERLAY = 'source /home/gazi/adapi_v2x_ws/install/setup.bash'   # optional, T1 only, after line 2

T1 = 'ros2 launch autoware_launch planning_simulator.launch.xml map_path:=/home/gazi/cuip_autoware_map/edney_fhwa vehicle_model:=pacifica_vehicle sensor_model:=pacifica_sensor_kit rviz_config:=/home/gazi/ev_classifier_work/rviz/v2x_verify.rviz'
T2 = 'source /home/gazi/ev_pullover_ws/install/setup.bash && ros2 launch cuip_v2x_emergency_yield emergency_yield.launch.py params_file:=/home/gazi/ev_pullover_ws/install/cuip_v2x_emergency_yield/share/cuip_v2x_emergency_yield/config/sim_ev_classifier.yaml execute_actions:=true'
T3 = 'ros2 launch fake_srm_generator fake_srm.launch.py ambulance_path_source:=lanelet'

RESET_LATERAL = 'ros2 topic pub --once /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset tier4_planning_msgs/msg/LateralOffset "{stamp: now, lateral_offset: 0.0}"'

STOP = 'ros2 service call /api/operation_mode/change_to_stop autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}"'
INIT = 'ros2 service call /api/localization/initialize autoware_adapi_v1_msgs/srv/InitializeLocalization "{pose: [{header: {frame_id: map}, pose: {pose: {position: {x: 4.560, y: -10.276, z: -1.983}, orientation: {x: 0.0, y: 0.0, z: 0.977976, w: 0.208715}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]}}]}"'
CLEAR = 'ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute "{}"'
ROUTE = 'ros2 service call /api/routing/set_route_points autoware_adapi_v1_msgs/srv/SetRoutePoints "{header: {frame_id: map}, option: {allow_goal_modification: false}, goal: {position: {x: -777.002, y: 335.877, z: -18.458}, orientation: {x: 0.0, y: 0.0, z: 0.977723, w: 0.209899}}, waypoints: []}"'
ENGAGE = 'ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}"'
CONFIRM_LOOP = 'until ros2 service call /v2x/emergency_yield/confirm_resume std_srvs/srv/Trigger | grep -q "success=True"; do sleep 1; done; echo RESUME_CONFIRMED'
CONFIRM = 'ros2 service call /v2x/emergency_yield/confirm_resume std_srvs/srv/Trigger'
RELEASE = 'ros2 service call /emergency_yield/release_yield std_srvs/srv/Trigger'
RESET_STOP = 'ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear'
KILL9 = "pkill -9 -f 'lib/cuip_v2x_emergency_yield/emergency_yield '"
RESTART_NODE = "pkill -INT -f 'lib/cuip_v2x_emergency_yield/emergency_yield '"
DAEMON_STOP = 'ros2 daemon stop'
LEFTOVERS = 'ps -eo pid,args | grep -E "[c]omponent_container|[r]viz2|[f]ake_srm|[e]mergency_yield|[y]ield_supervisor|[p]lanning_simulator"'
BACK_TO_BRANCH = 'git -C /home/gazi/v2x_emergency_ws/src/cuip_v2x_emergency_yield checkout feature/ev-classifier'


def waitdist(m):
    return f'python3 /home/gazi/ev_classifier_work/waitdist.py {m}'


_G = 'ros2 action send_goal --feedback /simulate_emergency_approach fake_srm_interfaces/action/SimulateEmergencyApproach '
GOAL_A = _G + '"{scenario: behind, initial_gap_m: 375.0, ambulance_speed_mps: 15.0, publish_rate_hz: 10.0, max_duration_s: 120.0, pass_distance_m: 400.0, lateral_offset_m: 0.0, output_format: both}"'
GOAL_B = _G + '"{scenario: ahead, initial_gap_m: 300.0, ambulance_speed_mps: 5.0, publish_rate_hz: 10.0, max_duration_s: 60.0, pass_distance_m: 0.0, lateral_offset_m: 0.0, output_format: both}"'
GOAL_C = _G + '"{scenario: parked, initial_gap_m: 446.0, ambulance_speed_mps: 8.0, publish_rate_hz: 10.0, max_duration_s: 120.0, pass_distance_m: 60.0, lateral_offset_m: -0.9, output_format: both, bsm_accuracy_m: 0.3, response_type: emergency, restart_after_s: 70.0}"'
GOAL_D1 = _G + '"{scenario: oncoming, initial_gap_m: 598.0, ambulance_speed_mps: 15.0, publish_rate_hz: 10.0, max_duration_s: 70.0, pass_distance_m: 200.0, lateral_offset_m: 6.0, output_format: both}"'
GOAL_D2 = _G + '"{scenario: oncoming, initial_gap_m: 600.0, ambulance_speed_mps: 12.0, publish_rate_hz: 10.0, max_duration_s: 90.0, pass_distance_m: 200.0, lateral_offset_m: 0.0, output_format: both}"'
GOAL_E = _G + '"{scenario: path, path_lanelets: \'2009491,2009488\', conflict_eta_s: 22.0, ambulance_speed_mps: 10.0, initial_gap_m: 1.0, publish_rate_hz: 10.0, max_duration_s: 75.0, pass_distance_m: 200.0, output_format: both}"'
GOAL_F1 = _G + '"{scenario: parked, initial_gap_m: 585.0, ambulance_speed_mps: 8.0, publish_rate_hz: 10.0, max_duration_s: 150.0, pass_distance_m: 60.0, lateral_offset_m: -3.2, output_format: both, bsm_accuracy_m: 0.3, response_type: stationary, siren_off: true}"'
GOAL_F2 = _G + '"{scenario: parked, initial_gap_m: 365.0, ambulance_speed_mps: 8.0, publish_rate_hz: 10.0, max_duration_s: 150.0, pass_distance_m: 60.0, lateral_offset_m: -2.4, output_format: both, bsm_accuracy_m: 0.3, response_type: stationary, siren_off: true}"'
GOAL_P1 = _G + '"{scenario: behind, initial_gap_m: 750.0, ambulance_speed_mps: 10.0, publish_rate_hz: 10.0, max_duration_s: 150.0, pass_distance_m: 200.0, lateral_offset_m: 0.0, output_format: both}"'
GOAL_P2 = _G + '"{scenario: behind, initial_gap_m: 250.0, ambulance_speed_mps: 15.0, publish_rate_hz: 10.0, max_duration_s: 150.0, pass_distance_m: 200.0, lateral_offset_m: 0.0, output_format: both}"'
GOAL_P3 = _G + '"{scenario: behind, initial_gap_m: 750.0, ambulance_speed_mps: 10.0, publish_rate_hz: 10.0, max_duration_s: 120.0, pass_distance_m: 200.0, lateral_offset_m: 0.0, output_format: srm}"'
GOAL_P4 = _G + '"{scenario: behind, initial_gap_m: 750.0, ambulance_speed_mps: 10.0, publish_rate_hz: 10.0, max_duration_s: 150.0, pass_distance_m: 200.0, lateral_offset_m: 0.0, output_format: both}"'
CANCEL_GOAL = 'ros2 service call /simulate_emergency_approach/_action/cancel_goal action_msgs/srv/CancelGoal "{}"'
EGO_SPEED = 'python3 /home/gazi/ev_classifier_work/ego_speed.py'
EGO_SPEED_SET_5 = EGO_SPEED + ' set 5.0'
EGO_SPEED_SET_11 = EGO_SPEED + ' set 11.0'
EGO_SPEED_CLEAR = EGO_SPEED + ' clear'


def lateral_of(goal):
    m = re.search(r'lateral_offset_m: (-?[\d.]+)', goal)
    return float(m.group(1)) if m else 0.0


# key: (button label, doc section letter, waitdist m or None, goal, confirm loop, kill -9 during approach)
SCENARIOS = {
    'a': ('a) Behind 15 m/s', 'a', 80, GOAL_A, True, False),
    'b': ('b) Ahead, follow', 'b', 40, GOAL_B, False, False),
    'c': ('c) Red-light queue stop', 'c', None, GOAL_C, False, False),
    'd1': ('d) Oncoming', 'd', 80, GOAL_D1, True, False),
    'd2': ('d) Wrong way', 'd', 80, GOAL_D2, True, False),
    'e': ('e) Crossing 2929', 'e', 560, GOAL_E, False, False),
    'f1': ('f) Move Over: curb (passable)', 'f', None, GOAL_F1, False, False),
    'f2': ('f) Move Over: partly blocking', 'f', None, GOAL_F2, False, False),
    'g': ('g) Watchdog kill -9 in (a)', 'g', 80, GOAL_A, False, True),
    'p1': ('p1) Pull-over: behind 10 m/s, shoulder ahead', 'p1', 270, GOAL_P1, False, False),
    'p2': ('p2) Pull-over: behind 15 m/s, in-lane fallback', 'p2', 80, GOAL_P2, False, False),
    'p3': ('p3) Pull-over: source cancel on shoulder', 'p3', 270, GOAL_P3, False, False),
    'p4': ('p4) Watchdog kill -9 during pull-over', 'p4', 270, GOAL_P4, False, True),
}


def doc_text():
    try:
        with open(DOC) as f:
            return f.read()
    except OSError:
        return ''


def doc_section(letter):
    """The '### <letter>)' section of MANUAL_RUN.md (expected sequence and fail criteria)."""
    text = doc_text()
    m = re.search(r'^### ' + re.escape(letter) + r'\).*?(?=^### |^## |\Z)', text, re.S | re.M)
    return m.group(0).strip() if m else f'(section {letter}) not found in {DOC})'


def check_against_doc():
    text = doc_text()
    if not text:
        return [f'{DOC} not readable']
    cmds = [T1, T2, T3, STOP, RESET_LATERAL, INIT, CLEAR, ROUTE, ENGAGE, CONFIRM_LOOP, CONFIRM, RELEASE, RESET_STOP,
            KILL9, RESTART_NODE, DAEMON_STOP, LEFTOVERS, BACK_TO_BRANCH, ADAPI_OVERLAY,
            EGO_SPEED_SET_5, EGO_SPEED_SET_11, EGO_SPEED_CLEAR, CANCEL_GOAL] + SOURCE_LINES
    cmds += [s[3] for s in SCENARIOS.values()]
    cmds += [waitdist(s[2]) for s in SCENARIOS.values() if s[2]]
    return [c for c in cmds if c not in text] + ([] if os.path.exists(WORK + '/waitdist.py') else
                                                 [WORK + '/waitdist.py missing'])

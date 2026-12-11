# robot_pi/navigation/locomotion_placeholders.py
"""Locomotion, walking, and posing controller for the Quadruped Robot.

Supports two switchable modes controlled by the `reduced_walking` boolean variable
(toggleable at runtime from the Mobile App):
1. `reduced_walking = True` (Default):
   - Uses the hardware-verified folded-leg CPG gait and posture transitions from
     `reduced_walking.py` and `wasd_reduced_walking.py` running in a non-blocking
     50 Hz background loop.
   - When the robot stops walking (`stop()` or `stand()` while moving), it smoothly
     transitions back to its reduced standing posture (`return_to_stand()`).
2. `reduced_walking = False`:
   - Uses the Full Standing Mode placeholder blocks (`[USER IMPLEMENTATION BLOCK]`).
"""

import logging
import math
import threading
import time
from typing import Dict, Optional

logger = logging.getLogger("robot.locomotion")

# =============================================================================
# MASTER MODE SWITCH (Toggleable via Mobile App Config Tab or DCP Tool)
# =============================================================================
reduced_walking: bool = True  # True = Reduced Walking (folded legs), False = Full Standing Mode (placeholders)

# =============================================================================
# REDUCED WALKING CONFIGURATION & CALIBRATED CONSTANTS
# (Exact hardware-tested settings from reduced_walking.py & wasd_reduced_walking.py)
# =============================================================================
strictly_thighs: bool = False          # False = Option B (8-servo sin/cos oval CPG gait), True = Option A (4-servo thigh wave)
gait_pattern: str = "crawl"            # "crawl" (4-beat 0 / 0.25 / 0.5 / 0.75) or "trot" (diagonal pairs 0 / 0.5)
turn_style: str = "all_four_twist"     # "all_four_twist" / "cpg_trot" / "cpg_crawl"
turn_right_reverse_loop: bool = True   # True = Turn Right runs Turn Left's working 8-servo loop in reverse (1.0 - u)
knees_energized: bool = False          # False = lower leg motors stay unpowered, True = hold KNEE_HOLD_ANGLES
step_mode: bool = False                # False = continuous walking until stop/stand is called (like wasd_reduced_walking.py)

# Servo Channel Indexes (PCA9685)
FL_MOTOR_1 = 2   # front left shoulder
FL_MOTOR_2 = 3   # front left upper leg (thigh)
FL_MOTOR_3 = 4   # front left lower leg (knee)

FR_MOTOR_1 = 5   # front right shoulder
FR_MOTOR_2 = 6   # front right upper leg (thigh)
FR_MOTOR_3 = 7   # front right lower leg (knee)

BL_MOTOR_1 = 8   # back left shoulder
BL_MOTOR_2 = 9   # back left upper leg (thigh)
BL_MOTOR_3 = 10  # back left lower leg (knee)

BR_MOTOR_1 = 11  # back right shoulder
BR_MOTOR_2 = 12  # back right upper leg (thigh)
BR_MOTOR_3 = 13  # back right lower leg (knee)

SHOULDERS = [FL_MOTOR_1, FR_MOTOR_1, BL_MOTOR_1, BR_MOTOR_1]
THIGHS = [FL_MOTOR_2, FR_MOTOR_2, BL_MOTOR_2, BR_MOTOR_2]
KNEES = [FL_MOTOR_3, FR_MOTOR_3, BL_MOTOR_3, BR_MOTOR_3]

THIGH_TO_SHOULDER = {
    FL_MOTOR_2: FL_MOTOR_1,
    FR_MOTOR_2: FR_MOTOR_1,
    BL_MOTOR_2: BL_MOTOR_1,
    BR_MOTOR_2: BR_MOTOR_1,
}

THIGH_NAMES = {FL_MOTOR_2: "front left", FR_MOTOR_2: "front right", BL_MOTOR_2: "back left", BR_MOTOR_2: "back right"}
SHOULDER_NAMES = {FL_MOTOR_1: "front left", FR_MOTOR_1: "front right", BL_MOTOR_1: "back left", BR_MOTOR_1: "back right"}
THIGH_SIDE = {FL_MOTOR_2: "left", FR_MOTOR_2: "right", BL_MOTOR_2: "left", BR_MOTOR_2: "right"}

# Reduced mode calibrated standing & safety limit angles
REDUCED_SHOULDER_ANGLES = {FL_MOTOR_1: 110, FR_MOTOR_1: 110, BL_MOTOR_1: 130, BR_MOTOR_1: 80}
REDUCED_THIGH_STAND = {FL_MOTOR_2: 78, FR_MOTOR_2: 100, BL_MOTOR_2: 87, BR_MOTOR_2: 89}
THIGH_MIN = {FL_MOTOR_2: 0, FR_MOTOR_2: 0, BL_MOTOR_2: 50, BR_MOTOR_2: 0}
THIGH_MAX = {FL_MOTOR_2: 150, FR_MOTOR_2: 180, BL_MOTOR_2: 180, BR_MOTOR_2: 180}
SHOULDER_MIN = {FL_MOTOR_1: 60, FR_MOTOR_1: 60, BL_MOTOR_1: 80, BR_MOTOR_1: 40}
SHOULDER_MAX = {FL_MOTOR_1: 160, FR_MOTOR_1: 160, BL_MOTOR_1: 170, BR_MOTOR_1: 140}
KNEE_COLLAPSED = {FL_MOTOR_3: 180, FR_MOTOR_3: 0, BL_MOTOR_3: 180, BR_MOTOR_3: 0}
KNEE_HOLD_ANGLES = {FL_MOTOR_3: 175, FR_MOTOR_3: 5, BL_MOTOR_3: 175, BR_MOTOR_3: 5}

# Rest pose angles
REST_SHOULDER_ANGLES = {FL_MOTOR_1: 110, FR_MOTOR_1: 110, BL_MOTOR_1: 130, BR_MOTOR_1: 110}
REST_THIGH_ANGLES = {FL_MOTOR_2: 180, FR_MOTOR_2: 0, BL_MOTOR_2: 180, BR_MOTOR_2: 0}

# Direction signs
THIGH_FORWARD_SIGN = {FL_MOTOR_2: -1, FR_MOTOR_2: 1, BL_MOTOR_2: -1, BR_MOTOR_2: 1}
SHOULDER_LIFT_SIGN = {FL_MOTOR_1: -1, FR_MOTOR_1: 1, BL_MOTOR_1: -1, BR_MOTOR_1: 1}

# Forward / Backward gait parameters
swing_amplitude: float = 16.0
swing_bias: float = 12.0
steer_trim: float = 1.5
step_time: float = 2.2
power_stroke_fraction: float = 0.75
walk_step_count: int = 4
wave_time_sign: int = -1

# Turn Left parameters
turn_left_amplitude: float = 14.0
turn_left_bias: float = 0.0
turn_left_balance: float = 2.0
turn_shoulder_lift: float = 14.0

# Turn Right parameters (reverse loop of Turn Left)
turn_right_fwd_bias: float = -8.0
turn_right_left_amp: float = 10.0
turn_right_right_amp: float = 18.0

# Option B shoulder clearance for straight walking
shoulder_lift_angle: float = 10.0

# Phase offset tables
CRAWL_PHASE = {FL_MOTOR_2: 0.0, BR_MOTOR_2: 0.25, FR_MOTOR_2: 0.5, BL_MOTOR_2: 0.75}
TROT_PHASE = {FL_MOTOR_2: 0.0, BR_MOTOR_2: 0.0, FR_MOTOR_2: 0.5, BL_MOTOR_2: 0.5}
TURN_CRAWL_PHASE = {FL_MOTOR_2: 0.0, FR_MOTOR_2: 0.0, BR_MOTOR_2: 0.75, BL_MOTOR_2: 0.75}

# Movement timing (50 Hz loop)
loop_dt: float = 0.02
shoulder_move_time: float = 1.0
stand_move_time: float = 2.5
rest_move_time: float = 2.5
return_move_time: float = 1.2

# Runtime State
current_angles: Dict[int, float] = {}
for _idx, _ang in REST_SHOULDER_ANGLES.items():
    current_angles[_idx] = float(_ang)
for _idx, _ang in REST_THIGH_ANGLES.items():
    current_angles[_idx] = float(_ang)
for _idx, _ang in KNEE_COLLAPSED.items():
    current_angles[_idx] = float(_ang)

robot_standing: bool = False
servos_used: bool = False
servo_ranges_initialized: bool = False

# Background 50 Hz worker state (matches wasd_reduced_walking.py continuous control loop)
_worker_thread: Optional[threading.Thread] = None
_worker_lock = threading.Lock()
_worker_running: bool = False
_active_motion: Optional[str] = None      # None, "forward", "backward", "left", "right"
_motion_start_time: float = 0.0
_motion_max_duration: Optional[float] = None
_pending_command: Optional[str] = None    # "stand", "return_to_stand", "sit", "start_motion:<dir>"
_abort_smooth_move: bool = False


# =============================================================================
# HARDWARE DRIVER & 3D SIMULATOR MIRRORING HELPERS
# =============================================================================

def _get_servo_driver():
    try:
        from drivers import servo_driver_imp
        return servo_driver_imp
    except Exception:
        return None


def _get_rgb_driver():
    try:
        from drivers import rgb_led_imp
        return rgb_led_imp
    except Exception:
        return None


def _sync_sim_angle(index: int, angle: Optional[float]):
    """Mirrors live leg servo angles to RobotController so the Mobile App 3D wireframe updates in real time."""
    try:
        import robot_conf_fn
        ctrl = robot_conf_fn.get_robot_controller()
        if ctrl is not None:
            if angle is None:
                ctrl.servo_angles[index] = None
            else:
                ctrl.servo_angles[index] = float(angle)
                ctrl.current_servo_angles[str(index)] = round(float(angle), 1)
    except Exception:
        pass


def clamp_value(value: float, min_val: float, max_val: float) -> float:
    return max(min_val, min(max_val, value))


def smooth(t: float) -> float:
    return 0.5 - 0.5 * math.cos(math.pi * t)


def get_leg_phases() -> Dict[int, float]:
    if gait_pattern == "trot":
        return TROT_PHASE
    return CRAWL_PHASE


def write_servo(index: int, angle: float):
    angle = clamp_value(float(angle), 0.0, 180.0)
    current_angles[index] = angle
    _sync_sim_angle(index, angle)
    drv = _get_servo_driver()
    if drv is None or getattr(drv, "kit", None) is None:
        return
    try:
        drv.kit.servo[index].angle = angle
    except Exception as e:
        logger.debug("Could not set servo %d: %s", index, e)


def release_servo(index: int):
    _sync_sim_angle(index, None)
    drv = _get_servo_driver()
    if drv is None or getattr(drv, "kit", None) is None:
        return
    try:
        drv.kit.servo[index].angle = None
    except Exception as e:
        logger.debug("Could not release servo %d: %s", index, e)


def move_servos_smooth(targets: Dict[int, float], duration: float):
    if duration <= 0:
        for index, target in targets.items():
            write_servo(index, target)
        return
    starts = {index: current_angles.get(index, float(target)) for index, target in targets.items()}
    start_time = time.time()
    while not _abort_smooth_move:
        t = min(1.0, (time.time() - start_time) / duration)
        eased = smooth(t)
        for index, target in targets.items():
            write_servo(index, starts[index] + (target - starts[index]) * eased)
        if t >= 1.0:
            break
        time.sleep(loop_dt)


def init_servo_ranges():
    global servo_ranges_initialized
    if servo_ranges_initialized:
        return
    drv = _get_servo_driver()
    if drv is None or getattr(drv, "kit", None) is None:
        return
    print("[REDUCED WALKING] Initialising servo ranges...")
    used = SHOULDERS + THIGHS + (KNEES if knees_energized else [])
    for index in used:
        try:
            drv.set_servo_range(index, 180)
        except Exception:
            pass
        time.sleep(0.03)
    servo_ranges_initialized = True
    print("[REDUCED WALKING] Servo ranges set.")


def prepare_knees():
    if knees_energized:
        print("[REDUCED WALKING] Holding lower leg motors at KNEE_HOLD_ANGLES (5 deg short of stops)...")
        for index in KNEES:
            write_servo(index, KNEE_HOLD_ANGLES[index])
    else:
        print("[REDUCED WALKING] Releasing lower leg motors (unpowered in reduced mode)...")
        for index in KNEES:
            release_servo(index)


def stand_up_reduced():
    global robot_standing, servos_used
    print("[REDUCED WALKING] Running stand up in reduced mode...")
    servos_used = True
    init_servo_ranges()
    prepare_knees()

    move_servos_smooth(REDUCED_SHOULDER_ANGLES, shoulder_move_time)
    if _abort_smooth_move:
        return
    time.sleep(0.5)

    # Front thighs first
    move_servos_smooth(
        {FL_MOTOR_2: REDUCED_THIGH_STAND[FL_MOTOR_2], FR_MOTOR_2: REDUCED_THIGH_STAND[FR_MOTOR_2]},
        stand_move_time,
    )
    if _abort_smooth_move:
        return
    time.sleep(0.5)

    # Back thighs
    move_servos_smooth(
        {BL_MOTOR_2: REDUCED_THIGH_STAND[BL_MOTOR_2], BR_MOTOR_2: REDUCED_THIGH_STAND[BR_MOTOR_2]},
        stand_move_time,
    )

    robot_standing = True
    print("[REDUCED WALKING] Finished standing up in reduced mode.")


def return_to_stand():
    """Smoothly returns all 4 thighs and 4 shoulders to the reduced standing angles."""
    global robot_standing
    print("[REDUCED WALKING] Returning to reduced standing posture...")
    targets: Dict[int, float] = {}
    for index, angle in REDUCED_THIGH_STAND.items():
        targets[index] = float(angle)
    for index, angle in REDUCED_SHOULDER_ANGLES.items():
        targets[index] = float(angle)
    move_servos_smooth(targets, return_move_time)
    robot_standing = True
    print("[REDUCED WALKING] Holding reduced standing posture.")


def rest_down():
    """Smoothly folds the legs from reduced standing posture back to the rest pose."""
    global robot_standing
    print("[REDUCED WALKING] Running rest down...")

    move_servos_smooth(REDUCED_SHOULDER_ANGLES, 0.5)
    if _abort_smooth_move:
        return

    # Back thighs first
    move_servos_smooth(
        {BL_MOTOR_2: REST_THIGH_ANGLES[BL_MOTOR_2], BR_MOTOR_2: REST_THIGH_ANGLES[BR_MOTOR_2]},
        rest_move_time,
    )
    if _abort_smooth_move:
        return
    time.sleep(0.5)

    # Front thighs
    move_servos_smooth(
        {FL_MOTOR_2: REST_THIGH_ANGLES[FL_MOTOR_2], FR_MOTOR_2: REST_THIGH_ANGLES[FR_MOTOR_2]},
        rest_move_time,
    )
    if _abort_smooth_move:
        return
    time.sleep(0.5)

    move_servos_smooth(REST_SHOULDER_ANGLES, shoulder_move_time)
    robot_standing = False
    print("[REDUCED WALKING] Finished resting.")


def gait_wave_and_lift(phase: float):
    phase = phase % 1.0
    if phase < power_stroke_fraction:
        t = phase / power_stroke_fraction
        return (1.0 - 2.0 * smooth(t), 0.0)
    return_t = (phase - power_stroke_fraction) / (1.0 - power_stroke_fraction)
    return (-1.0 + 2.0 * smooth(return_t), math.sin(math.pi * return_t))


def update_gait_step(elapsed: float, left_direction: int, right_direction: int, ramp: float = 1.0):
    """Computes and writes one 50 Hz frame of the reduced walking / turning gait."""
    is_turning = (left_direction != right_direction)

    # 1. IN-PLACE TURNING MODE USING ALL 4 LEGS
    if is_turning:
        turning_left = (left_direction == -1 and right_direction == 1)

        if turn_style == "all_four_twist":
            raw_u = (elapsed / step_time) % 1.0

            if turning_left:
                # TURN LEFT ('a'): 100% identical to hardware-verified Turn Left
                u = raw_u
                for index in THIGHS:
                    direction = -1 if THIGH_SIDE[index] == "left" else 1
                    is_diag_a = index in (FL_MOTOR_2, BR_MOTOR_2)
                    leg_turn_amp = max(2.0, turn_left_amplitude + direction * turn_left_balance)

                    if u < 0.50:
                        t = u / 0.50
                        wave = -1.0 + 2.0 * smooth(t)
                        sh_factor = -0.6 if direction == 1 else -0.3
                    elif u < 0.75:
                        t = (u - 0.50) / 0.25
                        if is_diag_a:
                            wave = 1.0 - 2.0 * smooth(t)
                            sh_factor = math.sin(math.pi * t)
                        else:
                            wave = 1.0
                            sh_factor = -0.8 * math.sin(math.pi * t)
                    else:
                        t = (u - 0.75) / 0.25
                        if not is_diag_a:
                            wave = 1.0 - 2.0 * smooth(t)
                            sh_factor = math.sin(math.pi * t)
                        else:
                            wave = -1.0
                            sh_factor = -0.8 * math.sin(math.pi * t)

                    signed_bias = direction * turn_left_bias
                    thigh_offset = (signed_bias - direction * leg_turn_amp * wave) * ramp
                    thigh_angle = REDUCED_THIGH_STAND[index] + THIGH_FORWARD_SIGN[index] * thigh_offset
                    write_servo(index, clamp_value(thigh_angle, THIGH_MIN[index], THIGH_MAX[index]))

                    if not strictly_thighs:
                        shoulder_index = THIGH_TO_SHOULDER[index]
                        shoulder_offset = SHOULDER_LIFT_SIGN[shoulder_index] * turn_shoulder_lift * sh_factor * ramp
                        shoulder_angle = REDUCED_SHOULDER_ANGLES[shoulder_index] + shoulder_offset
                        write_servo(
                            shoulder_index,
                            clamp_value(shoulder_angle, SHOULDER_MIN[shoulder_index], SHOULDER_MAX[shoulder_index]),
                        )
                return

            else:
                # TURN RIGHT ('d')
                if turn_right_reverse_loop:
                    u = (1.0 - raw_u) % 1.0
                    for index in THIGHS:
                        direction = -1 if THIGH_SIDE[index] == "left" else 1
                        is_diag_a = index in (FL_MOTOR_2, BR_MOTOR_2)
                        leg_turn_amp = turn_right_left_amp if THIGH_SIDE[index] == "left" else turn_right_right_amp

                        if u < 0.50:
                            t = u / 0.50
                            wave = -1.0 + 2.0 * smooth(t)
                            sh_factor = -0.7 if THIGH_SIDE[index] == "right" else -0.2
                        elif u < 0.75:
                            t = (u - 0.50) / 0.25
                            if is_diag_a:
                                wave = 1.0 - 2.0 * smooth(t)
                                sh_factor = math.sin(math.pi * t)
                            else:
                                wave = 1.0
                                sh_factor = -0.8 * math.sin(math.pi * t)
                        else:
                            t = (u - 0.75) / 0.25
                            if not is_diag_a:
                                wave = 1.0 - 2.0 * smooth(t)
                                sh_factor = math.sin(math.pi * t)
                            else:
                                wave = -1.0
                                sh_factor = -0.8 * math.sin(math.pi * t)

                        thigh_offset = (turn_right_fwd_bias - direction * leg_turn_amp * wave) * ramp
                        thigh_angle = REDUCED_THIGH_STAND[index] + THIGH_FORWARD_SIGN[index] * thigh_offset
                        write_servo(index, clamp_value(thigh_angle, THIGH_MIN[index], THIGH_MAX[index]))

                        if not strictly_thighs:
                            shoulder_index = THIGH_TO_SHOULDER[index]
                            shoulder_offset = SHOULDER_LIFT_SIGN[shoulder_index] * turn_shoulder_lift * sh_factor * ramp
                            shoulder_angle = REDUCED_SHOULDER_ANGLES[shoulder_index] + shoulder_offset
                            write_servo(
                                shoulder_index,
                                clamp_value(shoulder_angle, SHOULDER_MIN[shoulder_index], SHOULDER_MAX[shoulder_index]),
                            )
                    return
                else:
                    u = raw_u
                    for index in THIGHS:
                        direction = left_direction if THIGH_SIDE[index] == "left" else right_direction
                        is_diag_b = index in (FR_MOTOR_2, BL_MOTOR_2)
                        leg_turn_amp = turn_right_left_amp if THIGH_SIDE[index] == "left" else turn_right_right_amp

                        if u < 0.50:
                            t = u / 0.50
                            wave = -1.0 + 2.0 * smooth(t)
                            sh_factor = -0.7 if THIGH_SIDE[index] == "right" else -0.2
                        elif u < 0.75:
                            t = (u - 0.50) / 0.25
                            if is_diag_b:
                                wave = 1.0 - 2.0 * smooth(t)
                                sh_factor = math.sin(math.pi * t)
                            else:
                                wave = 1.0
                                sh_factor = -0.8 * math.sin(math.pi * t)
                        else:
                            t = (u - 0.75) / 0.25
                            if not is_diag_b:
                                wave = 1.0 - 2.0 * smooth(t)
                                sh_factor = math.sin(math.pi * t)
                            else:
                                wave = -1.0
                                sh_factor = -0.8 * math.sin(math.pi * t)

                        thigh_offset = (turn_right_fwd_bias - direction * leg_turn_amp * wave) * ramp
                        thigh_angle = REDUCED_THIGH_STAND[index] + THIGH_FORWARD_SIGN[index] * thigh_offset
                        write_servo(index, clamp_value(thigh_angle, THIGH_MIN[index], THIGH_MAX[index]))

                        if not strictly_thighs:
                            shoulder_index = THIGH_TO_SHOULDER[index]
                            shoulder_offset = SHOULDER_LIFT_SIGN[shoulder_index] * turn_shoulder_lift * sh_factor * ramp
                            shoulder_angle = REDUCED_SHOULDER_ANGLES[shoulder_index] + shoulder_offset
                            write_servo(
                                shoulder_index,
                                clamp_value(shoulder_angle, SHOULDER_MIN[shoulder_index], SHOULDER_MAX[shoulder_index]),
                            )
                    return

        # CPG turning ("cpg_trot" or "cpg_crawl")
        turn_phases = TROT_PHASE if turn_style == "cpg_trot" else TURN_CRAWL_PHASE
        for index in THIGHS:
            direction = left_direction if THIGH_SIDE[index] == "left" else right_direction
            if turning_left:
                leg_turn_amp = max(2.0, turn_left_amplitude + direction * turn_left_balance)
                bias_val = direction * turn_left_bias
            else:
                leg_turn_amp = turn_right_left_amp if THIGH_SIDE[index] == "left" else turn_right_right_amp
                bias_val = turn_right_fwd_bias

            if strictly_thighs:
                phase = wave_time_sign * direction * (elapsed / step_time) + turn_phases[index]
                wave, _ = gait_wave_and_lift(phase)
                offset = (bias_val - leg_turn_amp * wave) * ramp
                thigh_angle = REDUCED_THIGH_STAND[index] + THIGH_FORWARD_SIGN[index] * offset
                write_servo(index, clamp_value(thigh_angle, THIGH_MIN[index], THIGH_MAX[index]))
            else:
                rad = ((wave_time_sign * elapsed / step_time) + turn_phases[index]) * 2.0 * math.pi
                thigh_offset = (bias_val - direction * leg_turn_amp * math.cos(rad)) * ramp
                thigh_angle = REDUCED_THIGH_STAND[index] + THIGH_FORWARD_SIGN[index] * thigh_offset
                write_servo(index, clamp_value(thigh_angle, THIGH_MIN[index], THIGH_MAX[index]))

                shoulder_index = THIGH_TO_SHOULDER[index]
                shoulder_offset = SHOULDER_LIFT_SIGN[shoulder_index] * turn_shoulder_lift * math.sin(rad) * ramp
                shoulder_angle = REDUCED_SHOULDER_ANGLES[shoulder_index] + shoulder_offset
                write_servo(
                    shoulder_index,
                    clamp_value(shoulder_angle, SHOULDER_MIN[shoulder_index], SHOULDER_MAX[shoulder_index]),
                )
        return

    # 2. FORWARD / BACKWARD WALKING MODE
    phases = get_leg_phases()
    for index in THIGHS:
        direction = left_direction if THIGH_SIDE[index] == "left" else right_direction
        side_trim = steer_trim if THIGH_SIDE[index] == "left" else -steer_trim
        leg_amp = max(2.0, swing_amplitude + side_trim)

        if strictly_thighs:
            phase = wave_time_sign * direction * (elapsed / step_time) + phases[index]
            wave, _ = gait_wave_and_lift(phase)
            offset = (swing_bias + leg_amp * wave) * ramp
            thigh_angle = REDUCED_THIGH_STAND[index] + THIGH_FORWARD_SIGN[index] * offset
            write_servo(index, clamp_value(thigh_angle, THIGH_MIN[index], THIGH_MAX[index]))
        else:
            rad = ((wave_time_sign * elapsed / step_time) + phases[index]) * 2.0 * math.pi
            thigh_offset = (swing_bias - direction * leg_amp * math.cos(rad)) * ramp
            thigh_angle = REDUCED_THIGH_STAND[index] + THIGH_FORWARD_SIGN[index] * thigh_offset
            write_servo(index, clamp_value(thigh_angle, THIGH_MIN[index], THIGH_MAX[index]))

            shoulder_index = THIGH_TO_SHOULDER[index]
            shoulder_offset = SHOULDER_LIFT_SIGN[shoulder_index] * shoulder_lift_angle * math.sin(rad) * ramp
            shoulder_angle = REDUCED_SHOULDER_ANGLES[shoulder_index] + shoulder_offset
            write_servo(
                shoulder_index,
                clamp_value(shoulder_angle, SHOULDER_MIN[shoulder_index], SHOULDER_MAX[shoulder_index]),
            )


# =============================================================================
# 50 Hz BACKGROUND LOCOMOTION ENGINE (Matches wasd_reduced_walking.py)
# =============================================================================

def _locomotion_worker_loop():
    """Runs the 50 Hz continuous reduced walking loop and posture transitions."""
    global _active_motion, _motion_start_time, _motion_max_duration, _pending_command, _abort_smooth_move

    while _worker_running:
        cmd = None
        with _worker_lock:
            if _pending_command is not None:
                cmd = _pending_command
                _pending_command = None
                _abort_smooth_move = False

        if cmd is not None:
            if cmd == "stand":
                if _active_motion is not None:
                    # Robot was walking -> stop walking and smoothly return to reduced standing mode!
                    _active_motion = None
                    return_to_stand()
                elif not robot_standing:
                    stand_up_reduced()
                else:
                    return_to_stand()

            elif cmd == "return_to_stand":
                was_moving = (_active_motion is not None)
                _active_motion = None
                if robot_standing or was_moving:
                    return_to_stand()

            elif cmd == "sit":
                if _active_motion is not None:
                    _active_motion = None
                    return_to_stand()
                if robot_standing:
                    rest_down()

            elif cmd.startswith("motion:"):
                new_motion = cmd.split(":", 1)[1]
                # Ensure robot is standing in reduced posture before starting gait cycles
                if not robot_standing:
                    stand_up_reduced()
                with _worker_lock:
                    superseded = (_pending_command is not None) or _abort_smooth_move
                if not superseded:
                    if _active_motion != new_motion:
                        _active_motion = new_motion
                        _motion_start_time = time.time()
                        print(f"[REDUCED WALKING] Moving: {_active_motion}")

        # Update servos at 50 Hz if a walking/turning motion is active
        if _active_motion is not None and reduced_walking:
            elapsed = time.time() - _motion_start_time
            if _motion_max_duration is not None and elapsed >= _motion_max_duration:
                # Finite cycle duration completed -> stop and return to standing mode!
                _active_motion = None
                _motion_max_duration = None
                return_to_stand()
            else:
                ramp = smooth(min(1.0, elapsed / (step_time * 0.5)))
                if _active_motion == "forward":
                    update_gait_step(elapsed, 1, 1, ramp)
                elif _active_motion == "backward":
                    update_gait_step(elapsed, -1, -1, ramp)
                elif _active_motion == "left":
                    update_gait_step(elapsed, -1, 1, ramp)
                elif _active_motion == "right":
                    update_gait_step(elapsed, 1, -1, ramp)

        time.sleep(loop_dt)


def _ensure_worker_started():
    global _worker_thread, _worker_running
    if _worker_thread is not None and _worker_thread.is_alive():
        return
    _worker_running = True
    _worker_thread = threading.Thread(
        target=_locomotion_worker_loop,
        name="ReducedWalking50HzWorker",
        daemon=True,
    )
    _worker_thread.start()


def _queue_reduced_command(cmd: str, max_duration: Optional[float] = None):
    global _pending_command, _motion_max_duration, _abort_smooth_move
    _ensure_worker_started()
    with _worker_lock:
        _pending_command = cmd
        _motion_max_duration = max_duration
        if cmd in ("return_to_stand", "sit", "stand") and _active_motion is not None:
            _abort_smooth_move = False


def _start_reduced_motion(direction: str):
    """Starts continuous reduced walking/turning (or single cycle if step_mode is True)."""
    dur = (1 * step_time) if step_mode else None
    _queue_reduced_command(f"motion:{direction}", max_duration=dur)


# =============================================================================
# RUNTIME MODE SWITCHING (Reduced Walking <-> Full Standing Placeholders)
# =============================================================================

def set_reduced_walking(enabled: bool) -> bool:
    """Switches `reduced_walking` mode on (True) or off (False)."""
    global reduced_walking
    new_val = bool(enabled)
    if reduced_walking == new_val:
        print(f"[LOCOMOTION] reduced_walking is already {reduced_walking}")
        return reduced_walking

    # If turning off reduced_walking while moving in reduced mode, safely return to stand first
    if reduced_walking and not new_val and _active_motion is not None:
        _queue_reduced_command("return_to_stand")

    reduced_walking = new_val
    mode_str = "ENABLED (using reduced_walking.py / wasd_reduced_walking.py)" if reduced_walking else "DISABLED (using Full Standing Mode placeholders)"
    print(f"[LOCOMOTION] reduced_walking -> {mode_str}")
    return reduced_walking


def get_reduced_walking() -> bool:
    """Returns whether `reduced_walking` mode is currently active."""
    return bool(reduced_walking)


# =============================================================================
# PUBLIC LOCOMOTION ENTRY POINTS (Called by Mobile App DCP & AutonomyController)
# =============================================================================

def walk_forward(distance: float = 1.0, speed: float = 1.0) -> None:
    """Moves the robot forward."""
    if reduced_walking:
        print(f"[REDUCED WALKING] walk_forward called (distance={distance}, speed={speed})")
        _start_reduced_motion("forward")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print(f"[FULL STANDING PLACEHOLDER] walk_forward called: distance={distance}, speed={speed}")


def walk_backward(distance: float = 1.0, speed: float = 1.0) -> None:
    """Moves the robot backward."""
    if reduced_walking:
        print(f"[REDUCED WALKING] walk_backward called (distance={distance}, speed={speed})")
        _start_reduced_motion("backward")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print(f"[FULL STANDING PLACEHOLDER] walk_backward called: distance={distance}, speed={speed}")


def walk_left(distance: float = 1.0, speed: float = 1.0) -> None:
    """Turns / moves the robot left."""
    if reduced_walking:
        print(f"[REDUCED WALKING] walk_left -> turning left in reduced mode")
        _start_reduced_motion("left")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print(f"[FULL STANDING PLACEHOLDER] walk_left called: distance={distance}, speed={speed}")


def walk_right(distance: float = 1.0, speed: float = 1.0) -> None:
    """Turns / moves the robot right."""
    if reduced_walking:
        print(f"[REDUCED WALKING] walk_right -> turning right in reduced mode")
        _start_reduced_motion("right")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print(f"[FULL STANDING PLACEHOLDER] walk_right called: distance={distance}, speed={speed}")


def turn_left(angle: float = 45.0) -> None:
    """Rotates the robot counter-clockwise (left)."""
    if reduced_walking:
        print(f"[REDUCED WALKING] turn_left called (angle={angle} deg)")
        _start_reduced_motion("left")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print(f"[FULL STANDING PLACEHOLDER] turn_left called: angle={angle} deg")


def turn_right(angle: float = 45.0) -> None:
    """Rotates the robot clockwise (right)."""
    if reduced_walking:
        print(f"[REDUCED WALKING] turn_right called (angle={angle} deg)")
        _start_reduced_motion("right")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print(f"[FULL STANDING PLACEHOLDER] turn_right called: angle={angle} deg")


def walk(direction: str = "forward", distance: float = 1.0) -> None:
    """General walking dispatcher."""
    d = str(direction).lower().strip()
    if d in ("forward", "fwd"):
        walk_forward(distance)
    elif d in ("backward", "back", "bwd"):
        walk_backward(distance)
    elif d == "left":
        walk_left(distance)
    elif d == "right":
        walk_right(distance)
    elif d in ("stop", "halt", "stand"):
        stop()
    else:
        print(f"[LOCOMOTION] Unknown walking direction: {direction}")


def turn(direction: str = "left", angle: float = 45.0) -> None:
    """General turning dispatcher."""
    d = str(direction).lower().strip()
    if d == "left":
        turn_left(angle)
    elif d == "right":
        turn_right(angle)
    elif d in ("stop", "halt", "stand"):
        stop()
    else:
        print(f"[LOCOMOTION] Unknown turning direction: {direction}")


def stand() -> None:
    """Stands the robot up, or if currently walking, stops walking and returns to standing posture."""
    if reduced_walking:
        print("[REDUCED WALKING] stand called -> standing / returning to reduced stand")
        _queue_reduced_command("stand")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print("[FULL STANDING PLACEHOLDER] stand called (transitioning legs to full standing angles)")


def sit() -> None:
    """Moves the robot body into resting / sitting posture."""
    if reduced_walking:
        print("[REDUCED WALKING] sit called -> returning to rest pose")
        _queue_reduced_command("sit")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print("[FULL STANDING PLACEHOLDER] sit called (transitioning legs to resting angles)")


def stop() -> None:
    """Halts current walking gait and smoothly returns the robot to its standing mode."""
    if reduced_walking:
        print("[REDUCED WALKING] stop called -> halting gait and returning to standing mode")
        _queue_reduced_command("return_to_stand")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print("[FULL STANDING PLACEHOLDER] stop called")


def emergency_stop() -> None:
    """Immediately halts all locomotion, aborts active movements, and releases servo coils."""
    global _active_motion, _pending_command, _abort_smooth_move, robot_standing
    print("[LOCOMOTION] emergency_stop called (halting motors and executing hardware cleanup)")
    with _worker_lock:
        _active_motion = None
        _pending_command = None
        _abort_smooth_move = True
    robot_standing = False
    try:
        from cleanup import cleanup_all_hardware
        cleanup_all_hardware()
    except Exception as exc:
        logger.debug("Hardware cleanup in emergency_stop failed: %s", exc)


def set_pose(pitch: float = 0.0, roll: float = 0.0, yaw: float = 0.0, height: float = 0.0) -> None:
    """Adjusts body height and orientation angles via kinematic posing."""
    # [USER IMPLEMENTATION BLOCK]
    print(f"[LOCOMOTION] set_pose called: pitch={pitch}, roll={roll}, yaw={yaw}, height={height}")


def set_gait(mode: str = "walk") -> None:
    """Configures gait timing preset (e.g. crawl, trot, walk)."""
    global gait_pattern
    m = str(mode).lower().strip()
    if reduced_walking:
        if m in ("trot", "bound", "gallop"):
            gait_pattern = "trot"
        else:
            gait_pattern = "crawl"
        print(f"[REDUCED WALKING] set_gait called: gait_pattern={gait_pattern}")
    else:
        # [USER IMPLEMENTATION BLOCK: FULL STANDING MODE]
        print(f"[FULL STANDING PLACEHOLDER] set_gait called: mode={mode}")

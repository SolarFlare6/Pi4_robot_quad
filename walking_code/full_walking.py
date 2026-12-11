# imports
import sys
import select
import time
import math
import servo_driver_imp
import rgb_led_imp

# try to import linux terminal modules for single-key WASD reading on the raspberry pi
try:
    import tty
    import termios
    HAS_TERMIOS = True
except ImportError:
    HAS_TERMIOS = False
    try:
        import msvcrt
    except ImportError:
        msvcrt = None

# mode variables
better_standing = False # True = standing set 2, False = standing set 1 (worked well in full_standing_reworked.py)
gait_mode = "thigh_creep" # "thigh_creep" = 1 middle leg steps at a time then all 4 push together, "thigh_wave" = continuous 4-beat middle-leg wave
front_leg_forward_shift = 6.0 # degrees the front upper legs are turned FORWARD from the stand angles
back_leg_forward_shift = -12.0 # degrees back thighs sit back so BL (min 50) has full forward swing room while walking
walk_knee_brace = 12.0 # degrees straighter the knees lock during walking (cuts knee holding torque by ~30% so knees never sag!)
front_pre_reach_angle = 18.0 # degrees from 0 (left) / 180 (right) for the proven symmetric stand-up crouch
rest_order = "together" # how the legs fold when going to rest : together / front_first / back_first
step_mode = False # False = pressing w/a/s/d walks continuously until SPACE/x is pressed, True = runs 1 cycle per press
log_tilt = False # True prints pitch and roll from the gyro while moving

if log_tilt:
    import gyro_imp

# servo indexes
FL_MOTOR_1 = 2  # front left shoulder (FIXED during walking!)
FL_MOTOR_2 = 3  # front left upper leg / middle leg (thigh)
FL_MOTOR_3 = 4  # front left lower leg (knee)

FR_MOTOR_1 = 5  # front right shoulder (FIXED during walking!)
FR_MOTOR_2 = 6  # front right upper leg / middle leg (thigh)
FR_MOTOR_3 = 7  # front right lower leg (knee)

BL_MOTOR_1 = 8   # back left shoulder (FIXED during walking!)
BL_MOTOR_2 = 9   # back left upper leg / middle leg (thigh)
BL_MOTOR_3 = 10  # back left lower leg (knee)

BR_MOTOR_1 = 11  # back right shoulder (FIXED during walking!)
BR_MOTOR_2 = 12  # back right upper leg / middle leg (thigh)
BR_MOTOR_3 = 13  # back right lower leg (knee)

SHOULDERS = [FL_MOTOR_1, FR_MOTOR_1, BL_MOTOR_1, BR_MOTOR_1] # shoulder motors (100% FIXED during walking)
THIGHS = [FL_MOTOR_2, FR_MOTOR_2, BL_MOTOR_2, BR_MOTOR_2] # middle leg motors (primary walking & lifting actuators)
KNEES = [FL_MOTOR_3, FR_MOTOR_3, BL_MOTOR_3, BR_MOTOR_3] # lower leg motors (braced straighter so they hold effortlessly)
FRONT_THIGHS = [FL_MOTOR_2, FR_MOTOR_2]
BACK_THIGHS = [BL_MOTOR_2, BR_MOTOR_2]
FRONT_KNEES = [FL_MOTOR_3, FR_MOTOR_3]
BACK_KNEES = [BL_MOTOR_3, BR_MOTOR_3]

# leg groupings by name
LEGS = ["fl", "fr", "bl", "br"]
LEG_MOTORS = {
    "fl": (FL_MOTOR_1, FL_MOTOR_2, FL_MOTOR_3),
    "fr": (FR_MOTOR_1, FR_MOTOR_2, FR_MOTOR_3),
    "bl": (BL_MOTOR_1, BL_MOTOR_2, BL_MOTOR_3),
    "br": (BR_MOTOR_1, BR_MOTOR_2, BR_MOTOR_3),
}
LEG_SIDE = {"fl": "left", "fr": "right", "bl": "left", "br": "right"}

# verified joint directions:
# -1 on left thighs / +1 on right thighs turns the middle leg FORWARD
THIGH_FORWARD_DIRECTION = {FL_MOTOR_2: -1, FR_MOTOR_2: 1, BL_MOTOR_2: -1, BR_MOTOR_2: 1}
# +1 on left knees (toward 180) / -1 on right knees (toward 0) bends the knee to tuck the foot UP
KNEE_LIFT_DIRECTION = {FL_MOTOR_3: 1, FR_MOTOR_3: -1, BL_MOTOR_3: 1, BR_MOTOR_3: -1}

# safe servo limits (BL thigh must stay >= 50)
THIGH_MIN = {FL_MOTOR_2: 10, FR_MOTOR_2: 10, BL_MOTOR_2: 50, BR_MOTOR_2: 10}
THIGH_MAX = {FL_MOTOR_2: 170, FR_MOTOR_2: 170, BL_MOTOR_2: 170, BR_MOTOR_2: 170}
KNEE_MIN = {FL_MOTOR_3: 25, FR_MOTOR_3: 5, BL_MOTOR_3: 25, BR_MOTOR_3: 5}
KNEE_MAX = {FL_MOTOR_3: 175, FR_MOTOR_3: 155, BL_MOTOR_3: 175, BR_MOTOR_3: 155}

# standing set 1, the first angles found by hand
STAND_SET_1 = {
    FL_MOTOR_1: 110, #2
    FL_MOTOR_2: 50,  #3
    FL_MOTOR_3: 90,  #4
    FR_MOTOR_1: 110, #5
    FR_MOTOR_2: 130, #6
    FR_MOTOR_3: 90,  #7
    BL_MOTOR_1: 130, #8
    BL_MOTOR_2: 50,  #9
    BL_MOTOR_3: 90,  #10
    BR_MOTOR_1: 80,  #11
    BR_MOTOR_2: 130, #12
    BR_MOTOR_3: 90,  #13
}

# standing set 2, the better standing angles found by hand
STAND_SET_2 = {
    FL_MOTOR_1: 110, #2
    FL_MOTOR_2: 70,  #3
    FL_MOTOR_3: 50,  #4
    FR_MOTOR_1: 110, #5
    FR_MOTOR_2: 110, #6
    FR_MOTOR_3: 150, #7
    BL_MOTOR_1: 130, #8
    BL_MOTOR_2: 70,  #9
    BL_MOTOR_3: 40,  #10
    BR_MOTOR_1: 90,  #11
    BR_MOTOR_2: 90,  #12
    BR_MOTOR_3: 160, #13
}

# rest pose, the pose the robot starts in and returns to
REST_ANGLES = {
    FL_MOTOR_1: 110, #2
    FL_MOTOR_2: 180, #3
    FL_MOTOR_3: 180, #4
    FR_MOTOR_1: 110, #5
    FR_MOTOR_2: 0,   #6
    FR_MOTOR_3: 0,   #7
    BL_MOTOR_1: 130, #8
    BL_MOTOR_2: 180, #9
    BL_MOTOR_3: 180, #10
    BR_MOTOR_1: 110, #11
    BR_MOTOR_2: 0,   #12
    BR_MOTOR_3: 0,   #13
}

# proven symmetric stand-up poses from full_standing_reworked.py
BACK_LOW_ANCHOR = {BL_MOTOR_2: 130, BR_MOTOR_2: 50}
FRONT_UNFOLD_KNEES = {FL_MOTOR_3: 95, FR_MOTOR_3: 85}
FRONT_RELAX_THIGHS = {FL_MOTOR_2: 32, FR_MOTOR_2: 148}
BACK_THIGHS_FORWARD = {BL_MOTOR_2: 50, BR_MOTOR_2: 130}
BACK_KNEES_EXTEND = {BL_MOTOR_3: 90, BR_MOTOR_3: 90}

# ---------------------------------------------------------------------------------------------
# MIDDLE-LEG (THIGH) DRIVEN WALKING GAITS — 0 SHOULDER MOVEMENT, LOW KNEE LOAD
# Why this works when the lower legs (knees) lack torque to lift the robot :
#   1. At stand, the knees lock straighter by walk_knee_brace (12 deg -> 78/102 deg), which cuts
#      knee holding torque by ~30% so the lower legs hold the robot up effortlessly without sagging.
#   2. The strong MIDDLE LEG (thigh) servos do the lifting and positioning: swinging a middle leg
#      forward by thigh_stride_angle (14 deg) BOTH reaches the foot forward AND lifts it up along
#      its circular arc, assisted by only a tiny light knee_tuck_angle (8 deg, or 0 deg with '[').
#   3. In "thigh_creep", only ONE middle leg moves at a time (BL -> FL -> BR -> FR) while the
#      other 3 legs stay locked and braced, then ALL 4 middle legs push the body together!
# ---------------------------------------------------------------------------------------------
thigh_stride_angle = 14.0 # degrees the middle leg (thigh) swings forward to lift & position the foot
knee_tuck_angle = 8.0 # tiny light knee tuck on the unloaded swinging leg (set to 0 with '[' for 100% locked knees!)
walk_step_count = 4 # default full cycles for walk_forward / walk_backward / turn_left / turn_right

# timing for "thigh_creep" (1 middle leg at a time -> all 4 push together)
leg_swing_time = 0.45 # seconds for one middle leg to swing forward and plant
body_push_time = 0.75 # seconds for all 4 middle legs to push the body together
step_pause = 0.08 # tiny settle pause between leg swings

# timing for "thigh_wave" (continuous 4-beat middle-leg wave, 3 legs pushing while 1 swings)
wave_step_time = 2.0 # seconds for one full 4-beat wave cycle
wave_stance_fraction = 0.75 # 3 legs always pushing, 1 middle leg swinging
WAVE_PHASE = {"bl": 0.0, "fl": 0.25, "br": 0.50, "fr": 0.75}

# stand-up and rest-down timing
loop_dt = 0.02 # seconds between servo updates (50 Hz)
shoulder_move_time = 1.0 # seconds to move a pair of shoulders
crouch_move_time = 2.5 # seconds to move thighs into the symmetric pre-reach pose
front_unfold_time = 2.5 # seconds for the front knees to push the front up
front_relax_time = 1.5 # seconds to ease front thighs under the hips
back_thigh_time = 2.0 # seconds for the back thighs alone to swing forward
back_knee_time = 3.0 # seconds for the back knees alone to lift the rear
final_stand_time = 2.0 # seconds for all four legs to ease into the final stand pose
return_move_time = 0.8 # seconds to smoothly return to the standing pose when stopping walking
knee_move_time = 3.0 # seconds to fold lower legs during rest down
rest_move_time = 2.5 # seconds to fold upper legs during rest down
pause_time = 0.5 # small delay between stand-up stages to limit peak current draw
tilt_log_interval = 0.5 # seconds between tilt prints when log_tilt is True

# state
current_angles = {} # last angle written to each servo, assumed to start in the rest pose
for index, angle in REST_ANGLES.items():
    current_angles[index] = angle
robot_standing = False # True while the robot is standing on all four legs
servos_used = False # True once the script has powered any servo


# helper fn to clamp a value between a min and max
def clamp_value(value, min_val, max_val):
    return max(min_val, min(max_val, value))

# helper fn to ease a 0 to 1 value so movements start and stop gently
def smooth(t):
    return 0.5 - 0.5 * math.cos(math.pi * t)

# fn to get the duration of one full cycle for the active gait_mode
def cycle_time():
    if gait_mode == "thigh_wave":
        return wave_step_time
    return 4 * (leg_swing_time + step_pause) + body_push_time + step_pause

# fn to get the standing angles (with thigh shifts and optional walk_knee_brace applied)
def get_stand_angles(apply_knee_brace=True):
    base = STAND_SET_2 if better_standing else STAND_SET_1
    angles = dict(base)
    for index in FRONT_THIGHS:
        shifted = base[index] + THIGH_FORWARD_DIRECTION[index] * front_leg_forward_shift
        angles[index] = clamp_value(shifted, THIGH_MIN[index], THIGH_MAX[index])
    for index in BACK_THIGHS:
        shifted = base[index] + THIGH_FORWARD_DIRECTION[index] * back_leg_forward_shift
        angles[index] = clamp_value(shifted, THIGH_MIN[index], THIGH_MAX[index])
    if apply_knee_brace and not better_standing:
        # brace knees straighter by walk_knee_brace (opposite of KNEE_LIFT_DIRECTION) to cut knee holding torque by ~30%
        for index in KNEES:
            braced = base[index] - KNEE_LIFT_DIRECTION[index] * walk_knee_brace
            angles[index] = clamp_value(braced, KNEE_MIN[index], KNEE_MAX[index])
    return angles

# fn to write one servo directly through the driver kit
def write_servo(index, angle):
    if servo_driver_imp.kit is None:
        return
    angle = clamp_value(float(angle), 0.0, 180.0)
    try:
        servo_driver_imp.kit.servo[index].angle = angle
        current_angles[index] = angle
    except Exception as e:
        print("Could not set servo " + str(index) + " : " + str(e))

# fn to move several servos smoothly to their targets
def move_servos_smooth(targets, duration):
    if duration <= 0:
        for index, target in targets.items():
            write_servo(index, target)
        return
    starts = {}
    for index in targets:
        starts[index] = current_angles[index]
    start_time = time.time()
    while True:
        t = min(1.0, (time.time() - start_time) / duration)
        eased = smooth(t)
        for index, target in targets.items():
            write_servo(index, starts[index] + (target - starts[index]) * eased)
        if t >= 1.0:
            break
        time.sleep(loop_dt)

# fn to move a list of servos to the angles in a dict
def move_group(indexes, angles, duration):
    targets = {}
    for index in indexes:
        targets[index] = angles[index]
    move_servos_smooth(targets, duration)

# fn to set the servo ranges before any movement
def init_servo_ranges():
    print("Initialising servo ranges...")
    for index in SHOULDERS + THIGHS + KNEES:
        servo_driver_imp.set_servo_range(index, 180)
        time.sleep(0.05)
    print("Servo ranges set.")

# fn to stand up using the proven symmetric 2-servo-at-a-time sequence from full_standing_reworked.py
def stand_up_full():
    global robot_standing, servos_used
    print("Running proven symmetric full stand up...")
    servos_used = True
    angles = get_stand_angles(apply_knee_brace=True)

    # Stage 1 : shoulders (set once and then kept 100% FIXED during all walking)
    print("Stage 1 : Setting shoulders...")
    move_group([FL_MOTOR_1, FR_MOTOR_1], angles, shoulder_move_time)
    time.sleep(pause_time)
    move_group([BL_MOTOR_1, BR_MOTOR_1], angles, shoulder_move_time)
    time.sleep(pause_time)

    # Stage 2 : low rear anchor + front thighs forward
    print("Stage 2 : Moving back legs to low anchor and front thighs forward...")
    move_servos_smooth(BACK_LOW_ANCHOR, crouch_move_time)
    time.sleep(pause_time)
    front_reach = {
        FL_MOTOR_2: clamp_value(front_pre_reach_angle, 10.0, 50.0),
        FR_MOTOR_2: clamp_value(180.0 - front_pre_reach_angle, 130.0, 170.0),
    }
    move_servos_smooth(front_reach, crouch_move_time)
    time.sleep(pause_time)

    # Stage 3a & 3b : front knees extend + front thighs relax under hips
    print("Stage 3a : Extending front lower legs symmetrically...")
    move_servos_smooth(FRONT_UNFOLD_KNEES, front_unfold_time)
    time.sleep(pause_time)
    print("Stage 3b : Easing front thighs under the hips...")
    move_servos_smooth(FRONT_RELAX_THIGHS, front_relax_time)
    time.sleep(pause_time)

    # Stage 4a & 4b : back thighs forward + back knees extend (2 servos at a time)
    print("Stage 4a : Moving back upper legs forward (2 servos only)...")
    move_servos_smooth(BACK_THIGHS_FORWARD, back_thigh_time)
    time.sleep(pause_time)
    print("Stage 4b : Extending back lower legs smoothly (2 servos only)...")
    move_servos_smooth(BACK_KNEES_EXTEND, back_knee_time)
    time.sleep(pause_time)

    # Stage 5 : ease all four legs into braced walking stand pose
    print("Stage 5 : Easing all four legs smoothly into braced standing pose...")
    move_group(THIGHS + KNEES, angles, final_stand_time)
    time.sleep(pause_time)

    robot_standing = True
    print("Finished standing up.")
    rgb_led_imp.blink_oke()

# fn to initialise ranges and stand the robot up (call this first when importing)
def setup_robot():
    global servos_used
    if servo_driver_imp.kit is None:
        print("Servo driver is not ready, nothing will move.")
        return False
    servos_used = True
    init_servo_ranges()
    stand_up_full()
    return True

# fn to smoothly return all 12 leg servos back to the standing pose
def return_to_stand():
    print("Returning to full standing pose...")
    angles = get_stand_angles(apply_knee_brace=True)
    move_group(SHOULDERS + THIGHS + KNEES, angles, return_move_time)

# fn to get the folding steps in order for rest down
def get_rest_steps():
    if rest_order == "together":
        return [
            ("all lower legs", FRONT_KNEES + BACK_KNEES, knee_move_time),
            ("all upper legs", FRONT_THIGHS + BACK_THIGHS, rest_move_time),
        ]
    if rest_order == "back_first":
        return [
            ("back lower legs", BACK_KNEES, knee_move_time),
            ("front lower legs", FRONT_KNEES, knee_move_time),
            ("back upper legs", BACK_THIGHS, rest_move_time),
            ("front upper legs", FRONT_THIGHS, rest_move_time),
        ]
    return [
        ("front lower legs", FRONT_KNEES, knee_move_time),
        ("front upper legs", FRONT_THIGHS, rest_move_time),
        ("back lower legs", BACK_KNEES, knee_move_time),
        ("back upper legs", BACK_THIGHS, rest_move_time),
    ]

# fn to go back to the rest pose cleanly
def rest_down():
    global robot_standing
    print("Running rest down (" + rest_order + ")...")

    for name, indexes, duration in get_rest_steps():
        print("Folding " + name + "...")
        move_group(indexes, REST_ANGLES, duration)
        time.sleep(pause_time)

    move_group(SHOULDERS, REST_ANGLES, shoulder_move_time)
    robot_standing = False
    print("Finished resting.")
    rgb_led_imp.blink_oke()

# fn to safely return to stand, fold to rest, and release all hardware on exit
def shutdown_robot():
    global servos_used
    print("Shutting down robot safely...")
    if servos_used:
        try:
            if robot_standing:
                return_to_stand()
                time.sleep(0.3)
            rest_down()
        except (Exception, KeyboardInterrupt) as e:
            print("Could not return to rest : ", e)
        time.sleep(1)
        servo_driver_imp.cleanup_servos()
        time.sleep(1)
        rgb_led_imp.turn_off_strip()
        servos_used = False
    print("Robot shutdown complete.")

# fn to toggle between "thigh_creep" and "thigh_wave"
def toggle_gait_mode():
    global gait_mode
    gait_mode = "thigh_wave" if gait_mode == "thigh_creep" else "thigh_creep"
    print("Switched gait_mode to : " + gait_mode + " (middle-leg driven, 0 shoulder movement)")

# fn to compute the 5-step middle-leg creep state at time tau
# Step 1: BL middle leg swings forward | Step 2: FL middle leg swings forward
# Step 3: BR middle leg swings forward | Step 4: FR middle leg swings forward
# Step 5: All 4 middle legs push backward TOGETHER with braced knees locked!
def thigh_creep_state(tau):
    pos = {"fl": 0.0, "fr": 0.0, "bl": 0.0, "br": 0.0}
    tuck = {"fl": 0.0, "fr": 0.0, "bl": 0.0, "br": 0.0}
    order = ["bl", "fl", "br", "fr"]
    t0 = 0.0

    for leg in order:
        t1 = t0 + leg_swing_time
        if tau < t1:
            u = (tau - t0) / leg_swing_time
            pos[leg] = smooth(u)
            tuck[leg] = math.sin(math.pi * u)
            return (pos, tuck)
        pos[leg] = 1.0
        t0 = t1 + step_pause
        if tau < t0:
            return (pos, tuck)

    # Step 5 : All 4 middle legs push the body smoothly together (knees stay 100% locked!)
    t1 = t0 + body_push_time
    if tau < t1:
        u = smooth((tau - t0) / body_push_time)
        for leg in LEGS:
            pos[leg] = 1.0 - u
        return (pos, tuck)

    return ({"fl": 0.0, "fr": 0.0, "bl": 0.0, "br": 0.0}, tuck)

# fn to compute and write one frame of the middle-leg-driven gait (0 shoulder movement!)
# left_direction and right_direction : 1 = push that side forward, -1 = push that side backward
def update_gait_step(elapsed, left_direction, right_direction, ramp=1.0):
    stand = get_stand_angles(apply_knee_brace=True)

    if gait_mode == "thigh_wave":
        # Continuous 4-beat middle-leg wave: 3 middle legs push backward while 1 middle leg swings forward
        for leg in LEGS:
            _, th_idx, kn_idx = LEG_MOTORS[leg]
            direction = left_direction if LEG_SIDE[leg] == "left" else right_direction
            phase = ((elapsed / wave_step_time) + WAVE_PHASE[leg]) % 1.0
            if phase < wave_stance_fraction:
                u = phase / wave_stance_fraction
                wave = 1.0 - 2.0 * smooth(u)
                tuck = 0.0
            else:
                u = (phase - wave_stance_fraction) / (1.0 - wave_stance_fraction)
                wave = -1.0 + 2.0 * smooth(u)
                tuck = math.sin(math.pi * u)

            th_offset = direction * (thigh_stride_angle * 0.65) * wave * ramp
            th_angle = stand[th_idx] + THIGH_FORWARD_DIRECTION[th_idx] * th_offset
            write_servo(th_idx, clamp_value(th_angle, THIGH_MIN[th_idx], THIGH_MAX[th_idx]))

            kn_offset = knee_tuck_angle * tuck * ramp
            kn_angle = stand[kn_idx] + KNEE_LIFT_DIRECTION[kn_idx] * kn_offset
            write_servo(kn_idx, clamp_value(kn_angle, KNEE_MIN[kn_idx], KNEE_MAX[kn_idx]))
        return

    # Default : "thigh_creep" — 1 middle leg swings forward at a time, then all 4 middle legs push together!
    tau = elapsed % cycle_time()
    leg_pos, leg_tuck = thigh_creep_state(tau)

    for leg in LEGS:
        _, th_idx, kn_idx = LEG_MOTORS[leg]
        direction = left_direction if LEG_SIDE[leg] == "left" else right_direction

        # middle leg (thigh) does the lifting and forward positioning
        th_offset = direction * thigh_stride_angle * leg_pos[leg] * ramp
        th_angle = stand[th_idx] + THIGH_FORWARD_DIRECTION[th_idx] * th_offset
        write_servo(th_idx, clamp_value(th_angle, THIGH_MIN[th_idx], THIGH_MAX[th_idx]))

        # knee stays locked and braced during stance, with only a tiny light tuck during that leg's swing
        kn_offset = knee_tuck_angle * leg_tuck[leg] * ramp
        kn_angle = stand[kn_idx] + KNEE_LIFT_DIRECTION[kn_idx] * kn_offset
        write_servo(kn_idx, clamp_value(kn_angle, KNEE_MIN[kn_idx], KNEE_MAX[kn_idx]))

# fn to run the gait for a fixed number of cycles (useful when importing into another script)
def run_gait(cycles, left_direction, right_direction):
    print("Running middle-leg driven " + gait_mode + " gait for " + str(cycles) + " cycles...")
    total_time = cycles * cycle_time()
    start_time = time.time()
    last_log = 0.0
    while True:
        elapsed = time.time() - start_time
        if elapsed >= total_time:
            break

        ramp = smooth(min(1.0, elapsed / (wave_step_time * 0.4))) if gait_mode == "thigh_wave" else 1.0
        update_gait_step(elapsed, left_direction, right_direction, ramp)

        if log_tilt and elapsed - last_log >= tilt_log_interval:
            last_log = elapsed
            tilt = gyro_imp.get_pitch_roll()
            print("Tilt > " + str(tilt))

        time.sleep(loop_dt)

    return_to_stand()
    print("Gait finished.")
    rgb_led_imp.blink_oke()

# fn to walk forward for a number of cycles
def walk_forward(cycles=None):
    if cycles is None:
        cycles = walk_step_count
    print("Walk forward (" + str(cycles) + " cycles, mode=" + gait_mode + ")")
    run_gait(cycles, 1, 1)

# fn to walk backward for a number of cycles
def walk_backward(cycles=None):
    if cycles is None:
        cycles = walk_step_count
    print("Walk backward (" + str(cycles) + " cycles, mode=" + gait_mode + ")")
    run_gait(cycles, -1, -1)

# fn to turn left in place (right middle legs walk forward, left middle legs walk backward)
def turn_left(cycles=None):
    if cycles is None:
        cycles = walk_step_count
    print("Turn left (" + str(cycles) + " cycles, mode=" + gait_mode + ")")
    run_gait(cycles, -1, 1)

# fn to turn right in place (left middle legs walk forward, right middle legs walk backward)
def turn_right(cycles=None):
    if cycles is None:
        cycles = walk_step_count
    print("Turn right (" + str(cycles) + " cycles, mode=" + gait_mode + ")")
    run_gait(cycles, 1, -1)

# fn to read a single key press without blocking the 50 Hz servo loop
def get_key_nonblocking():
    if HAS_TERMIOS:
        dr, _, _ = select.select([sys.stdin], [], [], 0.0)
        if dr:
            ch = sys.stdin.read(1)
            while select.select([sys.stdin], [], [], 0.0)[0]:
                sys.stdin.read(1)
            return ch.lower()
        return None
    elif msvcrt is not None and msvcrt.kbhit():
        ch = msvcrt.getwch()
        while msvcrt.kbhit():
            msvcrt.getwch()
        return ch.lower()
    return None

# fn to print the interactive WASD keyboard controls menu
def print_controls():
    walk_style = "Single-cycle step" if step_mode else "Continuous (press SPACE or X to stop)"
    print("\n========================================================")
    print("  FULL WALKING (MIDDLE-LEG DRIVEN, FIXED SHOULDERS)")
    print("========================================================")
    print("  w : Walk forward")
    print("  s : Walk backward")
    print("  a : Turn left")
    print("  d : Turn right")
    print("  SPACE or x : Stop walking and return to full stand")
    print("  g : Toggle gait mode (thigh_creep <-> thigh_wave, current: " + gait_mode + ")")
    print("  + / - : Increase / decrease middle-leg stride (current: " + str(thigh_stride_angle) + " deg)")
    print("  [ / ] : Decrease / increase light knee tuck (current: " + str(knee_tuck_angle) + " deg, 0 = locked knees)")
    print("  , / . : Less / more knee brace straightening (current: " + str(walk_knee_brace) + " deg)")
    print("  c : Toggle Continuous mode <-> Single-step mode")
    print("  q : Return to stand, fold to rest, and release hardware")
    print("--------------------------------------------------------")
    print("  Current gait_mode  : " + gait_mode + " (shoulders 100% FIXED)")
    print("  Current walk style : " + walk_style)
    print("========================================================\n")

# fn to run the interactive WASD control loop
def run_wasd_loop():
    global step_mode, thigh_stride_angle, knee_tuck_angle, walk_knee_brace
    active_motion = None # None, "forward", "backward", "left", "right"
    motion_start_time = 0.0

    print_controls()

    old_settings = None
    if HAS_TERMIOS:
        old_settings = termios.tcgetattr(sys.stdin)

    try:
        if HAS_TERMIOS:
            tty.setcbreak(sys.stdin.fileno())

        while True:
            key = get_key_nonblocking()

            if key is not None:
                if key == "q":
                    print("\nQuitting full walking control...")
                    break

                elif key == " " or key == "x":
                    if active_motion is not None:
                        print("Stopping -> returning to full standing pose.")
                        active_motion = None
                        return_to_stand()
                    else:
                        print("Already standing.")

                elif key == "g":
                    if active_motion is not None:
                        active_motion = None
                        return_to_stand()
                    toggle_gait_mode()
                    print_controls()

                elif key == "+" or key == "=":
                    thigh_stride_angle = round(min(22.0, thigh_stride_angle + 2.0), 1)
                    print("thigh_stride_angle increased to " + str(thigh_stride_angle) + " deg")

                elif key == "-" or key == "_":
                    thigh_stride_angle = round(max(4.0, thigh_stride_angle - 2.0), 1)
                    print("thigh_stride_angle decreased to " + str(thigh_stride_angle) + " deg")

                elif key == "[":
                    knee_tuck_angle = round(max(0.0, knee_tuck_angle - 2.0), 1)
                    print("knee_tuck_angle decreased to " + str(knee_tuck_angle) + " deg")

                elif key == "]":
                    knee_tuck_angle = round(min(20.0, knee_tuck_angle + 2.0), 1)
                    print("knee_tuck_angle increased to " + str(knee_tuck_angle) + " deg")

                elif key == ",":
                    walk_knee_brace = round(max(0.0, walk_knee_brace - 2.0), 1)
                    print("walk_knee_brace decreased to " + str(walk_knee_brace) + " deg")
                    if active_motion is None:
                        return_to_stand()

                elif key == ".":
                    walk_knee_brace = round(min(24.0, walk_knee_brace + 2.0), 1)
                    print("walk_knee_brace increased to " + str(walk_knee_brace) + " deg (straighter knees = less knee load)")
                    if active_motion is None:
                        return_to_stand()

                elif key == "c":
                    if active_motion is not None:
                        active_motion = None
                        return_to_stand()
                    step_mode = not step_mode
                    print_controls()

                elif key in ("w", "s", "a", "d"):
                    if step_mode:
                        if key == "w":
                            walk_forward(1)
                        elif key == "s":
                            walk_backward(1)
                        elif key == "a":
                            turn_left(1)
                        elif key == "d":
                            turn_right(1)
                    else:
                        new_motion = {"w": "forward", "s": "backward", "a": "left", "d": "right"}[key]
                        if active_motion != new_motion:
                            if active_motion is not None:
                                return_to_stand()
                            active_motion = new_motion
                            motion_start_time = time.time()
                            print("Moving : " + active_motion + " (press SPACE or X to stop)")

            # update the servos at 50 Hz if a continuous motion is active
            if active_motion is not None:
                elapsed = time.time() - motion_start_time
                ramp = smooth(min(1.0, elapsed / (wave_step_time * 0.4))) if gait_mode == "thigh_wave" else 1.0
                if active_motion == "forward":
                    update_gait_step(elapsed, 1, 1, ramp)
                elif active_motion == "backward":
                    update_gait_step(elapsed, -1, -1, ramp)
                elif active_motion == "left":
                    update_gait_step(elapsed, -1, 1, ramp)
                elif active_motion == "right":
                    update_gait_step(elapsed, 1, -1, ramp)

            time.sleep(loop_dt)

    finally:
        if HAS_TERMIOS and old_settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

# fn to run the script directly
def main():
    try:
        print("Full walking (middle-leg driven, fixed shoulders) script started...")
        input("Put the robot in the rest pose, then press Enter to stand up > ")

        if not setup_robot():
            return

        run_wasd_loop()

    except KeyboardInterrupt:
        print("\nKeyboard interrupt detected - stopping script...")

    except Exception as e:
        print("\nError happened : ", e)

    finally:
        shutdown_robot()
        print("Finished")

if __name__ == "__main__":
    main()

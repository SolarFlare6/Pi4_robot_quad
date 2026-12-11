# imports
import servo_driver_imp
import rgb_led_imp
import time
import math

# mode variables
better_standing = False # True = standing set 2 (the better standing angles), False = standing set 1
front_leg_forward_shift = 6.0 # degrees the front upper legs are turned FORWARD from the stand angles
back_leg_forward_shift = 0.0 # degrees the back upper legs are turned FORWARD from the stand angles, negative moves them back
front_pre_reach_angle = 18.0 # degrees from 0 (left) / 180 (right) for the symmetric forward crouch before unfolding front knees (smaller = lower knee torque, safe >= 10)
tune_stand = False # True = after standing, tune the stance with typed commands and print the final angles to copy
rest_order = "together" # how the legs fold when going to rest : together = all four legs at once, front_first, back_first
log_tilt = False # True prints pitch and roll from the gyro a few times while standing

if log_tilt:
    import gyro_imp

# servo indexes
FL_MOTOR_1 = 2  # front left shoulder
FL_MOTOR_2 = 3  # front left upper leg (thigh)
FL_MOTOR_3 = 4  # front left lower leg (knee)

FR_MOTOR_1 = 5  # front right shoulder
FR_MOTOR_2 = 6  # front right upper leg (thigh)
FR_MOTOR_3 = 7  # front right lower leg (knee)

BL_MOTOR_1 = 8   # back left shoulder
BL_MOTOR_2 = 9   # back left upper leg (thigh)
BL_MOTOR_3 = 10  # back left lower leg (knee)

BR_MOTOR_1 = 11  # back right shoulder
BR_MOTOR_2 = 12  # back right upper leg (thigh)
BR_MOTOR_3 = 13  # back right lower leg (knee)

SHOULDERS = [FL_MOTOR_1, FR_MOTOR_1, BL_MOTOR_1, BR_MOTOR_1] # shoulder motors (stay fixed at stand angles, never twisted)
THIGHS = [FL_MOTOR_2, FR_MOTOR_2, BL_MOTOR_2, BR_MOTOR_2] # upper leg motors
KNEES = [FL_MOTOR_3, FR_MOTOR_3, BL_MOTOR_3, BR_MOTOR_3] # lower leg motors
FRONT_THIGHS = [FL_MOTOR_2, FR_MOTOR_2] # front upper leg motors
BACK_THIGHS = [BL_MOTOR_2, BR_MOTOR_2] # back upper leg motors
FRONT_KNEES = [FL_MOTOR_3, FR_MOTOR_3] # front lower leg motors
BACK_KNEES = [BL_MOTOR_3, BR_MOTOR_3] # back lower leg motors

# -1 = lowering the angle turns the upper leg FORWARD (left: 180 rest -> 78 vertical -> 50 forward)
#  1 = raising the angle turns the upper leg FORWARD (right: 0 rest -> 100 vertical -> 130 forward)
THIGH_FORWARD_DIRECTION = {FL_MOTOR_2: -1, FR_MOTOR_2: 1, BL_MOTOR_2: -1, BR_MOTOR_2: 1}

# safe thigh limits (BL must not go below 50)
THIGH_MIN = {FL_MOTOR_2: 0, FR_MOTOR_2: 0, BL_MOTOR_2: 50, BR_MOTOR_2: 0}
THIGH_MAX = {FL_MOTOR_2: 180, FR_MOTOR_2: 180, BL_MOTOR_2: 180, BR_MOTOR_2: 180}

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

# ---------------------------------------------------------------------------------------------
# 100% symmetric, zero-shoulder-twist, low-torque stand-up
# - shoulders move ONCE to their stand angles and never twist or lean sideways.
# - left and right legs always move symmetrically together.
# - Stage 2: back thighs anchor low (130 / 50) while front thighs reach all the way forward
#   (18 / 162). at 18 / 162 the front knees hover near belly height (not pinned on the floor),
#   and when the front knees unfold in Stage 3 (180/0 -> 95/85) the shins push nearly straight
#   downward (cutting knee torque lever arm from ~138 mm down to ~47 mm!).
# - Stage 4: once both front legs are upright, the strong back legs stand up symmetrically.
# - Stage 5: all 4 legs ease smoothly together into the final stand set (Set 1 or Set 2).
# ---------------------------------------------------------------------------------------------
BACK_LOW_ANCHOR = {BL_MOTOR_2: 130, BR_MOTOR_2: 50} # low symmetric rear anchor (~85 mm)
FRONT_UNFOLD_KNEES = {FL_MOTOR_3: 95, FR_MOTOR_3: 85} # front knees push nearly straight down (~162 mm tall, low knee torque)
FRONT_RELAX_THIGHS = {FL_MOTOR_2: 32, FR_MOTOR_2: 148} # brings front feet right under front hips (thigh lever arm drops 51 mm -> 11 mm, freeing amps for back legs!)
BACK_THIGHS_FORWARD = {BL_MOTOR_2: 50, BR_MOTOR_2: 130} # Stage 4a: ONLY back thighs move first (2 servos at a time to save amps)
BACK_KNEES_EXTEND = {BL_MOTOR_3: 90, BR_MOTOR_3: 90} # Stage 4b: ONLY back knees extend next (2 servos at a time)

# movement timing
loop_dt = 0.02 # seconds between servo updates (50 Hz)
shoulder_move_time = 1.0 # seconds to move a pair of shoulders
crouch_move_time = 2.5 # seconds to move thighs into the symmetric pre-reach pose
front_unfold_time = 2.5 # seconds for the front knees to push the front up
front_relax_time = 1.5 # seconds to ease front thighs under the hips so they draw minimal holding current
back_thigh_time = 2.0 # seconds for the back thighs alone to swing forward
back_knee_time = 3.0 # seconds for the back knees alone to lift the rear smoothly
final_stand_time = 2.0 # seconds for all four legs to ease together into the final stand pose
knee_move_time = 3.0 # seconds to fold lower legs during rest down
rest_move_time = 2.5 # seconds to fold upper legs during rest down
pause_time = 0.5 # small delay between stages to limit peak current draw
tilt_log_count = 5 # how many tilt readings to print when log_tilt is True
tune_step = 1.0 # degrees each tuning command moves the legs
tune_move_time = 0.5 # seconds each tuning move takes
max_leg_shift = 25.0 # largest shift allowed in either direction, in degrees

# state
current_angles = {} # last angle written to each servo, the robot is assumed to start in the rest pose
for index, angle in REST_ANGLES.items():
    current_angles[index] = angle
servos_used = False # True once the script has powered any servo


# helper fn to clamp a value between a min and max
def clamp_value(value, min_val, max_val):
    return max(min_val, min(max_val, value))

# helper fn to ease a 0 to 1 value so movements start and stop gently
def smooth(t):
    return 0.5 - 0.5 * math.cos(math.pi * t)

# fn to get the standing angles that are selected, with the front and back leg shifts applied to the upper legs
def get_stand_angles():
    base = STAND_SET_2 if better_standing else STAND_SET_1
    angles = dict(base)
    for index in FRONT_THIGHS:
        shifted = base[index] + THIGH_FORWARD_DIRECTION[index] * front_leg_forward_shift
        angles[index] = clamp_value(shifted, THIGH_MIN[index], THIGH_MAX[index])
    for index in BACK_THIGHS:
        shifted = base[index] + THIGH_FORWARD_DIRECTION[index] * back_leg_forward_shift
        angles[index] = clamp_value(shifted, THIGH_MIN[index], THIGH_MAX[index])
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

# fn to set the shoulders once (they stay fixed for the entire stand-up)
def set_shoulders(angles):
    print("Stage 1 : Setting shoulders...")
    move_group([FL_MOTOR_1, FR_MOTOR_1], angles, shoulder_move_time)
    time.sleep(pause_time)
    move_group([BL_MOTOR_1, BR_MOTOR_1], angles, shoulder_move_time)
    time.sleep(pause_time)
    print("Finished setting shoulders.")

# fn to put back thighs in a low symmetric anchor and front thighs far forward so front knees hover unloaded
def move_to_forward_crouch():
    print("Stage 2 : Moving back legs to low anchor and front thighs forward...")
    move_servos_smooth(BACK_LOW_ANCHOR, crouch_move_time)
    time.sleep(pause_time)

    front_reach = {
        FL_MOTOR_2: clamp_value(front_pre_reach_angle, 10.0, 50.0),
        FR_MOTOR_2: clamp_value(180.0 - front_pre_reach_angle, 130.0, 170.0),
    }
    move_servos_smooth(front_reach, crouch_move_time)
    time.sleep(pause_time)
    print("Finished forward crouch.")

# fn to extend the front knees symmetrically while front thighs are forward (nearly vertical shin = minimum knee torque),
# then ease the front thighs under the hips so they draw minimal holding current before the back legs lift
def push_up_front_legs():
    print("Stage 3a : Extending front lower legs symmetrically with short lever arm...")
    move_servos_smooth(FRONT_UNFOLD_KNEES, front_unfold_time)
    time.sleep(pause_time)

    print("Stage 3b : Easing front thighs under the hips to reduce front holding current...")
    move_servos_smooth(FRONT_RELAX_THIGHS, front_relax_time)
    time.sleep(pause_time)
    print("Finished lifting front legs.")

# fn to stand the back legs up 2 servos at a time (thighs first, then knees) so peak current stays low
def push_up_back_legs():
    print("Stage 4a : Moving back upper legs forward (2 servos only)...")
    move_servos_smooth(BACK_THIGHS_FORWARD, back_thigh_time)
    time.sleep(pause_time)

    print("Stage 4b : Extending back lower legs smoothly (2 servos only)...")
    move_servos_smooth(BACK_KNEES_EXTEND, back_knee_time)
    time.sleep(pause_time)
    print("Finished lifting back legs.")

# fn to smoothly ease all four legs together into the final selected stand pose
def finish_full_stand(angles):
    print("Stage 5 : Easing all four legs smoothly into final stand pose...")
    move_group(THIGHS + KNEES, angles, final_stand_time)
    time.sleep(pause_time)
    print("Finished full stand.")

# fn to stand up symmetrically on all four legs without shoulder twisting
def stand_up_full():
    print("Running symmetric low-torque stand up...")
    angles = get_stand_angles()

    set_shoulders(angles)
    move_to_forward_crouch()
    push_up_front_legs()
    push_up_back_legs()
    finish_full_stand(angles)

    print("Finished standing up.")
    rgb_led_imp.blink_oke()

# fn to get the folding steps in order, every step is a name, the servos that move and how long the move takes
def get_rest_steps():
    front_knees = [FL_MOTOR_3, FR_MOTOR_3]
    back_knees = [BL_MOTOR_3, BR_MOTOR_3]
    if rest_order == "together":
        return [
            ("all lower legs", front_knees + back_knees, knee_move_time),
            ("all upper legs", FRONT_THIGHS + BACK_THIGHS, rest_move_time),
        ]
    if rest_order == "back_first":
        return [
            ("back lower legs", back_knees, knee_move_time),
            ("front lower legs", front_knees, knee_move_time),
            ("back upper legs", BACK_THIGHS, rest_move_time),
            ("front upper legs", FRONT_THIGHS, rest_move_time),
        ]
    return [
        ("front lower legs", front_knees, knee_move_time),
        ("front upper legs", FRONT_THIGHS, rest_move_time),
        ("back lower legs", back_knees, knee_move_time),
        ("back upper legs", BACK_THIGHS, rest_move_time),
    ]

# fn to go back to the rest pose from wherever the legs are now
def rest_down():
    print("Running rest down (" + rest_order + ")...")

    for name, indexes, duration in get_rest_steps():
        print("Folding " + name + "...")
        move_group(indexes, REST_ANGLES, duration)
        time.sleep(pause_time)

    # shoulders
    move_group(SHOULDERS, REST_ANGLES, shoulder_move_time)

    print("Finished resting.")
    rgb_led_imp.blink_oke()

# fn to move the upper legs to the stand angles with the current shifts
def apply_thigh_shift():
    angles = get_stand_angles()
    move_group(THIGHS, angles, tune_move_time)

# fn to print the stance numbers so they can be copied to the top of the script
def print_stance():
    angles = get_stand_angles()
    print("front_leg_forward_shift = " + str(front_leg_forward_shift) + ", back_leg_forward_shift = " + str(back_leg_forward_shift))
    print("Upper leg angles > FL(3) " + str(round(angles[FL_MOTOR_2], 1)) + ", FR(6) " + str(round(angles[FR_MOTOR_2], 1)) + ", BL(9) " + str(round(angles[BL_MOTOR_2], 1)) + ", BR(12) " + str(round(angles[BR_MOTOR_2], 1)))

# fn to tune the stance with typed commands while the robot stands
def tune_stance():
    global front_leg_forward_shift, back_leg_forward_shift
    print("Stance tuning : f / b = front legs forward / back, r / e = back legs forward / back, just Enter = finish")
    print_stance()
    while True:
        command = input("Tune > ").strip().lower()
        if command == "":
            break
        elif command == "f":
            front_leg_forward_shift = clamp_value(front_leg_forward_shift + tune_step, -max_leg_shift, max_leg_shift)
        elif command == "b":
            front_leg_forward_shift = clamp_value(front_leg_forward_shift - tune_step, -max_leg_shift, max_leg_shift)
        elif command == "r":
            back_leg_forward_shift = clamp_value(back_leg_forward_shift + tune_step, -max_leg_shift, max_leg_shift)
        elif command == "e":
            back_leg_forward_shift = clamp_value(back_leg_forward_shift - tune_step, -max_leg_shift, max_leg_shift)
        else:
            print("Unknown command : " + command)
            continue
        apply_thigh_shift()
        print_stance()
    print("Tuning finished, copy these values to the top of the script :")
    print_stance()

# fn to print the tilt a few times while standing
def print_tilt():
    for i in range(tilt_log_count):
        tilt = gyro_imp.get_pitch_roll()
        print("Tilt > " + str(tilt))
        time.sleep(0.5)

# fn to print the settings that are running
def print_settings():
    print("Settings > better_standing " + str(better_standing) + ", front_leg_forward_shift " + str(front_leg_forward_shift) + ", back_leg_forward_shift " + str(back_leg_forward_shift) + ", front_pre_reach_angle " + str(front_pre_reach_angle) + ", tune_stand " + str(tune_stand) + ", rest_order " + str(rest_order) + ", log_tilt " + str(log_tilt))

# fn to safely fold the legs and release all servos on exit (also useful when importing this module)
def shutdown_robot():
    global servos_used
    print("Script ended - stopping")
    if servos_used:
        try:
            rest_down()
        except (Exception, KeyboardInterrupt) as e:
            print("Could not return to rest : ", e)
        time.sleep(1)
        servo_driver_imp.cleanup_servos()
        time.sleep(1)
        rgb_led_imp.turn_off_strip()
        servos_used = False
    print("Finished")

# fn to run the script
def main():
    global servos_used
    try:
        print("Reworked full stand script started...")
        print_settings()

        if servo_driver_imp.kit is None:
            print("Servo driver is not ready, nothing will move.")
            return

        input("Put the robot in the rest pose, then press Enter to start > ")

        servos_used = True
        init_servo_ranges()
        stand_up_full()

        if tune_stand:
            tune_stance()

        if log_tilt:
            print_tilt()

        input("Standing. Press Enter to go back to rest > ")

    except KeyboardInterrupt:
        print("Keyboard interrupt detected - stopping script...")

    except Exception as e:
        print("Error happened : ", e)

    finally:
        shutdown_robot()

if __name__ == "__main__":
    main()

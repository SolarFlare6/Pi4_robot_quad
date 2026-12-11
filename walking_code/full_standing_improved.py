# imports
import servo_driver_imp
import rgb_led_imp
import time
import math

# mode variables
better_standing = False # True = standing set 2 (the better standing angles), False = standing set 1
front_leg_forward_shift = 6.0 # degrees the front upper legs are turned forward from the stand angles, about 1.8 cm of foot travel per 6 degrees
back_leg_forward_shift = 0.0 # degrees the back upper legs are turned forward from the stand angles, negative moves them back
tune_stand = False # True = after standing, tune the stance with typed commands and print the final angles to copy
raise_front_fraction = 0.4 # how far the front lower legs are extended during the first lift, 0 = still folded, 1 = fully extended (the back lower legs always go all the way)
back_assist_shift = 0.0 # degrees the back upper legs are turned forward while the front lower legs finish extending, moves weight onto the strong back legs, 0 = off
rest_order = "together" # how the legs fold when going to rest : together = all four legs at once so the body stays level, front_first = front legs first (the head dives), back_first = back legs first (the robot flips onto its back)
log_tilt = False # True prints pitch and roll from the gyro a few times while standing

if log_tilt:
    import gyro_imp

# servo indexes
FL_MOTOR_1 = 2  # front left shoulder
FL_MOTOR_2 = 3  # front left upper leg
FL_MOTOR_3 = 4  # front left lower leg

FR_MOTOR_1 = 5  # front right shoulder
FR_MOTOR_2 = 6  # front right upper leg
FR_MOTOR_3 = 7  # front right lower leg

BL_MOTOR_1 = 8   # back left shoulder
BL_MOTOR_2 = 9   # back left upper leg
BL_MOTOR_3 = 10  # back left lower leg

BR_MOTOR_1 = 11  # back right shoulder
BR_MOTOR_2 = 12  # back right upper leg
BR_MOTOR_3 = 13  # back right lower leg

SHOULDERS = [FL_MOTOR_1, FR_MOTOR_1, BL_MOTOR_1, BR_MOTOR_1] # shoulder motors
THIGHS = [FL_MOTOR_2, FR_MOTOR_2, BL_MOTOR_2, BR_MOTOR_2] # upper leg motors
KNEES = [FL_MOTOR_3, FR_MOTOR_3, BL_MOTOR_3, BR_MOTOR_3] # lower leg motors
FRONT_THIGHS = [FL_MOTOR_2, FR_MOTOR_2] # front upper leg motors
BACK_THIGHS = [BL_MOTOR_2, BR_MOTOR_2] # back upper leg motors
FRONT_KNEES = [FL_MOTOR_3, FR_MOTOR_3] # front lower leg motors
BACK_KNEES = [BL_MOTOR_3, BR_MOTOR_3] # back lower leg motors

# 1 = raising the angle turns the upper leg forward, -1 = lowering it does (the left legs rest at 180 and the right legs at 0, both pointing forward)
THIGH_FORWARD_DIRECTION = {FL_MOTOR_2: 1, FR_MOTOR_2: -1, BL_MOTOR_2: 1, BR_MOTOR_2: -1}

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

# movement timing
loop_dt = 0.02 # seconds between servo updates
shoulder_move_time = 1.0 # seconds to move a pair of shoulders
thigh_move_time = 2.5 # seconds to move a pair of upper legs
knee_move_time = 3.0 # seconds to move a pair of lower legs, the slowest because this is where the body is lifted
rest_move_time = 2.5 # seconds to move a pair of legs back to rest
pause_time = 0.5 # small delay between steps to reduce power draw in the moment
raise_time = 3.0 # seconds for the first lift where the back legs raise the body
front_finish_time = 4.0 # seconds for the front lower legs to finish extending, slow so the front motors are never rushed
assist_move_time = 1.0 # seconds to move the back upper legs for the assist and to put them back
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
        angles[index] = base[index] + THIGH_FORWARD_DIRECTION[index] * front_leg_forward_shift
    for index in BACK_THIGHS:
        angles[index] = base[index] + THIGH_FORWARD_DIRECTION[index] * back_leg_forward_shift
    return angles

# fn to write one servo directly through the driver kit
# the driver module prints on every call and cuts angles to whole degrees, both would make the movement rough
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
# targets is a dict of servo index and target angle, the time is real time so slow i2c writes do not stretch the move
def move_servos_smooth(targets, duration):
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

# fn to set the shoulders
def set_shoulders(angles):
    print("Running set shoulders fn...")

    # front shoulders
    move_group([FL_MOTOR_1, FR_MOTOR_1], angles, shoulder_move_time)
    time.sleep(pause_time)

    # back shoulders
    move_group([BL_MOTOR_1, BR_MOTOR_1], angles, shoulder_move_time)
    time.sleep(pause_time)

    print("Finished setting shoulders.")

# fn to set the upper legs
def set_thighs(angles, duration):
    print("Running set upper legs fn...")

    # front upper legs
    move_group([FL_MOTOR_2, FR_MOTOR_2], angles, duration)
    time.sleep(pause_time)

    # back upper legs
    move_group([BL_MOTOR_2, BR_MOTOR_2], angles, duration)
    time.sleep(pause_time)

    print("Finished setting upper legs.")

# fn to set the lower legs
def set_knees(angles, duration, front_first):
    print("Running set lower legs fn...")

    first_pair = [FL_MOTOR_3, FR_MOTOR_3]
    second_pair = [BL_MOTOR_3, BR_MOTOR_3]
    if not front_first:
        first_pair = [BL_MOTOR_3, BR_MOTOR_3]
        second_pair = [FL_MOTOR_3, FR_MOTOR_3]

    move_group(first_pair, angles, duration)
    time.sleep(pause_time)

    move_group(second_pair, angles, duration)
    time.sleep(pause_time)

    print("Finished setting lower legs.")

# fn to get an angle part of the way from where a servo is now to its stand angle
def fraction_target(index, stand_angle, fraction):
    start = current_angles[index]
    return start + (stand_angle - start) * fraction

# fn to raise the body with the back legs
# the back lower legs go all the way up, the front lower legs only part of the way so the front motors are not asked to lift the whole front at once
def raise_body(angles):
    print("Running raise body fn...")
    targets = {}
    for index in BACK_KNEES:
        targets[index] = angles[index]
    for index in FRONT_KNEES:
        targets[index] = fraction_target(index, angles[index], raise_front_fraction)
    move_servos_smooth(targets, raise_time)
    time.sleep(pause_time)
    print("Finished raising the body.")

# fn to finish extending the front lower legs once the body is already up
# if back_assist_shift is not 0 the back upper legs turn forward first so the weight sits on the back legs while the front legs extend
def finish_front_legs(angles):
    print("Running finish front legs fn...")
    if back_assist_shift != 0:
        assist = {}
        for index in BACK_THIGHS:
            assist[index] = angles[index] + THIGH_FORWARD_DIRECTION[index] * back_assist_shift
        move_servos_smooth(assist, assist_move_time)
        time.sleep(pause_time)

    move_group(FRONT_KNEES, angles, front_finish_time)
    time.sleep(pause_time)

    if back_assist_shift != 0:
        move_group(BACK_THIGHS, angles, assist_move_time)
        time.sleep(pause_time)
    print("Finished the front legs.")

# fn to stand up on all legs without help
# shoulders first, then the upper legs, then the back legs raise the body and the front legs finish extending last
def stand_up_full():
    print("Running improved stand up with all legs...")
    angles = get_stand_angles()

    set_shoulders(angles)
    set_thighs(angles, thigh_move_time)
    raise_body(angles)
    finish_front_legs(angles)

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
# the order is set by rest_order, folding the front first keeps the front down so the robot cannot tip over backward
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
    print("Settings > better_standing " + str(better_standing) + ", front_leg_forward_shift " + str(front_leg_forward_shift) + ", back_leg_forward_shift " + str(back_leg_forward_shift) + ", tune_stand " + str(tune_stand) + ", raise_front_fraction " + str(raise_front_fraction) + ", back_assist_shift " + str(back_assist_shift) + ", rest_order " + str(rest_order) + ", log_tilt " + str(log_tilt))

# fn to run the script
def main():
    global servos_used
    try:
        print("Full stand script started...")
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
        print("Finished")

if __name__ == "__main__":
    main()
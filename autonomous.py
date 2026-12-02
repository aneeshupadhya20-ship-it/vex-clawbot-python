# ---------------------------------------------------------------
# Project:   BAE Clawbot Autonomous (v5, three line trackers)
# Language:  VEXcode V5 Python
# What it does:
#   1. Calibrates the inertial sensor
#   2. Backs into the wall until both bumpers are pressed
#   3. Follows the tape with three line trackers (the center one
#      rides on top of the tape)
#      - If all three lose the tape, it turns toward the side it
#        last saw the tape on
#      - If that doesn't work, it backs up along the path it drove
#        to the last spot it saw the tape, then goes slower for a bit
#   4. Stops at the X before the center bar using the distance
#      sensor (the inertial sensor tells it when to start checking)
#
# Ports: left drive 9, right drive 1, lift 11, claw 12,
#        inertial 10, distance 20, bumpers F and H,
#        line trackers: left G, center B, right E
#
# Sensor placement: all three trackers sit side by side across the
# front of the robot, a few inches ahead of the gray powered wheels
# and about 1/8" above the mat. Start the robot with the center
# tracker over the tape.
#
# Before running, set SENSOR_TEST_MODE = True to see each tracker's
# mat and tape readings, then put them in the lists below.
# ---------------------------------------------------------------

from vex import *

brain = Brain()

# ---------------- DEVICES ----------------
left_motor  = Motor(Ports.PORT9,  GearSetting.RATIO_18_1, False)   # left drive, flip True/False if it spins backward
right_motor = Motor(Ports.PORT1,  GearSetting.RATIO_18_1, True)    # right drive, flip True/False if it spins backward
arm_motor   = Motor(Ports.PORT11, GearSetting.RATIO_18_1, False)   # lift motor
claw_motor  = Motor(Ports.PORT12, GearSetting.RATIO_18_1, False)

inertial_sensor = Inertial(Ports.PORT10)
distance_sensor = Distance(Ports.PORT20)
line_left       = Line(brain.three_wire_port.g)
line_center     = Line(brain.three_wire_port.b)
line_right      = Line(brain.three_wire_port.e)
bumper_1        = Bumper(brain.three_wire_port.f)
bumper_2        = Bumper(brain.three_wire_port.h)

# ---------------- SETTINGS (tune these on the field) ----------------
SENSOR_TEST_MODE = False   # True = just show live sensor readings on the brain screen

# Line trackers, in the order [left, center, right]
MAT_READING      = [15, 15, 15]   # tune: what each tracker reads over the black mat (%)
TAPE_READING     = [95, 95, 95]   # tune: what each tracker reads over the white tape (%)
ON_TAPE          = 0.5            # a tracker counts as on the tape once it's past halfway between mat and tape
TURN_FLIP        = 1              # change to -1 if it steers away from the tape

# Line following
FOLLOW_SPEED     = 15      # base speed (%) while following the line
TURN_GAIN        = 6       # how hard it steers. Lower it if it overcorrects, raise it if it drifts off
MAX_TURN         = 8       # max steering correction (%)
SEARCH_TURN      = 8       # how much (%) it turns toward the last side it saw the tape when all three lose it
RIGHT_TRIM       = 1.0     # go below 1 to slow the right side if the robot pulls right

# Getting back on the line after losing it
WHEEL_DIAMETER_IN = 4      # size of the powered wheels in inches
LOST_DIST_IN     = 4       # back up if no tracker sees the tape for this many inches
TRAIL_STEP_IN    = 0.5     # how often it saves its position along the path (inches)
RECOVER_SPEED    = 20      # speed (%) while backing up along its path
CAREFUL_SPEED    = 10      # speed (%) while searching and right after getting back on the line
CAREFUL_DIST_IN  = 12      # how far to drive at careful speed after getting back on the line
MAX_RECOVERIES   = 5       # stops completely after this many tries

# Stopping at the X
STOP_DISTANCE_IN = 6       # tune: how many inches from the bar the X is
SLOW_ZONE_IN     = 12      # start slowing down this many inches before the stop point
ARM_TURN_DEG     = 60      # the robot has to turn at least this much (the curve up)...
ARM_STRAIGHT_DEG = 20      # ...then get back within this many degrees of straight before the stop turns on

# Wall backup and timeouts
BACKUP_SPEED     = 25      # speed (%) while backing into the wall
BACKUP_TIMEOUT   = 5       # seconds before it gives up if the bumpers never hit
SQUARE_TIMEOUT   = 1       # seconds to keep pushing after one bumper hits, waiting for the other
AUTON_TIMEOUT    = 120     # seconds before the whole run stops no matter what

DEG_PER_INCH = 360 / (WHEEL_DIAMETER_IN * 3.14159)


# ---------------- HELPERS ----------------
def clamp(value, low, high):
    return max(low, min(high, value))


def drive(left_pct, right_pct):
    left_motor.spin(FORWARD, left_pct, PERCENT)
    right_motor.spin(FORWARD, right_pct * RIGHT_TRIM, PERCENT)


def stop_drive():
    left_motor.stop(BRAKE)
    right_motor.stop(BRAKE)


def show(row, text):
    brain.screen.clear_row(row)
    brain.screen.set_cursor(row, 1)
    brain.screen.print(text)


def elapsed(start):
    return brain.timer.time(SECONDS) - start


def wheel_positions():
    return (left_motor.position(DEGREES), right_motor.position(DEGREES))


def inches_between(start, end):
    # average distance both wheels traveled between two saved positions
    travelled = ((end[0] - start[0]) + (end[1] - start[1])) / 2
    return abs(travelled) / DEG_PER_INCH


def read_lines():
    # gives back the raw readings and how much each tracker sees tape (0 = mat, 1 = tape)
    raw = [line_left.reflectivity(PERCENT),
           line_center.reflectivity(PERCENT),
           line_right.reflectivity(PERCENT)]
    amount = []
    for i in range(3):
        span = TAPE_READING[i] - MAT_READING[i]
        amount.append(clamp((raw[i] - MAT_READING[i]) / span, 0, 1))
    return raw, amount


def line_position(amount):
    # where the tape is under the robot: -1 = under the left tracker,
    # 0 = under the center, +1 = under the right.
    # None means no tracker sees the tape
    if max(amount) < ON_TAPE:
        return None
    total = amount[0] + amount[1] + amount[2]
    return (amount[2] - amount[0]) / total


# ---------------- STEPS ----------------
def calibrate_inertial():
    show(1, "Calibrating, keep robot still")
    inertial_sensor.calibrate()
    while inertial_sensor.is_calibrating():
        wait(50, MSEC)
    show(1, "Inertial calibrated")


def back_into_wall(run_start):
    show(2, "Backing into wall")
    backup_start = brain.timer.time(SECONDS)
    drive(-BACKUP_SPEED, -BACKUP_SPEED)

    # back up until either bumper touches the wall
    while not (bumper_1.pressing() or bumper_2.pressing()):
        if elapsed(backup_start) > BACKUP_TIMEOUT or elapsed(run_start) > AUTON_TIMEOUT:
            break
        wait(10, MSEC)

    # keep pushing until both bumpers are pressed so the robot is square to the wall
    square_start = brain.timer.time(SECONDS)
    while not (bumper_1.pressing() and bumper_2.pressing()):
        if elapsed(square_start) > SQUARE_TIMEOUT:
            break
        wait(10, MSEC)

    wait(200, MSEC)
    stop_drive()
    wait(300, MSEC)
    # being square to the wall gives a known heading, so call it 0 degrees
    inertial_sensor.set_rotation(0, DEGREES)


def move_wheels_to(target, run_start):
    # turns both wheels back to a saved position at the same time.
    # The speeds are scaled so both wheels finish together, which keeps
    # the robot on the same path it drove going forward
    left_now, right_now = wheel_positions()
    left_change = target[0] - left_now
    right_change = target[1] - right_now
    biggest = max(abs(left_change), abs(right_change))
    if biggest < 2:
        return

    left_motor.set_velocity(max(2, RECOVER_SPEED * abs(left_change) / biggest), PERCENT)
    right_motor.set_velocity(max(2, RECOVER_SPEED * abs(right_change) / biggest), PERCENT)
    left_motor.spin_to_position(target[0], DEGREES, wait=False)
    right_motor.spin_to_position(target[1], DEGREES, wait=False)

    move_start = brain.timer.time(SECONDS)
    while not (left_motor.is_done() and right_motor.is_done()):
        if elapsed(move_start) > 2 or elapsed(run_start) > AUTON_TIMEOUT:
            break
        wait(10, MSEC)


def retrace(trail, run_start):
    # backs up through the saved path, newest point first,
    # until the robot is back where it last saw the tape
    stop_drive()
    wait(100, MSEC)
    for point in reversed(trail):
        move_wheels_to(point, run_start)
    stop_drive()
    wait(200, MSEC)


def follow_line_to_bar(run_start):
    show(2, "Following line")
    seen_turn = False
    stop_armed = False
    loop_count = 0
    recoveries = 0

    checkpoint = wheel_positions()   # last spot a tracker saw the tape
    trail = [checkpoint]             # path driven since that spot
    last_position = 0                # which side the tape was on the last time it saw it
    careful_start = None             # where slow mode started after getting back on the line

    while elapsed(run_start) < AUTON_TIMEOUT:
        rotation = abs(inertial_sensor.rotation(DEGREES))

        # the distance sensor only turns on after the robot has gone through the
        # curve and straightened out on the top section facing the bar
        if rotation > ARM_TURN_DEG:
            seen_turn = True
        if seen_turn and rotation < ARM_STRAIGHT_DEG:
            stop_armed = True

        raw, amount = read_lines()
        position = line_position(amount)
        now = wheel_positions()
        speed = FOLLOW_SPEED

        if position is not None:
            # at least one tracker sees the tape, so steer toward it
            checkpoint = now
            trail = [checkpoint]
            last_position = position
            turn = clamp(TURN_GAIN * position * TURN_FLIP, -MAX_TURN, MAX_TURN)
        else:
            # all three are on the mat, so search and then back up if needed
            if inches_between(trail[-1], now) >= TRAIL_STEP_IN:
                trail.append(now)
            if inches_between(checkpoint, now) > LOST_DIST_IN:
                recoveries += 1
                show(5, "Recoveries: " + str(recoveries))
                if recoveries > MAX_RECOVERIES:
                    show(2, "Lost line too many times")
                    break
                show(2, "Lost line, backing up")
                retrace(trail, run_start)
                checkpoint = wheel_positions()
                trail = [checkpoint]
                careful_start = checkpoint
                show(2, "Following line (careful)")
                continue
            # turn toward the side the tape was on last
            search_side = -1 if last_position < 0 else 1
            turn = SEARCH_TURN * search_side * TURN_FLIP
            speed = CAREFUL_SPEED

        # slow mode right after getting back on the line
        if careful_start is not None:
            if inches_between(careful_start, now) < CAREFUL_DIST_IN:
                speed = min(speed, CAREFUL_SPEED)
            else:
                careful_start = None
                show(2, "Following line")

        # stop at the X
        if stop_armed and distance_sensor.is_object_detected():
            dist = distance_sensor.object_distance(INCHES)
            if dist <= STOP_DISTANCE_IN:
                break
            if dist <= STOP_DISTANCE_IN + SLOW_ZONE_IN:
                speed = min(speed, FOLLOW_SPEED * 0.5)   # slow down to stop in the right spot

        drive(speed + turn, speed - turn)

        loop_count += 1
        if loop_count % 20 == 0:   # update the screen about every 200 ms
            show(3, "L:" + str(raw[0]) + " C:" + str(raw[1]) + " R:" + str(raw[2]))
            show(4, "Rot:" + str(round(rotation)) + " Arm:" + str(stop_armed))

        wait(10, MSEC)

    stop_drive()
    show(2, "Stopped")


def sensor_test():
    while True:
        show(1, "Line L (G): " + str(line_left.reflectivity(PERCENT)))
        show(2, "Line C (B): " + str(line_center.reflectivity(PERCENT)))
        show(3, "Line R (E): " + str(line_right.reflectivity(PERCENT)))
        show(4, "Dist in: " + str(round(distance_sensor.object_distance(INCHES), 1)))
        show(5, "Bumper F: " + str(bumper_1.pressing()) + "  H: " + str(bumper_2.pressing()))
        show(6, "Rotation: " + str(round(inertial_sensor.rotation(DEGREES), 1)))
        wait(100, MSEC)


# ---------------- MAIN ----------------
left_motor.set_stopping(BRAKE)
right_motor.set_stopping(BRAKE)
arm_motor.set_stopping(HOLD)
claw_motor.set_stopping(HOLD)
arm_motor.stop()     # lock the arm in place for the whole run
claw_motor.stop()    # lock the claw in place for the whole run
brain.screen.clear_screen()
show(7, "AUTON v5")

if SENSOR_TEST_MODE:
    calibrate_inertial()
    sensor_test()
else:
    run_start = brain.timer.time(SECONDS)
    calibrate_inertial()
    back_into_wall(run_start)
    follow_line_to_bar(run_start)
    show(6, "DONE")

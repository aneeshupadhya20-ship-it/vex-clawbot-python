# ---------------------------------------------------------------
# Project:   BAE Clawbot Driver Control
# Language:  VEXcode V5 Python
# Controls:  Left stick up/down = drive forward and back
#            Right stick left/right = turn
#            L1 / L2 = arm up and down
#            R1 / R2 = claw open and close
#            A = slow mode (half speed), B = full speed
#
# This is a cleaned up version of another team's code. It adds a
# joystick deadband, a brake on the drive, and a claw torque limit.
# Check every port on the brain's Devices screen.
# ---------------------------------------------------------------

from vex import *

brain = Brain()
controller_1 = Controller(PRIMARY)

# ---------------- DEVICES (check the ports) ----------------
left_motor  = Motor(Ports.PORT9,  GearSetting.RATIO_18_1, False)   # check this port
right_motor = Motor(Ports.PORT1,  GearSetting.RATIO_18_1, True)    # check this port
arm_motor   = Motor(Ports.PORT11, GearSetting.RATIO_18_1, False)   # check this port
claw_motor  = Motor(Ports.PORT12, GearSetting.RATIO_18_1, False)   # check this port

# ---------------- SETTINGS ----------------
DEADBAND        = 5     # ignores tiny stick movements so the robot doesn't creep
SLOW_MULTIPLIER = 0.5   # how fast the robot goes in slow mode
ARM_SPEED       = 60    # %
CLAW_SPEED      = 30    # %
CLAW_TORQUE     = 40    # max squeeze %. Raise it if the cups slip, lower it if they get crushed

speed_multiplier = 1.0


# ---------------- HELPERS ----------------
def apply_deadband(value):
    if abs(value) < DEADBAND:
        return 0
    return value


def clamp(value):
    return max(-100, min(100, value))


# ---------------- BUTTON CALLBACKS ----------------
def arm_up():
    arm_motor.spin(FORWARD)
    while controller_1.buttonL1.pressing():
        wait(5, MSEC)
    arm_motor.stop()


def arm_down():
    arm_motor.spin(REVERSE)
    while controller_1.buttonL2.pressing():
        wait(5, MSEC)
    arm_motor.stop()


def claw_open():
    claw_motor.spin(REVERSE)
    while controller_1.buttonR1.pressing():
        wait(5, MSEC)
    claw_motor.stop()


def claw_close():
    claw_motor.spin(FORWARD)
    while controller_1.buttonR2.pressing():
        wait(5, MSEC)
    claw_motor.stop()


def slow_mode():
    global speed_multiplier
    speed_multiplier = SLOW_MULTIPLIER


def full_speed():
    global speed_multiplier
    speed_multiplier = 1.0


controller_1.buttonL1.pressed(arm_up)
controller_1.buttonL2.pressed(arm_down)
controller_1.buttonR1.pressed(claw_open)
controller_1.buttonR2.pressed(claw_close)
controller_1.buttonA.pressed(slow_mode)
controller_1.buttonB.pressed(full_speed)
wait(15, MSEC)

# ---------------- MOTOR SETUP ----------------
left_motor.set_stopping(BRAKE)    # brake so the robot doesn't roll when we switch controllers
right_motor.set_stopping(BRAKE)
arm_motor.set_stopping(HOLD)
claw_motor.set_stopping(HOLD)
arm_motor.set_velocity(ARM_SPEED, PERCENT)
claw_motor.set_velocity(CLAW_SPEED, PERCENT)
claw_motor.set_max_torque(CLAW_TORQUE, PERCENT)

# ---------------- MAIN LOOP ----------------
# Left stick drives forward and back, right stick turns
while True:
    forward = apply_deadband(controller_1.axis3.position())   # left stick up/down
    turn    = apply_deadband(controller_1.axis1.position())   # right stick left/right

    left_speed  = clamp((forward + turn) * speed_multiplier)
    right_speed = clamp((forward - turn) * speed_multiplier)

    if left_speed == 0 and right_speed == 0:
        left_motor.stop()
        right_motor.stop()
    else:
        left_motor.spin(FORWARD, left_speed, PERCENT)
        right_motor.spin(FORWARD, right_speed, PERCENT)

    wait(10, MSEC)

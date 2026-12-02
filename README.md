# VEX Clawbot (Python)

Python code for our team's VEX V5 Clawbot from my engineering class. The robot had to pick up balls and place them in different sized containers, with the smaller containers being worth more. The code is written in VEXcode V5 Python.

## Files
- `driver.py`: controller code for driving the robot. The left stick drives, the right stick turns, L1/L2 move the arm, and R1/R2 open and close the claw. A is slow mode and B is full speed. It's a cleaned up version of another team's code that adds a joystick deadband, a drive brake, and a claw torque limit.
- `autonomous.py`: the autonomous program. It uses an inertial sensor, a distance sensor, bumpers, and three line trackers.

## How the autonomous works
1. Calibrates the inertial sensor.
2. Backs into the wall until both bumpers are pressed so it starts square.
3. Follows the tape using three line trackers. If it loses the tape, it turns toward the side it last saw it on. If that doesn't work, it backs up along its path to the last spot it saw the tape.
4. Stops at the X in front of the center bar using the distance sensor.

## My part
I helped with both the mechanical build and the coding on our team (team "The Winners").

## How it went
The robot followed the line, but it didn't always make it all the way to the end. If I kept working on it, I would retune the line tracker readings and the steering settings on the real field.

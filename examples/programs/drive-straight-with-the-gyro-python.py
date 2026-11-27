# Drive 100 cm straight with the gyro. Advanced Driving Base: motors A and E.
# Set the yaw angle to 0 at the start, then steer against the yaw angle: if the robot
# turns 2 degrees to one side, steer 5 the other way.
from hub import motion_sensor, port
import motor
import motor_pair
import runloop

DISTANCE_CM = 100
CM_PER_ROTATION = 27.6  # how far the robot goes for one turn of the wheels
SPEED = 420  # degrees per second
GAIN = 2.5  # steering for each degree of yaw


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.E)
    motion_sensor.reset_yaw(0)
    motor.reset_relative_position(port.A, 0)
    target = DISTANCE_CM / CM_PER_ROTATION * 360
    while abs(motor.relative_position(port.A)) < target:
        yaw = motion_sensor.tilt_angles()[0] / 10
        motor_pair.move(motor_pair.PAIR_1, int(-GAIN * yaw), velocity=SPEED)
        await runloop.sleep_ms(10)
    motor_pair.stop(motor_pair.PAIR_1)


runloop.run(main())

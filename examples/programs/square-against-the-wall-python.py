# Back slowly into the wall for a moment so the robot sits square against it, then set
# the yaw angle to 0 and drive 30 cm out. Advanced Driving Base: motors A and E.
from hub import motion_sensor, port
import motor_pair
import runloop


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.E)
    motor_pair.move(motor_pair.PAIR_1, 0, velocity=-200)
    await runloop.sleep_ms(1500)
    motor_pair.stop(motor_pair.PAIR_1)
    motion_sensor.reset_yaw(0)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, int(30 / 27.6 * 360), 0, velocity=420)


runloop.run(main())

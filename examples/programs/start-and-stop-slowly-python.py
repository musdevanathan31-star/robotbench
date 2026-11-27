# Drive 60 cm, speeding up and slowing down gently so the wheels don't slip.
# acceleration and deceleration are in degrees per second, per second. The default is
# 1000; 400 takes about a second to reach full speed. Advanced Driving Base: motors A and E.
from hub import port
import motor_pair
import runloop


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.E)
    degrees = int(60 / 27.6 * 360)
    await motor_pair.move_for_degrees(
        motor_pair.PAIR_1, degrees, 0, velocity=420, acceleration=400, deceleration=400
    )


runloop.run(main())

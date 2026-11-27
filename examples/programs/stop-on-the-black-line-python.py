# Drive forward until the color sensor on port B sees black, then stop.
# Advanced Driving Base: motors A and E, color sensor B (front left).
from hub import port
import color
import color_sensor
import motor_pair
import runloop


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.E)
    motor_pair.move(motor_pair.PAIR_1, 0, velocity=260)
    while color_sensor.color(port.B) != color.BLACK:
        await runloop.sleep_ms(10)
    motor_pair.stop(motor_pair.PAIR_1)


runloop.run(main())

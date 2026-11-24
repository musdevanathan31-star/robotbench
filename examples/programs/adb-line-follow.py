# Follow the left edge of a black line with the color sensor on port B.
# Advanced Driving Base: motors A left, E right; color sensor B (front left). Proportional steering on reflected light.
from hub import port
import color_sensor
import motor_pair
import runloop

TARGET = 50  # reflection halfway between the black line and the white mat
GAIN = 3.0  # higher than on a compact base: the sensor sits far ahead of the wheels
SPEED = 150  # deg/s


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.E)
    while True:
        error = color_sensor.reflection(port.B) - TARGET
        motor_pair.move(motor_pair.PAIR_1, int(GAIN * error), velocity=SPEED)
        await runloop.sleep_ms(10)


runloop.run(main())

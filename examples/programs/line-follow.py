# Follow the left edge of a black line with the color sensor on port C.
# Motors: A left, B right. Proportional steering on reflected light.
from hub import port
import color_sensor
import motor_pair
import runloop

TARGET = 50  # reflection halfway between the black line and the white mat
GAIN = 1.2
SPEED = 250  # deg/s


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)
    while True:
        error = color_sensor.reflection(port.C) - TARGET
        motor_pair.move(motor_pair.PAIR_1, int(GAIN * error), velocity=SPEED)
        await runloop.sleep_ms(10)


runloop.run(main())

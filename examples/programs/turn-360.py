from hub import port
import motor
import runloop


async def main():
    await motor.run_for_degrees(port.A, 360, 500)


runloop.run(main())

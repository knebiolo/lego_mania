#!/usr/bin/env pybricks-micropython
"""Identify the connected EV3 sensors, then test the motors.

Run this with bare motors: nothing may be attached to their outputs.
Requires LEGO EV3 MicroPython v2.0.
"""

from pybricks.ev3devices import (
    ColorSensor,
    GyroSensor,
    InfraredSensor,
    Motor,
    TouchSensor,
    UltrasonicSensor,
)
from pybricks.hubs import EV3Brick
from pybricks.parameters import Button, Port, Stop
from pybricks.tools import StopWatch, wait

# The program cannot tell a Large Motor from a Medium Motor.
MOTORS = [("A", Port.A), ("B", Port.B), ("C", Port.C), ("D", Port.D)]
SENSOR_PORTS = [("S1", Port.S1), ("S2", Port.S2), ("S3", Port.S3), ("S4", Port.S4)]

# Each sensor type, with a function that returns its current reading.
# The infrared reading is (distance in %, remote buttons pressed on channel 1).
SENSOR_TYPES = [
    ("Touch", TouchSensor, lambda s: s.pressed()),
    ("Color", ColorSensor, lambda s: s.reflection()),
    ("Infrared", InfraredSensor, lambda s: (s.distance(), s.buttons(1))),
    ("Ultrason", UltrasonicSensor, lambda s: s.distance()),
    ("Gyro", GyroSensor, lambda s: s.angle()),
]

TEST_SPEED = 180  # deg/s
TEST_TIME = 2000  # ms
MIN_ROTATION = 180  # deg; nominal rotation is 360, less acceleration time

ev3 = EV3Brick()


def show(text):
    """Write a line to both the brick screen and the VS Code console."""
    ev3.screen.print(text)
    print(text)


def wait_for_center():
    """Wait for a complete press and release of the center button."""
    while Button.CENTER not in ev3.buttons.pressed():
        wait(20)
    while ev3.buttons.pressed():
        wait(20)


def identify(port):
    """Return (name, sensor, read function), or None if nothing is recognized."""
    for name, sensor_class, read in SENSOR_TYPES:
        try:
            return name, sensor_class(port), read
        except OSError:
            pass
    return None


def check_sensors():
    """Show live readings from every sensor until center is pressed."""
    found = []
    for label, port in SENSOR_PORTS:
        result = identify(port)
        if result is None:
            print("{}: none".format(label))
        else:
            name, sensor, read = result
            print("{}: {}".format(label, name))
            found.append((label, name, sensor, read))

    timer = StopWatch()
    while Button.CENTER not in ev3.buttons.pressed():
        ev3.screen.clear()
        ev3.screen.print("Center = next")
        if not found:
            ev3.screen.print("No sensors")
        log = timer.time() > 1000
        for label, name, sensor, read in found:
            try:
                value = read(sensor)
            except OSError:
                value = "unplugged"
            line = "{} {} {}".format(label, name, value)
            ev3.screen.print(line)
            if log:
                print(line)
        if log:
            timer.reset()
        wait(200)
    while ev3.buttons.pressed():
        wait(20)


def read_port_file(index, name):
    """Read one attribute of a port from the EV3's Linux system."""
    with open("/sys/class/lego-port/port{}/{}".format(index, name)) as f:
        return f.read().strip()


def print_port_status():
    """Print what the operating system detects on each port."""
    print("--- Port status")
    for index in range(16):
        try:
            address = read_port_file(index, "address")
            mode = read_port_file(index, "mode")
            status = read_port_file(index, "status")
        except OSError:
            continue
        print("{}: mode={} status={}".format(address, mode, status))
    print("---")


def check_motor(label, port):
    """Turn one motor both ways and check that its angle changes."""
    try:
        motor = Motor(port)
    except OSError:
        show(label + " not detected")
        return

    passed = True
    for speed in (TEST_SPEED, -TEST_SPEED):
        motor.reset_angle(0)
        motor.run_time(speed, TEST_TIME, then=Stop.COAST)
        angle = motor.angle()
        print("{}: {} deg at {} deg/s".format(label, angle, speed))
        if abs(angle) < MIN_ROTATION or angle * speed < 0:
            passed = False
    show(label + (" OK" if passed else " FAIL"))


print("Battery: {} mV".format(ev3.battery.voltage()))
print_port_status()
ev3.speaker.beep()
check_sensors()

ev3.screen.clear()
show("Motors will turn")
show("Center = start")
wait_for_center()
for motor_label, motor_port in MOTORS:
    check_motor(motor_label, motor_port)

ev3.speaker.beep()
show("Center = exit")
wait_for_center()

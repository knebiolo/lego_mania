#!/usr/bin/env pybricks-micropython
"""Home the two gear selectors, then shift N-1-2-3-4 from the brick buttons.

Up and down shift, center starts and stops the drive motor.
Requires LEGO EV3 MicroPython v2.0.
"""

from pybricks.ev3devices import Motor, TouchSensor
from pybricks.hubs import EV3Brick
from pybricks.parameters import Button, Color, Port
from pybricks.tools import StopWatch, wait

# UNVERIFIED: selector angles from home, in degrees. Measure them on the bench
# with the rotary catch, driving ring, and clutch gears before using a gearbox.
NEUTRAL = 0
LOW = -90
HIGH = 90

# Gear: (stage 1 position, stage 2 position). See the transmission
# specification, candidate B. Gear 0 is neutral.
GEARS = [
    (NEUTRAL, NEUTRAL),
    (LOW, LOW),
    (HIGH, LOW),
    (LOW, HIGH),
    (HIGH, HIGH),
]

HOME_SPEED = 90  # deg/s
HOME_TIMEOUT = 6000  # ms; one full turn takes 4000
SELECT_SPEED = 360  # deg/s
SELECT_TIMEOUT = 2000  # ms
TOLERANCE = 5  # deg

DRIVE_SPEED = 300  # deg/s
DRIVE_SHIFT_SPEED = 60  # deg/s; slow rotation helps the clutch teeth align


class ShiftError(Exception):
    pass


class Selector:
    """One shift motor and the touch sensor that marks its home position."""

    def __init__(self, name, motor_port, sensor_port):
        self.name = name
        self.motor = Motor(motor_port)
        self.sensor = TouchSensor(sensor_port)
        self.position = None

    def run_until(self, speed, pressed):
        """Turn until the sensor reaches the requested state."""
        timer = StopWatch()
        self.motor.run(speed)
        while self.sensor.pressed() != pressed:
            if timer.time() > HOME_TIMEOUT:
                self.motor.stop()
                raise ShiftError(self.name + " no home")
            wait(5)
        self.motor.hold()

    def home(self):
        """Find the edge of the home switch, always approaching forward."""
        if self.sensor.pressed():
            self.run_until(-HOME_SPEED, False)
        self.run_until(HOME_SPEED, True)
        self.motor.reset_angle(0)
        self.position = None
        self.move(NEUTRAL)

    def move(self, position):
        """Move to a position, or raise ShiftError if it is not reached."""
        if position == self.position:
            return
        self.position = None
        timer = StopWatch()
        self.motor.run_target(SELECT_SPEED, position, wait=False)
        while abs(self.motor.angle() - position) > TOLERANCE:
            if timer.time() > SELECT_TIMEOUT:
                self.motor.stop()
                raise ShiftError(self.name + " jammed")
            wait(5)
        self.position = position


class Gearbox:
    def __init__(self, drive, stage1, stage2):
        self.drive = drive
        self.stage1 = stage1
        self.stage2 = stage2
        self.gear = 0
        self.driving = False

    def home(self):
        self.drive.stop()
        self.stage1.home()
        self.stage2.home()

    def shift(self, gear):
        """Shift with the drive slowed, then restore the drive speed."""
        position1, position2 = GEARS[gear]
        if self.driving:
            self.drive.run(DRIVE_SHIFT_SPEED)
        if position2 != self.stage2.position:
            # Disconnect stage 1 so that stage 2 changes without drive load.
            self.stage1.move(NEUTRAL)
            self.stage2.move(position2)
        self.stage1.move(position1)
        self.gear = gear
        if self.driving:
            self.drive.run(DRIVE_SPEED)

    def toggle_drive(self):
        self.driving = not self.driving
        if self.driving:
            self.drive.run(DRIVE_SPEED)
        else:
            self.drive.stop()

    def stop(self):
        self.driving = False
        self.drive.stop()
        self.stage1.motor.stop()
        self.stage2.motor.stop()


ev3 = EV3Brick()


def show(*lines):
    ev3.screen.clear()
    for line in lines:
        ev3.screen.print(line)
        print(line)


def show_gear(gearbox):
    show(
        "Gear: " + ("N" if gearbox.gear == 0 else str(gearbox.gear)),
        "Drive: " + ("ON" if gearbox.driving else "off"),
        "Up/down = shift",
        "Center = drive",
    )


def wait_for_button():
    """Return one pressed button after every button has been released."""
    while True:
        pressed = ev3.buttons.pressed()
        if pressed:
            while ev3.buttons.pressed():
                wait(10)
            return pressed[0]
        wait(10)


def run(gearbox):
    show("Homing...", "Stage 1: S1", "Stage 2: S2")
    gearbox.home()
    ev3.speaker.beep()
    while True:
        show_gear(gearbox)
        button = wait_for_button()
        if button == Button.UP and gearbox.gear < len(GEARS) - 1:
            gearbox.shift(gearbox.gear + 1)
        elif button == Button.DOWN and gearbox.gear > 0:
            gearbox.shift(gearbox.gear - 1)
        elif button == Button.CENTER:
            gearbox.toggle_drive()


def main():
    try:
        gearbox = Gearbox(
            Motor(Port.A),
            Selector("Stage 1", Port.B, Port.S1),
            Selector("Stage 2", Port.C, Port.S2),
        )
    except OSError:
        ev3.light.on(Color.RED)
        show("Check cables:", "motors A B C", "touch S1 S2", "then restart EV3")
        wait(10000)
        return

    try:
        run(gearbox)
    except ShiftError as error:
        gearbox.stop()
        ev3.light.on(Color.RED)
        ev3.speaker.beep(200, 500)
        show("STOPPED", str(error))
        wait(10000)


main()

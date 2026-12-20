# EV3 hardware check

Identifies each connected sensor, shows live readings, and tests the motor on each port. It drives the motors, so run it with **nothing attached to their outputs**.

## Wiring

| Port | Device |
| --- | --- |
| A | Large Motor: drive |
| B | Medium Motor: stage 1 shift |
| C | Large Motor: stage 2 shift |
| D | Reserved for steering; reports `not detected` when empty |
| S1 to S4 | Any EV3 sensors |

## Running

1. Flash the EV3 MicroPython v2.0 image to a 4 GB to 32 GB microSD card. This erases the card.
2. With the brick off, insert the card, then turn it on and wait for the green light. LEGO's original firmware stays on the brick; remove the card to return to it.
3. Connect the brick by USB.
4. In VS Code, open **this folder by itself**, not the whole repository. The extension downloads the entire open folder to the brick.
5. Press F5 and connect to the brick when asked.
6. Check each sensor, then press the center button to move on to the motors. To test another group of sensors, run the program again.

The VS Code output also lists what the operating system detects on each port, for diagnosing a motor that is plugged in but not detected. The program cannot tell a Large Motor from a Medium Motor.

Infrared sensors show distance and any remote buttons pressed on channel 1.

If a motor is plugged in but not detected, turn the brick off, connect the motor, and start it again. On 2026-12-19 ports B and D missed motors until the brick was restarted with them connected.

Record the results in `parts/inventory.csv`.

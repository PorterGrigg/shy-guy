# Hardware pin and servo signal map

This is the current hardware assignment for the Teensy 4.1 demo. It supersedes
the earlier provisional mapping that used D2 for the button and D3-D6 for the
servos.

| Function | Teensy pin | Notes |
| --- | --- | --- |
| Joint 1 servo signal | D2 | Servo signal only; servo power comes from the external 5 V supply |
| Joint 2 servo signal | D3 | Servo signal only |
| Joint 3 servo signal | D4 | Servo signal only |
| Joint 4 servo signal | D5 | Servo signal only |
| Demo pushbutton | D6 | Momentary button from D6 to GND; firmware uses `INPUT_PULLUP`, so pressed reads LOW |

The four servos use an external 5 V supply with supply ground tied to Teensy
ground. Do not power the servos from a Teensy I/O pin.

## Confirmed servo pulse endpoints

The user-provided and tested sketch calls `Servo.attach(pin, 500, 2500)` and
commands `write(0)` / `write(180)`. For this project, record:

| Servo shaft command | Pulse width |
| --- | ---: |
| 0° | 500 µs |
| 180° | 2500 µs |

This confirms the commanded servo pulse mapping. The Teensy still receives no
shaft-angle feedback. The robot's DH q limits, whether each mounted joint is
reversed relative to the servo shaft, and the physical home pose must still be
recorded before demo motion is enabled.

The pin constants are in `firmware/src/DemoStateMachine.h` and
`firmware/src/ServoConfig.h`. See also the [upload workflow](UPLOAD-WORKFLOW.md)
and [Monday verification checklist](Monday%20verification%20checklist.md).

The standalone [direct-angle console](../firmware/joint_angle_console/README.md)
uses the same D2-D5 servo order and 500–2500 µs endpoints.

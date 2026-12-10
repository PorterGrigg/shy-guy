# Project handoff

**Updated:** December 10, 2026

**Current result:** The user confirms the latest firmware revision succeeded and all four latest demo scenarios passed.

## Confirmed setup

- Controller: Teensy 4.1, PlatformIO board ID `teensy41`, Arduino framework.
- Actuators: four Smraza SG90 9g micro servos marked S51.
- Servo signals: joints 1–4 on D2–D5. Demo button: D6 to ground, active-low with `INPUT_PULLUP`.
- Servo power: separate 5 V supply with supply ground connected to Teensy ground.
- Tested shaft mapping: 500 µs = 0° and 2500 µs = 180°.
- User reports calibration complete. At DH q=0, the configured shaft angles are J1 90°, J2 5°, J3 90°, and J4 155°. J1 and J4 reverse relative to increasing DH q; J2 and J3 do not. Configured q ranges are J1 −90°..90°, J2 0°..175°, J3 −90°..90°, and J4 −20°..160°.
- Demo coordinates are compiled into four firmware scenarios; there are no onboard sensors or serial coordinate input. Later plans start from the previous successful path's last commanded pose.

See [Hardware Pin Map](HARDWARE-PIN-MAP.md), [Calibration Completion Note](Calibration%20completion%20note.md), and [Firmware Runtime Guide](FIRMWARE-RUNTIME-GUIDE.md) for the configuration record and behavior details.

## Verification status

- The latest firmware revision is reported successful by the user. The December 7 build and its results refer to an older revision.
- The user confirms all four latest demo scenarios passed. An older recorded host run predates the latest source and reached `MaxIterations` for all four cases; it is historical and superseded by the latest result.
- The user confirmed the host viewer's offline sample replay works. Live serial viewing from the Teensy remains unverified.
- The standalone direct-angle console and calibration sketches are separate PlatformIO projects. Uploading any of them replaces the firmware currently on the board.

## Next steps

### Without the robot

1. Preserve the successful latest firmware and four-scenario results in the submission record. If reproducing them, build from `firmware/` and run the host planner using `firmware/host_planner/build_host_planner.ps1`.
2. If the robot/board is available, verify live serial telemetry and physical motion using the ordered [verification checklist](Monday%20verification%20checklist.md).
3. Record any reproduction commands or hardware checks in [AI Attribution](AI-ATTRIBUTION.md).

### With the robot

1. Compare the configured values with the user's completed calibration record and confirm the robot is assembled in the documented q=0 home pose. Use the direct-angle console only if a physical spot-check or setup adjustment is needed.
2. Secure the base, clear the motion area, and verify D2–D6 wiring, external 5 V servo supply, and common ground against the [pin map](HARDWARE-PIN-MAP.md).
3. Upload the freshly built demo firmware. Start the host viewer on the Teensy's COM port, then inspect Test 0 telemetry before enabling servo power for a motion check.
4. Stop on planner failure, unexpected movement, binding, sustained buzzing, or a reset. Continue through the remaining demos only after the preceding case completes safely.
5. Record the board/software revision, planner results, serial/viewer behavior, and physical checks in `AI-ATTRIBUTION.md`.

For the detailed ordered procedure, see [Monday verification checklist](Monday%20verification%20checklist.md). For build/upload details, see [Upload Workflow](UPLOAD-WORKFLOW.md).

# Calibration Completion Note

**Date recorded:** 2026-12-07

The user confirmed calibration is complete and confirmed the desired home pose is DH `q = (0, 0, 0, 0)`.

The software mapping was configured from the reported measurements:

- At the configured DH home pose (`q = 0`), servo shaft angles are J1 90°, J2 5°, J3 90°, J4 155°.
- J1 and J4 move opposite to DH joint angle; J2 and J3 move in the same direction.
- The tested servo pulse endpoints are 500 µs at 0° and 2500 µs at 180°. Firmware caps joint 4 at 2437 µs so DH `q=0` commands approximately 155°.
- DH joint ranges: J1 −90° to 90°; J2 0° to 175°; J3 −90° to 90°; J4 −20° to 160°.

This records the user's completion confirmation. The firmware source still needs a fresh build after the latest changes before it is uploaded. Do not treat this note as evidence that a fresh build or upload has occurred.

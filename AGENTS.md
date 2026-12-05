# Rules for anyone (people and coding agents) changing this robot code

## Check "zeroed" at initialization

Any mechanism whose position depends on a zero point (the turret first: its encoder is incremental and forgets zero at
power off) must check whether it is zeroed every time an OpMode that uses it initializes.

- Show the result on Driver Station telemetry during INIT: zeroed or NOT ZEROED, and how it was established
  (home switch, or a saved value from the previous OpMode).
- Never assume the current position is zero without saying so.
- While it is not zeroed, do not drive the mechanism to a position or auto-aim it. Tell the driver how to zero it.
- A new mechanism with a position reference gets this check in the same change that adds it.

Current gap: `commands/subsystems/turret/Turret.java` has no encoder yet and the default `ZERO_AT_INIT` assumes 0
without checking. Fix this when the turret encoder is added.

# GAMEPAD 1

# Booleans
* A: Toggle ramp
* X: Toggle Shooting (will auto shoot if in zone)
* Y: Manual shot, hold (turns the flywheel on, starts shooting once it's at speed and the turret is within 40° of the target, then shoots while held, stops when let go. Ignores zone and ball count)
* B: Toggle flywheel
* Down: Switch target Cell (close / far, starts on close). Auto shoot only fires from the target Cell's zone
* Left:
* Up:
* Right:
* LBump: While held, slow mode on (half driving speed; turning stays the same)
* RBump:
* LStickButton:
* RStickButton:
* Back:
* Start:

# 0 - 1 Values
* LTrigger: Intake out
* RTrigger: Intake in (intake + transfer 100% until senses first ball, then transfer drops to 12% (20% once full). At 4 balls the intake drops to 30% too)

# -1 - 1 Values
* LStickX: Movement
* LStickY: Movement
* RStickX: Movement
* RStickY: Movement

# AUTO INIT (gamepad 1, Auto Select / Auto Path Test)
* Up / Down: browse
* A: enter / confirm
* B: back
* Left / Right: after a routine is confirmed, change its wait (hive or partner wait, if it has one)
* X: after a routine is confirmed, cycle the park spot in the Loading Zone: Bottom (audience end) → Middle → Top (rear end). Middle is the default

# GAMEPAD 2

# Booleans
* A: In INIT: start in the far corner (used when no auto ran first). During the match: reset pose, far corner (our side wall, back against the rear wall, facing the audience), and clear offsets
* X: In INIT: start in the close corner (the default). During the match: reset pose, close corner (our side wall, back against the audience wall, facing away from the audience), and clear offsets
* Y: Switch target Cell (close / far), same as gamepad 1 Down
* B: clear offsets (turret offset goes back to +5°, its starting value)
* Down: offset hood down
* Left: offset turret left
* Up: offset hood up
* Right: offset turret right
* LBump: offset rpm down
* RBump: offset rpm up
* LStickButton:
* RStickButton:
* Back: Recalibrate the Pinpoint gyro (robot held still 0.5 s; press with X or A in the corner to fix heading too)
* Start: Switch alliance (red / blue). Works in INIT and during the match; remembered until the app restarts

# 0 - 1 Values
* LTrigger:
* RTrigger:

# -1 - 1 Values
* LStickX:
* LStickY:
* RStickX:
* RStickY:
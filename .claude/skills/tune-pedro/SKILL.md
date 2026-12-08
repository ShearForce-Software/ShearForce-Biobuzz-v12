---
name: tune-pedro
description: Guide a team through tuning Pedro Pathing with AutoTune and putting the results in pedro/Constants.java. Use when paths drift, overshoot, wobble or don't move, after a drivetrain or odometry change, or when setting up a new robot.
---

Pedro cannot follow paths until tuned. The person runs AutoTune on the robot; you explain, then paste the
numbers they bring back into `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java`.
Pedro's docs: https://pedropathing.com (check them for anything below that looks out of date).

## Before tuning
1. Driver Hub configuration names match `Constants.MECANUM` (frontLeft, backLeft, frontRight, backRight)
   and `PINPOINT` (pinpoint). Fix names in either place.
2. Deploy the app. Battery charged (> 12.5 V): tuning on a flat battery gives numbers that are wrong later.
3. Space: at least 8 ft clear in front and to the side, ideally on field tiles.

## AutoTune
On the robot's Wi-Fi, open `http://192.168.43.1:10158`. Procedures in order (each says what to paste):
1. **Mecanum**: checks each motor's direction and name. Paste into `MECANUM`.
2. **Pinpoint**: pod offsets and directions. Paste into `PINPOINT`. Offsets in mm: X pod left of centre,
   Y pod forward of centre (signs matter).
3. **Foresight**: drives the robot to measure it; prints a lambda. Paste its lines into `FORESIGHT`'s
   lambda body.
4. **Tests**: drive a line, a curve, a circle. Watch for drift and wobble.

The menu comes from `pedro/Tuning.java`; `pedro/procedures/` is Pedro's Quickstart code. If AutoTune
misbehaves, refresh `procedures/` from https://github.com/Pedro-Pathing/Quickstart (same Pedro version as
`build.dependencies.gradle`) rather than editing it.

## Symptoms
| Symptom | First thing to check |
|---|---|
| Robot doesn't move on a path | FORESIGHT still empty; or Pedro not updated each loop |
| Drives the wrong way / spins | motor directions (Mecanum procedure) |
| Pose drifts on a straight line | Pinpoint pod directions, pod type, offsets |
| Heading wrong after turning | Y/X offsets swapped or wrong sign |
| Overshoots ends, oscillates | redo Foresight on a full battery; slow the end with a constraint zone |
| Fine on the laptop preview, wrong on the field | robot not on INIT's start spot |

After pasting, run `./gradlew :TeamCode:assembleDebug` and deploy.

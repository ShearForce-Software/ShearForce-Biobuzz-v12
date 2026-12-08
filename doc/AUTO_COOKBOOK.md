# Auto cookbook

Patterns for PathPlanner autos with this repo's named commands. Each is a box layout you can build in
PathPlanner's auto editor. Names in `code` are named commands: the examples register `intakeIn`,
`intakeOut`, `intakeStop`, `intakeHold`, `spinUp`, `shootAll`, `spinDown`, `ifIntakeLoaded`,
`ifIntakeEmpty`, and every robot has `waitUntilStopped` and `waitUntilTimeLeft<N>`.

`Example Shoot and Park` in the `Example` auto folder uses several of them together.

The groups, again:

| Group | Runs its boxes | Done when | Boxes still running then |
|---|---|---|---|
| Sequential | one after another | the last one finishes | none |
| Parallel | all at once | all of them have finished | none |
| Deadline | all at once | the **first box** in it finishes | stopped |
| Race | all at once | any one finishes | stopped |

## Spin up while driving, then shoot

```
Sequential
  spinUp                 finishes at once; the flywheel keeps spinning
  path: Start to Shoot   the flywheel gets to speed on the way
  shootAll               waits for speed (usually already there), feeds, stops the feeder
```

`spinUp` is an instant command, so it doesn't hold up the path. Put `spinDown` after the last `shootAll`,
or the flywheel spins until the auto ends.

## Intake only while driving

```
Deadline
  path: To Pickup        the first box: when it ends, the group ends
  intakeHold             runs until then, then stops the intake
```

Or start it partway: an **event marker** on the path at, say, 0.7 with command `intakeIn` (an instant one;
a marker's command still running at the path's end is stopped).

## Push into something and stop

Pedro finishes a path only at its end point. If the end point is inside a flower or a wall, the robot never
gets there and the path never finishes. Draw the path's end 2-3 in **past** the contact point and race it:

```
Race
  path: Into Flower
  waitUntilStopped       done once the robot has moved 6 in and then stood still for 0.3 s
```

The race ends the moment the robot is pressed against it. Slow the last stretch with a **constraint zone**
(0.3-0.5 m/s) so it doesn't bounce off. `waitUntilStopped` needs the robot to move first, so it can't end
a race the robot never started.

## Give up after N seconds

```
Race
  path: Risky Path
  Wait 3
```

## Always leave time to park

```
Sequential
  Race
    Sequential           everything you want to score
      ...
    waitUntilTimeLeft5   done when 5 s of the 30 s auto are left: ends the race, wherever it is
  spinDown
  path: To Park
```

Whatever was running at the 5 s mark is stopped, including a path partway along. The park path is then
followed from wherever the robot is: Pedro drives onto the path from there. Draw the park path from where
the robot usually is at that point, and test the cut-off by setting it early (`waitUntilTimeLeft25`).
Pick N from timing your park path and adding a second. A partial park counts.

## If / else

PathPlanner has no "if" box. A Sequential group whose first box is a condition runs only if the condition
is true when the group starts:

```
Sequential
  path: Back Off Flower
  Sequential
    ifIntakeLoaded       true: run the rest of this group
    path: To Shoot
    shootAll
  Sequential
    ifIntakeEmpty        the else: the opposite condition
    path: Back Into Flower
```

Both checks happen when their own group starts, not at the top. The first group may change the answer the
second one sees (here, shooting empties the intake, so the "else" would run too): put the else first, or
check a value that doesn't change. A condition anywhere else is refused at INIT.

`ifIntakeLoaded` reads the intake motor's current (`IntakeLoad`): it needs the intake running, and the robot
backed off whatever it picks up from (pressing on it loads the motor too). Tune `IntakeSubsystem.LOAD` /
`Intake.LOAD` by logging the current with the intake empty and full.

## Pick up from a flower: the wiggle

What worked for us: pollen sometimes sits where the intake can't reach it from straight on. Once pressed
against the flower, small side-to-side moves with the intake running free them.

```
Sequential
  intakeIn
  Race
    path: Into Flower
    waitUntilStopped
  Race                   wiggle while the intake runs, give up after 2 s
    Sequential
      path: Wiggle Left  2 in to the side, same heading
      path: Wiggle Right
      path: Wiggle Left
    Wait 2
  path: Back Off Flower
  intakeStop
```

Short paths are easy to draw but each only ends once it gets there. A named command that drives a few
inches with `follower` is tidier: write it like any other, and make it require `drive` (SolversLib) or
`follower` (Ivy). Then put the check above (`ifIntakeLoaded`) after backing off.

## One auto, both alliances

Draw it on red's half (x < 70.75). Picking blue at INIT (X) turns it 180 degrees about the field's centre.
Draw it on blue's half and it turns for red. Mirrored layouts (a field that is a mirror, not a turn) need
`PathPlannerPaths.turned180` changed.

## When it doesn't do what you drew

- **INIT says CANNOT RUN:** the message names the problem (a missing path, a name the robot doesn't have).
- **Step** on the Driver Hub shows the box running now. A step that never changes is a box that never
  finishes: a path whose end the robot can't reach (race it), or a command with no end.
- **Run the laptop tests** (`./gradlew :TeamCode:testDebugUnitTest`) after editing autos: they catch name
  typos without a robot.
- The preview's timing is rough: PathPlanner's acceleration limits aren't used. Time a real run.

# PathPlanner + Pedro Pathing starter for FTC

Draw your whole autonomous in [PathPlanner](https://pathplanner.dev): the paths, and the robot actions
between and along them (intake, wait, do two things at once). The robot reads PathPlanner's files at INIT
and runs them with [Pedro Pathing](https://pedropathing.com) and a command library, [Ivy](https://pedropathing.com/docs/ivy). 
Nobody needs to writes Java for a new auto with this methodology.

NOTE: PathPlanner is an FRC tool, and its robot library (PathPlannerLib) is FRC-only. This repo has only the piece in
between: a reader that turns PathPlanner's autos into Pedro paths and commands.

It starts from FIRST's [FtcRobotController](https://github.com/FIRST-Tech-Challenge/FtcRobotController) v12.0 (BIOBUZZ 2026-27):

1. FIRST's SDK, unchanged (its README is now [FTC_SDK_README.md](FTC_SDK_README.md))
2. Pedro Pathing 3 with AutoTune
3. The PathPlanner reader, with no command library
4. The Ivy adapter and the same example robot

## What's where

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
  Biobuzz/Auto/         The autonomous opModes for the robot.
  Biobuzz/pedro/        Constants (your drivetrain and Pinpoint definition)
  Biobuzz/subsystems/   Definitions of mechnisms: intake, shooter, transfer, camera, etc.
  Biobuzz/TeleOp/       The TeleOp for the robot.
  pedro/                Tuning (AutoTune's menu), procedures/ (from Pedro's Quickstart)
  pathplanner/          the reader: PathPlanner files -> Pedro paths and an AutoStep tree. No command library.
  ivy/                  AutoBuilder (AutoStep tree -> Ivy commands), IvyPathPlannerOpMode, example/
TeamCode/src/main/deploy/pathplanner/   PathPlanner's project: autos/, paths/, settings.json
TeamCode/src/test/                      laptop tests
doc/pathplanner/                        the BIOBUZZ field image for PathPlanner
doc/BIOBUZZ_FIELD.md                    the field in Pedro's coordinates: landmarks, flowers, Hives, rules for autos
doc/AUTO_COOKBOOK.md                    box layouts for common auto moves (push and stop, leave time to park, if / else...)
AGENTS.md, CLAUDE.md, .claude/skills/   for AI coding agents (below)
```

The robot is a mecanum drive with a goBILDA Pinpoint, a dual sided intake running off a single motor, 
a transfer mechanism that is a vertically mounted disc with 4 slots for holding balls (pollen or nectar)  
that is driven by a continous rotation servo and monitored by a Rev thru-bore encoder, and 
a dual flywheel shooter / launcher (driven by two motors) with a servo that adjusts the distance between the shooter flywheels to be the optimum distance for pollen or nectar. 

// TODO need to update the commands to align with our Biobuzz commands
| Name | Does |
|---|---|
| `intakeIn`, `intakeOut`, `intakeStop` | turn the intake on or off, and finish at once |
| `intakeHold` | intake in until the command is stopped (use it in a Deadline group) |
| `spinUp`, `spinDown` | start or stop the launcher's flywheel, and finish at once |
| `shootAll` | wait for the flywheel's speed, run the feeder 1.5 s |
| `ifIntakeLoaded`, `ifIntakeEmpty` | conditions: is anything in the intake (from the motor's current) |
| `waitUntilStopped` | every robot: done once the robot has driven and then stopped (pushing into something) |
| `waitUntilTimeLeft<N>` | every robot: done when N seconds of the auto are left, e.g. `waitUntilTimeLeft5` |

[doc/AUTO_COOKBOOK.md](doc/AUTO_COOKBOOK.md) shows how to put them together.

## Initial Set up of the robot

1. In the Driver Hub's robot configuration, name the drive motors `frontLeft`, `backLeft`, `frontRight`,
   `backRight` and the Pinpoint `pinpoint` (or change the names in `Biobuzz/pedro/Constants.java`). That is all
   the **Drive Only Auto** needs. The example autos also need the example's motors `intake`, `launcher`
   and `feeder`: name yours to match, or change the names in the example's mechanisms. A robot without a
   launcher: delete `LauncherSubsystem` / `Launcher` and its lines in the example auto.
2. Deploy (Android Studio's Run button). On an Apple silicon Mac the build may fail in a `strip` step with
   "bad CPU type": FIRST's SDK pins an Android NDK that only has Intel tools. Install Rosetta once
   (`softwareupdate --install-rosetta` in Terminal) and build again.
3. **Tune Pedro.** Nothing follows a path until this is done. On the robot's Wi-Fi, open
   `http://192.168.43.1:10158` in a browser and run AutoTune's procedures in order: Mecanum, Pinpoint,
   Foresight, then Tests. Each one says what to paste into `pedro/Constants.java`. Pedro's docs:
   [pedropathing.com](https://pedropathing.com).

## Initial Set up of PathPlanner (each laptop)

1. Install PathPlanner from [pathplanner.dev](https://pathplanner.dev). 
2. **Open Robot Project** and pick this repo's **`TeamCode`** folder, not the repo itself. PathPlanner then
   saves into `TeamCode/src/main/deploy/pathplanner/`, which is where the robot looks.
3. Load the BIOBUZZ field: **☰ menu > Settings > Field Image > Import Custom...**, name it `BIOBUZZ 2026-27`,
   **Pixels Per Meter 300.49**, file `doc/pathplanner/biobuzz-2026-27-field-wide.png`. The field is the left
   half of the image; the right half is blank so PathPlanner's side panel doesn't cover the field. With this
   image PathPlanner's x, y and rotation are Pedro's: inches from the field corner (PathPlanner shows metres;
   the reader converts), counter-clockwise degrees. The same coordinates as the
   [Pedro Visualizer](https://visualizer.pedropathing.com).
4. Robot size and holonomic mode come from `settings.json` (18 in square). Adjust your robot's size if needed. The drive
   numbers there only feed PathPlanner's preview.

## Creating an Autonomous OpMode

1. **Paths:** draw them in the `Example` path folder (rename it for your robot). The `Landmarks` folder
   holds BIOBUZZ spots (starts, flowers, parks) as linked waypoints: link your waypoints to them
   ([doc/BIOBUZZ_FIELD.md](doc/BIOBUZZ_FIELD.md)). Waypoints and their handles
   are the curve. Set the **starting state** and **goal end state** rotations, and add **rotation targets** to
   face somewhere on the way.
2. **Auto:** make it in the `Example` auto folder; the OpMode lists only the autos in its own folder
   (`autoFolder()`). Drag in boxes:
   - **Follow Path**: drive it with Pedro; the robot holds the end pose until the next move.
   - **Named Command**: a robot action by name. Type it exactly, capitals count.
   - **Wait**: seconds.
   - **Sequential / Parallel / Deadline / Race** groups (below).
3. **Event markers** on a path run a command when the robot gets that far along it. A marker's command still
   running when the path ends is stopped, so put a long action after the path or in a Parallel group with it.
   A marker with an end runs only between its start and end.
4. Leave **Reset Odometry** ticked: the robot then starts at the first path's start, and INIT says where to put it.

| Group | Runs its boxes | Done when | Boxes still running then |
|---|---|---|---|
| Sequential | one after another | the last one finishes | none |
| Parallel | all at once | all of them have finished | none |
| Deadline | all at once | the **first box** in it finishes | stopped |
| Race | all at once | any one finishes | stopped |

- "Run the intake **while** driving, stop it when the path ends": Deadline, the path first, then `intakeHold`.
- "Drive there, but **give up** after 5 s": Race, the path and a 5 s Wait.

More in [doc/AUTO_COOKBOOK.md](doc/AUTO_COOKBOOK.md).

**If:** PathPlanner has no "if" box. A Sequential group whose first box is a **condition** runs the rest of
the group only if the condition is true when the group starts. Register one with
`commands.condition("ifHaveSample", () -> sensor.sees())`.

**Speed:** every path runs at Pedro's normal speed unless you untick **Use Default Constraints** in its Global
Constraints and set **Max Velocity** (m/s; the robot caps its speed there). A **constraint zone** slows one
stretch of a path. A **point towards zone** makes the robot face a field point on that stretch (Rotation Offset
180 = face it with the back).

**Not used:** Choreo autos (refused), PathPlanner's acceleration limits and start / end velocities. So the
preview gets the path's shape right but its timing only roughly.

## Deploying autos onto the robot

Either:
- **Deploy** the code: every full app deploy packs `src/main/deploy/pathplanner` into the app.
- **Fast Push without reinstalling the app (takes ~2 seconds, no robot reboot required):**
  - **Method 1 (Android Studio Gradle Panel):** Open the **Gradle** tab on the right sidebar of Android Studio, expand `TeamCode` ➜ `Tasks` ➜ `install`, and **double-click `pushAutos`**. (Once run once, it populates in your run configuration toolbar for 1-click execution).
  - **Method 2 (Command Line / Scripts):** Run `./gradlew :TeamCode:pushAutos` in your terminal, or double-click **`push-autos.bat`** (Windows) / run `./push-autos.sh` (Mac/Linux) in the project root.

A pushed copy on the robot (`/sdcard/FIRST/pathplanner`) overrides the app's internal assets until the next full app deploy. Autos are read at INIT, so simply re-INIT on the Driver Hub after pushing.

## Running the Auto

**First run: drive only.** With just a drivetrain and a tuned Pedro, pick **Ivy: Drive Only Auto**. 
Its one auto, `Drive Test` (PathPlanner's `Drive Only` folder), drives the
example's leave-and-park route with no mechanisms: on red, start at (56, 8) facing -90 degrees.

With the mechanisms in place, pick **Ivy: PathPlanner Auto**. During INIT:
- **X** = blue, **B** = red. One auto serves both alliances: an auto drawn on the other alliance's half runs
  turned 180 degrees about the field's centre (the BIOBUZZ field is red's half turned 180 degrees; red's half
  is x < 70.75 in). Change `PathPlannerPaths.FIELD_CENTER_IN` for another field.
- **D-pad left / right** picks the auto. INIT shows where to put the robot, or why the auto can't run (a
  missing path, a name the robot doesn't have...). An auto with a problem never starts.

## 7. Add your own mechanism

Write a subsystem class with Ivy commands like the example intake: methods that do the work, and
commands that wrap them and require it. Then register names in your auto OpMode's `registerCommands`:

```java
// Ivy
commands.register("liftUp", () -> instant(lift::up).requiring(lift));
```

Each name holds a recipe (`() ->`), so an auto that uses a name twice gets a new command each time. Add new
names to `RepoAutosTest.NAMES` so the laptop test knows them.

Logic that decides from sensor numbers is easiest to get right as a plain class with a laptop test, fed
by the mechanism every loop: `pathplanner/IntakeLoad.java` and `StopCheck.java` are examples.

## Using an AI coding agent

[AGENTS.md](AGENTS.md) tells coding agents (Claude Code, Codex, Copilot, Cursor...) the versions, units,
traps and rules of this repo; `CLAUDE.md` points Claude Code at it. `.claude/skills/` has step-by-step
skills Claude Code picks up by itself, and other agents can read as docs:

| Skill | For |
|---|---|
| `add-mechanism` | a new subsystem, its commands and its PathPlanner names |
| `make-auto` | planning, writing or fixing PathPlanner autos |
| `tune-pedro` | AutoTune, and what to check when paths go wrong |
| `pull-robot-log` | pulling a Control Hub's logs over USB and finding the error |
| `push-autos` | sending autos to the robot without a deploy |

Edit them for your team: they're plain Markdown.

## Laptop tests

```bash
./gradlew :TeamCode:testDebugUnitTest
```

They read test autos (`src/test/resources/pathplanner`) and your real autos (`src/main/deploy/pathplanner`)
without a robot. `RepoAutosTest` fails if an auto uses a name the robot doesn't have.

## License and credits

Our code (`pathplanner/`, `solverslib/`, `ivy/`, `pedro/Constants.java`, `pedro/Tuning.java`, the tests,
the docs, the skills and this README) is MIT licensed, copyright FTC 16751: see [LICENSE](LICENSE). The rest keeps its own license:

- The FTC SDK (everything from FIRST's FtcRobotController): [FIRST](https://github.com/FIRST-Tech-Challenge/FtcRobotController),
  license in [LICENSE-FTC-SDK](LICENSE-FTC-SDK).
- `pedro/procedures/`: copied from the [Pedro Pathing Quickstart](https://github.com/Pedro-Pathing/Quickstart),
  under that repository's license.
- The field image: from the [Pedro Visualizer](https://github.com/Pedro-Pathing/Visualizer) (Apache-2.0),
  widened for PathPlanner.
- [PathPlanner](https://github.com/mjansen4857/pathplanner) by FRC team 3015.

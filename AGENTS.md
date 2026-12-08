# AGENTS.md

For AI coding agents (Claude Code, Codex, Copilot, Cursor...) working in this repo. People: start with
[README.md](README.md).

An FTC robot project: FIRST's FtcRobotController SDK + Pedro Pathing 3 + a command library (SolversLib or
Ivy, maybe both), with autos drawn in PathPlanner (an FRC tool) and read by the robot at INIT.

## Versions (don't change them without a reason)

| What | Version | Trap |
|---|---|---|
| FTC SDK | 12.0 (BIOBUZZ 2026-27) | |
| Pedro Pathing | `com.pedropathing:revhub:3.0.2`, `tuning:1.0.3` | Pedro 2.x code (`follower.followPath`, `PathChain` builders from old tutorials) does not compile on 3.x. Read the 3.x API from the jar, not from memory. |
| SolversLib | `org.solverslib:core` and `pedroPathing` **0.3.6** | 0.3.3-0.3.5 only work with Pedro 2.x. Never add FTCLib next to it (same classes, different package). |
| Ivy | `com.pedropathing.ivy:core` and `pedro` 1.1.1 | |
| PathPlanner files | format `2025.0` | Another version reads, with a "Note" at INIT. |

Dependencies live in `build.dependencies.gradle`.

## Build and test

```bash
./gradlew :TeamCode:testDebugUnitTest          # laptop tests, no robot (JUnit 4)
./gradlew :TeamCode:assembleDebug              # the robot app
./gradlew :TeamCode:pushAutos                  # copy PathPlanner files to a connected robot (adb)
```

- On an Apple silicon Mac without Rosetta, `assembleDebug` fails in a strip task ("bad CPU type"): FIRST's
  `build.common.gradle` pins NDK 21.3, which is Intel-only. Ask the person to install Rosetta
  (`softwareupdate --install-rosetta`); don't edit FIRST's file. The laptop tests don't need it.
- Run the tests after every change. `RepoAutosTest` reads every auto in `src/main/deploy/pathplanner` and
  fails on a named command the robot doesn't have.
- Unit tests run with `returnDefaultValues = true`: Android/FTC classes exist but return 0/null. Test logic
  in classes that don't touch hardware (see `StopCheck`, `IntakeLoad`, `AutoReader`).
- A command library test must reset its scheduler before and after each test (see the `AutoBuilderTest`s).

## Units and coordinates

- **Pedro:** inches, radians, counter-clockwise positive. Field frame from the Pedro Visualizer: origin at
  the red/audience corner, +x toward blue, +y away from the audience, 141.5 in square, centre (70.75, 70.75).
- **PathPlanner files:** metres and degrees, same origin and axes (with the field image in `doc/pathplanner`).
  `PathPlannerPaths` converts; never convert by hand anywhere else.
- **Telemetry and docs for people:** inches and degrees.
- Red's half is x < 70.75. An auto drawn on the other half runs turned 180 degrees about the centre
  (`PathPlannerPaths.turned180`), so one auto serves both alliances. BIOBUZZ facts: [doc/BIOBUZZ_FIELD.md](doc/BIOBUZZ_FIELD.md).

## Where things go
```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
  pedro/Constants.java      drivetrain motor names, Pinpoint, tuned numbers (AutoTune writes these)
  pedro/procedures/         copied from Pedro's Quickstart: don't edit; refresh from the Quickstart
  pathplanner/              library-free reader and helpers: no SolversLib or Ivy imports here
  solverslib/ , ivy/        one adapter each: AutoBuilder, the OpMode base, example/
TeamCode/src/main/deploy/pathplanner/   PathPlanner's project (PathPlanner writes it; edit by hand only for small fixes)
TeamCode/src/test/                      laptop tests; fixtures in src/test/resources/pathplanner
```

A team's own robot code goes in its own package next to `example/` (e.g. `solverslib/robot/`), copied from
the example and renamed.

## Rules for code here

- **Mechanism = subsystem.** SolversLib: extend `SubsystemBase`. Ivy: a plain class, used as the requirement
  (`requiring(this)`). Methods do the work; small methods return commands that wrap them.
- **Every command requires every mechanism it moves.** A command that drives the robot requires `drive`
  (SolversLib) or `follower` (Ivy), as paths do. Subsystems never call each other's methods; a command that
  needs two requires both.
- **Named commands are recipes:** `commands.register("name", () -> new ...)` or `mechanism::fooCommand`,
  never one command object shared. SolversLib refuses a command in two groups.
- **Register a new name in `RepoAutosTest.NAMES`** (or `CONDITIONS`) too, or the test fails on autos using it.
- **Conditions** (`commands.condition`) only work as the first box of a Sequential group.
- **Logic without hardware gets a laptop test.** Hardware reads stay in the subsystem; the decision goes in
  a plain class fed numbers (`IntakeLoad` is the pattern).
- **SolversLib:** always `CommandScheduler.getInstance()`, never a saved copy: `reset()` replaces it. Reset
  it first in `init()`, before any subsystem is built (a `SubsystemBase` registers itself when built).
- **Pedro paths run through `AutoBuilder.follow`.** SolversLib: `FollowPathCommand`; Ivy:
  `PedroCommands.follow`. Call `follower.update()` exactly once per loop (`PathPlannerOpMode.loop()` does).
- **Don't rename** the named commands or the OpModes' `@Autonomous` names in an existing team's code: their
  autos and Driver Hub lists use them.

## What runs when (PathPlannerOpMode)

1. `init()`: reset the scheduler, build the follower, register the waits, `registerCommands()`, list the
   autos in `autoFolder()`, build the chosen one (problems show at INIT).
2. `init_loop()`: X/B alliance, D-pad picks the auto, telemetry says where to put the robot.
3. `start()`: clock reset, pose set to the auto's start, auto scheduled.
4. `loop()`: `follower.update()`, `periodic()`, the scheduler, telemetry.

Named commands every robot has: `waitUntilStopped`, `waitUntilTimeLeft<N>`. Recipes for using them:
[doc/AUTO_COOKBOOK.md](doc/AUTO_COOKBOOK.md).

## Skills

`.claude/skills/` has step-by-step skills (Claude Code loads them; other agents can read them as docs):
`add-mechanism`, `make-auto`, `tune-pedro`, `pull-robot-log`, `push-autos`.

## Don't

- Don't commit `local.properties` or anything in `build/`.
- Don't edit FIRST's `FtcRobotController/` module or `pedro/procedures/`.
- Don't push to a robot, run an OpMode or change hub settings unless the person asks: robots move.

# 🐏 ShearForce Software - AI Agent Steering Instructions (`AGENTS.md`)

This file contains steering rules, architecture standards, and hardware mapping conventions for AI agents working on the ShearForce BioBuzz FTC codebase.

---

## 1. Project Directory & Scope Rules
* **Target Module**: All custom FTC software modifications must be made inside the `TeamCode` module:
  `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`
* **Do Not Edit FtcRobotController**: Never modify files under `FtcRobotController/` unless explicitly instructed by the user.
* **Do Not Edit `biobuzz.xml`**: Never modify the configuration file `biobuzz.xml` unless explicitly instructed by the user.
* **Reviews**: when asked to review code, do not modify the code unless explicitly instructed by the user.

---

## 2. Hardware Configuration & Synchronization (`biobuzz.xml`)
* **Active Hardware Config File**: `TeamCode/src/main/res/xml/biobuzz.xml`
* **Rule**: All code hardware map strings (`hardwareMap.get(...)`) in Subsystems and Config classes MUST stay in 100% exact alignment with `biobuzz.xml`.

### A. Shooter Subsystem Overview
* **Flywheels**: the shooter utilizes two flywheels rotating in opposite directions to launch balls into the Hive chambers
* **Feeding the Shooter**: the shooter is fed balls directly from the transfer subsystem by use of a passive ramp that only pushes the balls up into the shooter when the transfer subsystem is rotating in the FORWARD direction
* **shooterServo**: the distance apart of the two shooter flywheels is controlled by the shooterServo to provide the optimum amount of "squish" to the balls based on the type of balls (pollen/nectar)
* **shooterHood**: the shooter subsystem has a "hood" servo that controls the angle the balls are launched at

### B. Transfer Subsystem Overview
* The transfer subsystem is a vertically mounted disc with slots for holding 4 balls (pollen/nectar), that when rotated in the FORWARD direction pushes the balls up into the shooter subsystem via a passive flapper ramp.  When rotated in REVERSE the balls are simply rotated around the disc without pushing up into the shooter.
* The transfer subsystem has 4 fixed position color sensors (top, bottom, left, right) for detecting the presence and type of balls in the transfer subsystem.
* **transferServo**: a CRServo is used to rotate the transfer subsystem disc
* **encoderMotor**: a REV Through Bore Encoder is used to track the position of the transfer disc 
* **frontGateServo** and **backGateServo**: servos are used to open and close the intake gates into the bottom slot of the transfer disc, there are 2 ramp color sensors used to detect the presence of balls on the two intake ramps

### C. Intake Subsystem Overview
* There are spinning intake wheels on either side (front / back) of the transfer disc.  These intakes are controlled by the same motor and when run force any balls encountered on either ramp up to the transfer subsystem, or when run in reverse force balls out "eject" of the intake system
* **depollinatorServo**: the intake subsystem supports a servo to drop a bar down in front of the robot to force pollen out of the bottom of the flower structures so that the front intake wheels can suck them into the robot

### D. Drivebase Subsystem Overview
* the robot uses 4 holonomic "mecanum" wheels to drive the robot
* the drive motors do not have encoder wires connected to them
* the robot supports a pinpoint odometry system to track the robot position

### E. Gamepad Controllers

The ShearForce team uses Playstation type gamepad controllers that have the cross, triangle, square, and circle buttons.

---

## 3. Core Subsystem & Control Principles

### A. Subsystem Isolation & Thread Safety
* Hardware calls to physical sensors or actuators must be encapsulated inside dedicated Subsystem classes under `Biobuzz/subsystems/`.
* **I2C Non-Blocking Threading**: Physical color sensor updates run in an asynchronous background thread managed inside `TransferSubsystem.java` (`transfer.startColorSensorThread()`). Never run blocking I2C calls directly in main TeleOp or Auto execution loops.

### B. Closed-Loop Control Standards
* **Drivebase**: Uses PedroPathing (`Follower`) for localization, path generation, and autonomous trajectory execution.
* **Transfer System**: Uses closed-loop PIDF position control (`rotateSlotsPIDF`) with REV Through-Bore Encoder feedback, static friction feedforward ($k_F$), velocity damping ($kD$), and dual position/velocity settling conditions ($\le 25$ ticks, $\le 50$ ticks/sec).
* **Shooter System**: Closed-loop velocity control with dual flywheels.

---

## 4. Autonomous Programming Rules / Standards (Pedro 3 + Ivy Command Framework)
* **Command Framework**: Autonomous routines use the **Ivy Command Framework** (`com.pedropathing.ivy`).
* **Non-Blocking Execution**: Ensure `follower.update()` and `transfer.update()` are continuously called inside the main `while (opModeIsActive())` loop alongside `Scheduler.execute()`.
* **Safety Timeouts**: Any Ivy command that waits on a sensor or mechanism state (e.g. `transfer.shootAllBallsCommand()`, `shooter.firePositionCommand()`) MUST include a safety timeout so jams or missed triggers never freeze the autonomous sequence.
* **Pose Persistence**: At the end of Autonomous routines, save the final pose to `MatchConfig.currentPose` for seamless TeleOp handoff

---

## 5. TeleOp Programming Rules / Standards (`BiobuzzTeleOp.java`)
* **Alliance Orientation**: Field-centric driving must account for alliance color by subtracting $\pi$ radians ($180^\circ$) when `MatchConfig.isBlueAlliance()` is active.
* **Sanity Checks**: Restoring starting pose from Autonomous must use `MatchConfig.isValidPose(...)` to validate coordinates and prevent `NaN` crashes.
* **Zero Allocations in Loop**: Do not allocate new objects inside the hot `loop()` path. Reuse existing class instance variables and timers.

---

## 6. Build & Verification Protocols
* Always test code changes using `gradle_build(commandLine = ":TeamCode:assembleDebug")` to ensure compilation before presenting code to the user.
* Analyze edited Kotlin/Java files for syntax warnings and unused imports.

---

## 7. BioBuzz Game Rules & Software Impact Constraints

The pdf of the official game rules can be found online at:  https://ftc-resources.firstinspires.org/ftc/game

### A. Game Element Control & Possession Limits
* **Maximum 4 Element Limit**: The robot is physically and rule-constrained to holding a **maximum of 4 game elements** (Pollen / Nectar balls) at any time inside the transfer system.
* **Auto-Eject Requirement**: If 4 elements are already inside the transfer ring and a 5th element is detected on the intake ramp, the software must immediately reverse the intake (`intake.reverse()`) and close intake gates to prevent a multi-element control penalty.
* **Alliance Color Filtering**: The software must auto-eject opposing alliance color Nectar detected on the intake ramp before it enters the transfer system.

### B. Match Structure & Timing
* **Autonomous Period (30 Seconds)**:
  * Executes pre-scheduled Ivy commands (`Scheduler.execute()`).
  * Uses PedroPathing trajectory following.
  * Must save ending robot pose to `MatchConfig.currentPose` for TeleOp handoff.
* **TeleOp Period (120 Seconds / End Game last 30s)**:
  * Non-blocking iterative execution (`OpMode`) with zero object allocations in the hot loop.
  * Auto-aiming and field-centric driving MUST dynamically adapt to the active alliance color (`RED` vs `BLUE`).

### C. Scoring Objectives & Hive Target States
* **Target Goals**:
  * **Audience Goal** (`RED_AUDIENCE_GOAL` / `BLUE_AUDIENCE_GOAL`)
  * **Backstage/TV Goal** (`RED_BACKSTAGE_GOAL` / `BLUE_BACKSTAGE_GOAL`)
* **Hive Goal State (`audienceGoalUp`)**:
  * The Audience Goal can be in an **UP** or **DOWN** position.
  * Software resolves the active target via `MatchConfig.getActiveGoalPose()`.
  * Position-based resolution (`camera.updateActiveHiveFromPosition(robotPose)`) sets `audienceGoalUp = (Y <= 72.0)`.
  * AprilTag camera detection uses multi-frame verification (`camera.verifyAudienceGoalUpright()`) to confirm the Audience Goal cluster is visible and right-side up.

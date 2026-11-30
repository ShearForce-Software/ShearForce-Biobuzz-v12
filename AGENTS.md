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
* **Pose Persistence**: At the end of Autonomous routines, save the final pose to `MatchConfig.currentPose` for seamless TeleOp handoff:
  ```java
  instant(() -> MatchConfig.currentPose = follower.pose())
  ```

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

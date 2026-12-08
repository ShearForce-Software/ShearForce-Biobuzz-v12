---
name: add-mechanism
description: Add a robot mechanism (lift, arm, claw, launcher, intake...) as a subsystem with commands, and register its PathPlanner named commands. Use when asked to add a mechanism, a subsystem, a motor or servo, or a new named command for autos.
---

Copy the example's pattern; don't invent a new one. Read `AGENTS.md` first.

## 1. Which library
Look at what the team kept: `solverslib/` and/or `ivy/`. Their own robot code sits beside `example/`
(e.g. `solverslib/robot/`); if they only have the examples, ask where theirs should go.

## 2. The mechanism
Model it on `solverslib/example/IntakeSubsystem.java` (SolversLib) or `ivy/example/Intake.java` (Ivy).
`LauncherSubsystem` / `Launcher` show a mechanism with a multi-step command.

- One class per mechanism. SolversLib: `extends SubsystemBase`. Ivy: a plain class.
- Hardware names in the constructor, exactly as in the Driver Hub configuration. Ask for them if not given.
- Plain methods do the work (`up()`, `stop()`, `atTarget()`); numbers the team will tune are
  `public static` fields at the top, with a comment saying what to change when.
- Commands are small methods returning a new command every call, each requiring the mechanism:
  - SolversLib: `new InstantCommand(this::up, this)`, `new StartEndCommand(a, b, this)`, groups of those.
  - Ivy: `instant(this::up).requiring(this)`, `infinite(...).setEnd(end -> stop()).requiring(this)`.
- A command that must finish (a lift reaching height) needs a real end: `WaitUntilCommand(this::atTarget)`
  / `waitUntil(this::atTarget)`, with a timeout so an auto never hangs on it.
- Logic that decides something from sensor numbers goes in a plain class with a laptop test (pattern:
  `pathplanner/IntakeLoad.java` + `IntakeLoadTest`). The mechanism feeds it each loop: SolversLib in
  `periodic()`, Ivy from the auto OpMode's `periodic()` override.
- Never call another mechanism's methods from this one. A command needing two mechanisms requires both.

## 3. Named commands
In the team's auto OpMode `registerCommands`:
```java
Lift lift = new Lift(hardwareMap);
commands.register("liftUp", lift::upCommand)
        .register("liftDown", lift::downCommand)
        .condition("ifLiftUp", lift::isUp);   // only if they want an if
```
Names: lowerCamelCase verbs, short, no spaces (students type them in PathPlanner).

Add every new name to `RepoAutosTest.NAMES` (conditions to `CONDITIONS`).

## 4. TeleOp (if asked)
Bind in their TeleOp like the example: SolversLib `GamepadEx` + `whileHeld` / `whenPressed`; Ivy
`schedule()` on `...WasPressed()`, `cancel()` on `...WasReleased()`.

## 5. Check
`./gradlew :TeamCode:testDebugUnitTest` and `./gradlew :TeamCode:assembleDebug`. Tell them the hardware
names to add in the Driver Hub configuration, and which numbers to tune first.

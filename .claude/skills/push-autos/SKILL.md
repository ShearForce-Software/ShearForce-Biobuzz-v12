---
name: push-autos
description: Copy the PathPlanner autos to a connected robot without reinstalling the app. Use when asked to push autos, send paths to the robot, or try an edited auto quickly.
---

Pushing changes what the robot will run: do it only when asked.

1. Check the laptop is connected: `adb devices` shows a device (see pull-robot-log for where adb is).
   Not connected: tell them to plug into the Control Hub's USB-C (or connect to its Wi-Fi and
   `adb connect 192.168.43.1:5555`).
2. Run the laptop tests first: `./gradlew :TeamCode:testDebugUnitTest`. Don't push autos that fail.
3. `./gradlew :TeamCode:pushAutos`. It deletes the robot's pushed copy, then copies
   `TeamCode/src/main/deploy/pathplanner` to `/sdcard/FIRST/pathplanner` on the robot.
4. Tell them: **re-INIT** the auto OpMode (autos are read at INIT). INIT shows "Files from: /sdcard/FIRST/pathplanner".

Notes:
- A pushed copy wins over the app's own until the next full deploy (Run in Android Studio), which deletes
  it. So after a deploy, the app's built-in autos run again.
- Code changes (new named commands) need a full deploy; pushing only moves PathPlanner files.

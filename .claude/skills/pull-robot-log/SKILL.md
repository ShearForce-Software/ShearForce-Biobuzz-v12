---
name: pull-robot-log
description: Pull the latest logs from a Control Hub over adb (USB) and find the error. Use when asked to pull the last log, "it threw an error", "what happened on the last run", or to look at a robot's logs.
---

Read only: never delete, push or change anything on the hub, and never start an OpMode.

## Facts
- adb is in the Android SDK, usually not on PATH:
  macOS `~/Library/Android/sdk/platform-tools/adb`, Windows `%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe`,
  Linux `~/Android/Sdk/platform-tools/adb`. (`sdk.dir` in `local.properties` says where.)
- Connect the laptop to the Control Hub's USB-C port. Ignore `192.168.43.1:5555 offline` rows in
  `adb devices`; use the USB serial with `-s` if there is more than one device.
- Save logs to `robot-logs/<serial>/` in the repo (git-ignored).
- On the hub:
  - match logs, one per OpMode name (the newest run overwrites it): `/sdcard/FIRST/matchlogs/`
  - the full log: `/sdcard/robotControllerLog.txt`
  - older logs: `/sdcard/FIRST/logarchive/`

## Steps
1. `adb devices -l`; note the serial.
2. `adb -s <serial> shell ls -lt /sdcard/FIRST/matchlogs | head -5`: the newest is the last run (OpMode, time).
3. Pull that match log and `robotControllerLog.txt` into `robot-logs/<serial>/`.
4. Find the error:
   - `grep -nE 'exception|Caused by|OpModeManager: |START - OPMODE|STOP - OPMODE'` in the controller log,
     around the run's time.
   - An uncaught exception shows as `User code threw an uncaught exception` with a stack trace naming the
     file and line in `org.firstinspires.ftc.teamcode`.
   - A run that stays in INIT with no exception is usually the PathPlanner OpMode's "CANNOT RUN: ..."
     telemetry, which isn't logged: ask for the Driver Hub's text.
   - `... not found in hardwareMap` / `Unable to find a hardware device`: a name in the code doesn't match
     the Driver Hub configuration (or the wrong configuration is active).
5. Report: which run, the error line, the cause at file:line, and the fix if it's in the code.

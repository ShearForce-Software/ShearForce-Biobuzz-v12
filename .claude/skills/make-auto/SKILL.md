---
name: make-auto
description: Plan, write or fix a PathPlanner auto (.auto and .path files) for this repo's robots. Use when asked to make an auto, add a path, change where the robot goes, or explain why an auto does not do what was drawn.
---

PathPlanner's GUI is the normal way to make autos; people should draw paths there. Write or edit the JSON
by hand only for what the GUI makes tedious (a new auto from known boxes, renames, copying), and say so.
Read `doc/AUTO_COOKBOOK.md` and `doc/BIOBUZZ_FIELD.md` first.

## Files
`TeamCode/src/main/deploy/pathplanner/`: `autos/*.auto`, `paths/*.path`, `settings.json`.
- An auto's `"folder"` must be the OpMode's `autoFolder()` (examples: `"Example"`), or the robot doesn't
  list it. New auto or path folders also go in `settings.json` `autoFolders` / `pathFolders`.
- Units in the files: **metres and degrees**. Pedro / field doc numbers are inches: divide by 39.3701.
- `"version": "2025.0"` (paths and autos). Keep `"resetOdom": true` so INIT shows the start spot.
- Copy an existing file's shape; don't write PathPlanner JSON from memory. A path needs `waypoints`
  (anchor, prevControl, nextControl, `linkedName`), `rotationTargets`, `constraintZones`,
  `pointTowardsZones`, `eventMarkers`, `globalConstraints`, `goalEndState`, `idealStartingState`, `folder`.
- Linked waypoints (`linkedName`) share a position with `paths/Field Landmarks.path`. If you move one,
  move it in every path using that name.

## Planning
- Use the box layouts in the cookbook. Name only commands the robot registers (`registerCommands` in the
  team's auto OpMode, plus `waitUntilStopped` and `waitUntilTimeLeft<N>`). Ask before inventing a new
  command; adding one is the add-mechanism skill.
- Draw on red's half (x < 70.75 in); blue runs it turned. Keep the whole robot outline on its own half.
- A path ending against something never finishes: race it with `waitUntilStopped`.
- End long autos with the `waitUntilTimeLeft<N>` park pattern.
- Consecutive paths should join: each path's start = the previous path's end, or the robot cuts across.

## Check
1. `./gradlew :TeamCode:testDebugUnitTest`: `RepoAutosTest` reads every auto, both alliances, and fails on
   unknown names or bad files.
2. Tell them to open it in PathPlanner and look at the preview before running it.
3. On the robot: `./gradlew :TeamCode:pushAutos` (push-autos skill), re-INIT, read INIT's start spot.

## Debugging "it didn't do what I drew"
- INIT "CANNOT RUN": the message says why.
- Stuck on one **Step**: that box never finishes (unreachable path end, command with no end).
- Wrong place: Pedro not tuned (tune-pedro skill), robot not on INIT's start spot, or Pinpoint offsets wrong.
- Timing differs from the preview: PathPlanner's acceleration limits aren't used.

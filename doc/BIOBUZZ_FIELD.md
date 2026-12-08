# BIOBUZZ 2026-27 field, in Pedro's coordinates

Numbers for planning autos: where things are on the field in the frame this repo uses. We measured them from
the field CAD and the Pedro Visualizer's field image; the **game manual wins** where they disagree, and check
it for the rules.

## The frame

- Inches. Origin at the **red / audience corner**. +x toward blue's side, +y away from the audience
  (toward the scoring side). Headings counter-clockwise from +x: 0 faces blue's wall, 90 faces away from
  the audience, 180 faces red's wall.
- The field is 141.5 in square; its centre is (70.75, 70.75). Red's half is x < 70.75.
- Blue's half is red's turned 180 degrees about the centre: blue (x, y, heading) = red
  (141.5 - x, 141.5 - y, heading + 180). That is why one auto drawn on red's half runs on blue too.
- Same frame as the [Pedro Visualizer](https://visualizer.pedropathing.com) and the field image in
  `doc/pathplanner/`, so a point read off either one goes straight into PathPlanner.

## Landmarks

`TeamCode/src/main/deploy/pathplanner/paths/Field Landmarks.path` (path folder `Landmarks`) holds these as
**linked waypoints**: in PathPlanner, right-click a waypoint in your own path, **Link Waypoint**, and pick a
name. Move a landmark once and every path linked to it follows. The Landmarks path itself is never driven.

| Landmark                   | x    | y     |
|----------------------------|------|-------|
| Red Audience Start         | 63.0 | 9.0   |
| Red Audience Flower In     | 11.0 | 47.5  |
| Red Audience Flower Back   | 24.0 | 47.5  |
| Red Audience Ready to Park | 12.0 | 81.0  |
| Red Audience Park          | 12.0 | 91.0  |
| Red TV Ready to Park       | 12.0 | 130.0 |
| Red TV Park                | 12.0 | 120.0 |
| Red TV Flower In           | 47.1 | 130.5 |
| Red TV Flower Back         | 47.1 | 117.5 |
| Red TV Start               | 63.0 | 132.5 |
| Red Audience Shoot1        | 60.0 | 24    | 
| Red Audience Shoot2        | 36.0 | 33    | 
| Red TV Shoot1              | 60.0 | 120   | 
| Red TV Shoot2              | 36.0 | 111   |
| Blue Scoring Start         | 85.5 | 132.5 |
| Blue Scoring Flower In     | 134.5 | 94.0  |
| Blue Scoring Flower Back   | 117.5 | 94.0  |
| Blue Scoring Park          | 129.5 | 47.5  |
| Blue Audience Park         | 129.5 | 25.0  |
| Blue Audience Flower In    | 94.4 | 11.0  |
| Blue Audience Flower Back  | 94.4 | 24.0  |
| Blue Audience Start        | 80.6 | 9.9   |

They are the spots our robots (18 in square) used: robot centres, not field features. "Flower In" is pressed
against the flower, "Flower Back" is backed off it. Use them as a starting point and move them for your robot.

## Flowers

- Four, on the perimeter walls, two per alliance. Red's are at the audience end of red's wall (robot at
  about (11, 47.5) facing 180 to reach it) and on the scoring wall (about (47.1, 130.5) facing 90). Blue's
  are red's turned 180 degrees.
- A flower holds **4 pollen**.
- A robot pressing on a flower loads its intake motor, so a current-based "anything in?" check
  (`IntakeLoad`) reads wrong while pressed: back off first, then check (`ifIntakeLoaded`).

## Hives

- Two, one per alliance, beside the centre line: red's centred at about x 58, blue's at about x 83.5
  (the centre line plus or minus 12.75). Their cells sit at y 57.85 (audience side) and 83.65 (scoring side).
- **Floor foot bars** run along y 51.3 to 90.2 at red x 46-48 and blue x 93.5-95.5. A robot can't drive
  over them, so the Hive can only be entered from its ends (y < 51 or y > 90).
- The legs lean inward: blue's inner face is at x 93.9 on the floor and x 89.2 at 18 in up (red's mirror:
  141.5 - x). At 18 in up there is only about 18.4 in between the centre line and blue's leg. The lowest
  overhead part (the ribs) is 30.7 in up.
- AprilTags on the cells: the tag plane is about 49.7 in up with a cell up; the cell pivots about 42.9 in up.

## Shooting zones

Red's are two strips along the audience and scoring walls: y 0 to 22.9 (x 0 to 117.1) and y 118.1 to 141.5
(x 0 to 116.3). Blue's are red's turned 180 degrees. Check the manual for which zone counts when.

## Rules that shape autos

- A robot **partly** in the park zone counts as parked: no need to drive deep into it.
- Crossing the centre line (x 70.75) in auto may draw a penalty: check the manual, and keep each path's
  whole robot outline (not just its centre) on your half. PathPlanner draws the robot's outline at its
  size in `settings.json`: set yours.
- Plan for a partner: two robots share your half. Agree start spots and park spots before the match.

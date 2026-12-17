# 🐏 🤖 ShearForce Software TO-DO Tasks 🤖 🐏

This file tracks the upcoming software tasks.

*Check off ✅ items as they are completed and tested on the robot.*

## PRACTICE SCHEDULE PLAN
- 5:30pm - 6:30pm - DRIVE PRACTICE Focused
- 6:30pm - 8:00pm - Software Testing and AUTO Focused
- 8:00pm - 9:00pm - DRIVE PRACTICE Focused

## BEFORE NEXT MEET
- [ ] Update Cheat Sheet (remove non-working functions)
- [ ] Create updated strategy sheets from Turtle files for all available AUTOs
- [ ] Reverify auto routes working
- [ ] Make sure laptops loaded with latest code

## 🚀 Drive System, TeleOp, and Auto Routing 🚀
- [✅] Update biobuzz.xml with actual locations things are plugged in
- [✅] Tune new BIOBUZZ robot for PedroPathing
- [✅] Test PedroPathing example routes
- [✅] Move Color sensor logic to separate thread to minimize latency
- [✅] Reduce latency of telemetry messages by slowing them down
- [✅] Update names of existing Auto routes to show color, plan set (1,2, or 3), and start position
- [✅] Test BiobuzzTeleOp for Robot Centric manual drive controls for > 4 minutes
- [✅] Test BiobuzzTeleOp for Field Centric manual drive controls for > 4 minutes
- [✅] Add manual ability to change alliance from gamepad1
- [✅] Add update logic to update the active Hive target info using only robot position and alliance color
- [✅] Add button to GamePad1 to auto turn the robot (w/ 90 deg offset for shooter) to point at the active hive
- [✅] (Mary) Test and verify teleOp knows correct position and heading after autonomous
- [✅] (Amelia) Create and Verify MVP parking route for all 4 positions
- [✅] Verify all autonomous routes saved in turtle format
- [✅] (Amelia) Create and VERIFY MVP+ routes to shoot 4 balls before parking
- [✅] (Mary) Test and verify teleOp knows the correct alliance after autonomous
- [✅] (Shrey and Carlos) Re-run Pedro Calibration
- [✅] Verify Red/Blue Alliance switch button working again (G1: share + circle)
- [ ] **Run foresight TUNER again**
- [✅] Verify we know how to use the deploy autos (without a reboot) method
- [ ] **Verify / Fix field-centric drive controls to not be backward after autonomous run**
- [ ] **FIX / Verify target steering button (G1: square) working**
- [ ] **Verify PathPlanning Blue stores the position correctly for teleop**
- [ ] Create MVP routes to shoot 4 balls and park in the new PathPlanner tool
- [ ] **Fix the names of the drive motors in the config file to be same as Pedro defaults**
- [ ] Make all auto routes start from the same position
- [ ] Make all auto parking routes enter parking zone from the side instead of straight in (to push alliance partner to the side if needed, not into the wall)
- [ ] Fix all auto parking positions to only use a small portion of parking zone, we don't need half the zone leave that space for teams with less precise robots
- [ ] Create alternate parking routines for main autos (park on TV half of parking zone even though started on Audience side of the field to work with alliance partners with limited auto options)
- [ ] Make all auto parking finish with de-pollinator facing away from the wall so if power drop the de-pollinator doesn't fall and touch the wall (removing leave points) 
- [ ] Add position update storage to stop method so that TeleOp always starts with correct position even when have to kill an auto early.
- [ ] Create MVP++ routes to shoot 4 balls and intake from garden or flower then shoot again and park
- [ ] Create Full Plan 1 RED - Audience route
- [ ] Create Full Plan 1 RED - TV side route
- [ ] Create Full Plan 2 RED - Audience route
- [ ] Create Full Plan 2 RED - TV side route
- [ ] Create Full Plan 3 RED - Audience route
- [ ] Create Full Plan 3 RED - TV side route
- [ ] Create Full Plan 1 BLUE - Audience and TV side routes
- [ ] Create Full Plan 2 BLUE - Audience and TV side routes
- [ ] Create Full Plan 3 BLUE - Audience and TV side routes

## ⚙️ Subsystems & Mechanisms ⚙️
- **Intake Subsystem (and De-Pollinator)**
  - [✅] Test depollinator control, determine optimum up/down values for servo
  - [✅] Verify ramp sensors working to detect presence of a ball (nectar or pollen)
  - [✅] Update the de-pollinator up position to be tighter to the chassis
  - [✅] (Carlos) Test intake gate servos
  - [✅] (Mary) Verify ramp sensors working to detect difference between Nectar versus Pollen
  - [✅] Tune intake velocity to be minimal needed to reduce battery drain
  - [✅] (Gianna) **Add amp load telemetry for intake motor, then collect amp data for different speeds**
  - [ ] Add motor current monitoring and Jam / Stall protection to the IntakeSubsystem.update() method to automatically stop the intake and alert the driver if a stall/jam is detected.
  
- **Transfer Subsystem**
  - [✅] Update color sensor logic to not update while the transfer subsystem is running (stop false arm detects)
  - [✅] Test encoder to determine correct tick/revolution value
  - [✅] Test ability to move forward or reverse 1 hole spot
  - [✅] Test ability to detect presence of a ball (nectar or pollen) in each slot
  - [✅] Test ability to detect difference of color between Nectar or Pollen in each slot
  - [✅] Move auto transfer logic from BiobuzzTeleOp to TransferSubsystem.update() method so can be reused in autonomous routes
  - [✅] (Shrey and Gianna) Add PIDF tuning for transfer system rotate CRServo
  - [✅] (Shrey and Gianna) Test and verify ability to move exactly 1 slot without overshooting in TeleOp
  - [✅] (Shrey and Gianna) Re-verify / fix transfer color sensors working and reporting correct ball counts when transfer stopped
  - [✅] (Mary) Fix / Verify transfer color sensors correctly identify Yellow, Red, or Blue
  - [✅] (Mary) Verify left/right color sensor configuration file has been corrected (was backward)
  - [ ] (Mary) Fix color sensor logic to not check for "enough light"
  - [ ] Add logic to only shoot 1 ball if in a mixed load situation even though user pressed shoot-4
  - [ ] **Add logic to auto switch Nectar/Pollen servo to the correct position based on ball color in next slot (right slot?)**
    

- **SHOOTER Subsystem**
  - [✅] Fix Shooter Nectar/Pollen Servo in BiobuzzTeleOp
  - [✅] (Carlos) Tune shooter nectar/pollen servo positions
  - [✅] (Carlos) Find a default hood angle that works for the auto wall spot, update SHOOTER_HOOD_DEFAULT in ShooterConfig.java
  - [✅] (Carlos) Find a default hood angle that works for the auto wall spot, update SHOOTER_HOOD_DEFAULT in ShooterConfig.java
  - [✅] Tune shooter pollen servo position
  - [ ] (Carlos) **Tune shooter nectar servo position**
  - [ ] **Determine best velocities and hood angles for several distances**
    - Update default values in ShooterConfig.java with these values 
    - See if can determine an optimum "curve" algorithm to use for shooting based on distance
      - https://mycurvefit.com/
      - Reference: https://www.youtube.com/watch?v=Ap1lBywv00M (aprilTag distance algorithm but relevant method for creating curve algorithm)
      - DOCUMENT this in a table and be sure to include in the log
  - [ ] Implement curve algorithm for auto setting shooting speeds and hood angles based on distance to active target
  - [ ] Implement flywheel jam and stall protections
    - Add velocity disparity monitoring (Math.abs(leftVel - rightVel) > THRESHOLD) and motor current monitoring (motor.getCurrent(CurrentUnit.AMPS)) in ShooterSubsystem.update() to automatically stop flywheels and alert the driver if a stall/jam is detected.

- **Turret Subsystem**
  - [ ] Integrate turret rotation motor and controls
  - [ ] Implement a PIDF tuner for the turret rotation motor
    - https://www.youtube.com/watch?v=55FDgyuhWTM
    - Implement an auto tracker capability to always have the turret pointed at the active target
    - Start with position based tracking, may add vision based tracking later  
  - [ ] Add motor current monitoring and Jam / Stall protection for the turret motor and alert the driver if a stall/jam is detected.

## 📷 Vision & Localization 📷
- [✅] (Gianna) Disable creation of the camera subsystem until they actually install the camera
- [ ] Verify camera is working on new BIOBUZZ robot once installed
  - Using the biobuzz.xml config file and the CameraTunerOpMode
  - May need to update biobuzz.xml config file for the actual camera ID**
- [ ] Determine the correct offset for the camera based on actual install location
- [ ] Add update logic to TeleOp to periodically update the Hive Up/Down info using camera without introducing lag to the system
- [ ] Create Test OpMode to calculate distance to target based on aprilTag size
  - Watch YouTube video explaining concept:  https://www.youtube.com/watch?v=Ap1lBywv00M
  - If works, then incorporate calculation into CameraSubsystem
- [ ] Add methods to utilize blob detection to orient robot towards biggest piles of pollen in auto

### 📷 Camera Distance Test Data 📷

| Real Distance | Camera Distance | Difference | Exposure | Gain | Notes |
| :---: | :---: | :---: | :---: | :---: | :--- |
| 24 in. | 30 in. | 6 in. | 1 ms | 100 | worked great |
| 36 in. | 41 in. | 5 in. | 1 ms | 100 | worked pretty good |
| 48 in. | 51 in. | 3 in. | 1 ms | 100 | detected almost all of the time |
| 54 in. | 57 in. | 3 in. | 1 ms | 100 | worked about half of the time |
| 57 in. | 60 in. | 3 in. | 1 ms | 100 | rarely worked |
| 60 in. | N/A | N/A | 1 ms | 100 | did not detect |
| 72 in. | N/A | N/A | 1 ms | 100 | did not detect |
| 84 in. | N/A | N/A | 1 ms | 100 | did not detect |

*Note: Consistent detection threshold cuts off around 48 in.*


## 📝 Reference Notes
* **Active Config:** Stored in `TeamCode/res/xml/biobuzz.xml`
* **Strategy Notes about auto routes (pictures):** Stored in `Strategy-Notes/`



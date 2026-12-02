# 🐏 🤖 ShearForce Software TO-DO Tasks 🤖 🐏

This file tracks the upcoming software tasks.

*Check off ✅ items as they are completed and tested on the robot.*


## BEFORE NEXT MEET
- [✅] Update Cheat Sheet (remove non-working functions)
- [✅] Create updated strategy sheets from Turtle files for all available AUTOs
- [ ] Reverify MVP routes working
- [ ] **Test and verify ability to move exactly 1 slot without overshooting in TeleOp**
- [ ] **Create and VERIFY MVP+ routes to shoot 4 balls before parking**
- [ ] Make sure laptops loaded with latest code
- [ ] **Re-run Pedro Calibration**
- [ ] Transfer STOP button not working anymore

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
- [ ] (Amelia) **Create and VERIFY MVP+ routes to shoot 4 balls before parking**
- [ ] Verify Red/Blue Alliance switch button working again (G1: share + circle)
- [✅] (Mary) **Test and verify teleOp knows the correct alliance after autonomous**
- [✅] (Mary) **Verify / Fix field-centric drive controls to not be backward after autonomous run**
- [ ] FIX / Verify target steering button (G1: square) working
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
- [ ] **Intake Subsystem (and De-Pollinator)**
  - [✅] Test depollinator control, determine optimum up/down values for servo
  - [✅] Verify ramp sensors working to detect presence of a ball (nectar or pollen)
  - [✅] Update the de-pollinator up position to be tighter to the chassis
  - [✅] (Carlos) Test intake gate servos
  - [✅] (Mary) **Verify ramp sensors working to detect difference between Nectar versus Pollen**
  - [ ] Tune intake velocity to be minimal needed to reduce battery drain
  - [ ] Add motor current monitoring and Jam / Stall protection to the IntakeSubsystem.update() method to automatically stop the intake and alert the driver if a stall/jam is detected.
  
- [ ] **Transfer Subsystem**
  - [✅] Update color sensor logic to not update while the transfer subsystem is running (stop false arm detects)
  - [✅] Test encoder to determine correct tick/revolution value
  - [✅] Test ability to move forward or reverse 1 hole spot
  - [✅] Test ability to detect presence of a ball (nectar or pollen) in each slot
  - [✅] Test ability to detect difference of color between Nectar or Pollen in each slot
  - [✅] Move auto transfer logic from BiobuzzTeleOp to TransferSubsystem.update() method so can be reused in autonomous routes
  - [✅] Add PIDF tuning for transfer system rotate CRServo
  - [ ] (Shrey and Gianna) **Test and verify ability to move exactly 1 slot without overshooting in TeleOp**
  - [ ] (Shrey and Gianna) Re-verify / fix transfer color sensors working and reporting correct ball counts when transfer stopped
  - [ ] Add logic to auto switch Nectar/Pollen servo to the correct position based on ball color in each slot
    - For mixed loads will need to auto shoot 1 at a time probably to allow time to switch servo positions 

- [ ] **SHOOTER Subsystem**
  - [✅] Fix Shooter Nectar/Pollen Servo in BiobuzzTeleOp
  - [✅] (Carlos) **Tune shooter nectar/pollen servo positions**
  - [✅] (Carlos) **Find a default hood angle that works for the auto wall spot, update SHOOTER_HOOD_DEFAULT in ShooterConfig.java**
  - [ ] Determine best velocities and hood angles for several distances
    - Update default values in ShooterConfig.java with these values 
    - See if can determine an optimum "curve" algorithm to use for shooting based on distance
      - https://mycurvefit.com/
      - Reference: https://www.youtube.com/watch?v=Ap1lBywv00M (aprilTag distance algorithm but relevant method)
      - DOCUMENT this in the log
  - [ ] Implement curve algorithm for auto setting shooting speeds and hood angles based on distance to target
  - [ ] Integrate turret rotation motor and controls
  - [ ] Implement a PIDF tuner for the turret rotation motor
  - [ ] Implement an auto tracker capability to always have the turret pointed at the target
    - will need special logic to know when to switch to the other target (have to use the camera to know) 
  - [ ] Implement flywheel jam and stall protections
    - Add velocity disparity monitoring (Math.abs(leftVel - rightVel) > THRESHOLD) and motor current monitoring (motor.getCurrent(CurrentUnit.AMPS)) in ShooterSubsystem.update() to automatically stop flywheels and alert the driver if a stall/jam is detected.
  - [ ] Add motor current monitoring and Jam / Stall protection for the turret motor and alert the driver if a stall/jam is detected.
  
- [ ] **Intake + Transfer Combo Testing**
  - [✅] Add ability to auto advance transfer subsystem to next slot when intake is on and ball detected in bottom spot
  - [✅] Add ability to auto turn off intake when all slots are filled
  - [ ] Test and verify wrong color Nectar never slips in
  - [ ] Test and verify never hold more than 4 game elements
  
- [ ] **Intake + Transfer + Shooter Combo Testing**


## 📷 Vision & Localization 📷
- [ ] Verify camera is working on new BIOBUZZ robot once installed
  - Using the biobuzz.xml config file and the CameraTunerOpMode
  - May need to update biobuzz.xml config file for the actual camera ID**
- [ ] Determine the correct offset for the camera based on actual install location
- [ ] Add update logic to TeleOp to periodically update the Hive Up/Down info using camera without introducing lag to the system
- [ ] Create Test OpMode to calculate distance to target based on aprilTab size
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



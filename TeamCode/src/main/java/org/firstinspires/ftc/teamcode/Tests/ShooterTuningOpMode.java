package org.firstinspires.ftc.teamcode.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.ShooterConfig;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.TransferConfig;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.TransferSubsystem;

import java.util.Locale;

/*
OpMode for live PIDF tuning and graph plotting of the dual flywheel shooter system via FTC Dashboard.

Target Hardware:
- Motors: goBilda 5203 Series 1:1 Yellow Jacket (6000 RPM max, 28 CPR)
- Initial Target: 1750 RPM = 816.7 ticks/sec

FTC Dashboard Instructions:
1. Connect laptop to Robot Wi-Fi.
2. Open Browser: http://192.168.43.1:8080/dash
3. Open Graph Panel and enable:
   - Target Velocity
   - Left Velocity
   - Right Velocity
   - Average Velocity
4. Edit PIDF values in 'ShooterConfig' (press Enter or click Save Config to apply):
   a. F = 12.64 (Feedforward initialized for 1:1 motor)
   b. Increase P until speed reaches target quickly without excessive overshoot.
   c. Increase D to dampen overshoot / oscillations.
   d. Add small I if steady-state error remains under load.
5. Controls Summary:
   - G1 Cross (A): Feed/Shoot 1 Ball (Rotate Transfer 1 Slot Forward)
   - G1 Left Trigger / G2 Left Bumper: Shoot All Balls (Rotate Transfer 5 Slots Forward)
   - G1 Right Trigger: Toggle Pollen / Nectar Servo Position
   - G1 Circle (B): Toggle Flywheels ON / OFF
   - G1 Triangle (Y): Toggle Target Speed (Low / High Velocity)
   - G1 Square (X): Cycle PIDF Adjustment Step Size
   - G1 Left / Right Bumpers: Decrease / Increase Target Velocity
   - G1 D-Pad Up / Down: Increase / Decrease P Gain
   - G1 D-Pad Left / Right: Increase / Decrease F Gain
   - G1 Left / Right Stick Y: Adjust Pollen / Nectar Servo Positions
   - G2 Left / Right Stick Y: Adjust Hood MAX / MIN Positions
   - G2 Right Bumper: Load 1 Ball (Rotate 1 Slot Reverse)
   - G2 Square (X): Emergency Stop Transfer
 */
@Utility(name = "Shooter PIDF Tuner", description = "Testing Shooter PIDF Tuning & Transfer Feed Controls")
@SuppressWarnings("unused")
public class ShooterTuningOpMode extends LinearOpMode {

    private static final double VELOCITY_STEP_TICKS = 50.0; // ~107 RPM step change

    private boolean lastLeftStickUp = false;
    private boolean lastLeftStickDown = false;
    private boolean lastRightStickUp = false;
    private boolean lastRightStickDown = false;
    private boolean lastLeftStickUp2 = false;
    private boolean lastLeftStickDown2 = false;
    private boolean lastRightStickUp2 = false;
    private boolean lastRightStickDown2 = false;

    private boolean lastRightTrigger = false;
    private boolean isPollenMode = false;

    private final double[] stepSizes = {10.0, 1.0, 0.05, 0.001, 0.0001};
    private int stepIndex = 1;

    @Override
    public void runOpMode() throws InterruptedException {
        // Wrap Driver Station telemetry and FTC Dashboard telemetry together
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Temporarily disable auto-transfer logic during shooter tuning
        TransferConfig.AUTO_TRANSFER = false;

        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, intake, shooter);

        telemetry.addLine("=== Shooter PIDF & Transfer Tuner ===");
        telemetry.addLine("Open http://192.168.43.1:8080/dash");
        telemetry.addLine("Edit values in category: ShooterConfig");
        telemetry.addLine("--------------------------------------------------");
        telemetry.addLine("G1 Cross (A): Shoot 1 Ball (Rotate Transfer 1 Slot Forward)");
        telemetry.addLine("G1 Left Trigger / G2 LB: Shoot All Balls (Rotate 5 Slots Forward)");
        telemetry.addLine("G1 Right Trigger: Toggle Pollen / Nectar Servo Position");
        telemetry.addLine("G1 Circle (B): Toggle Flywheels ON / OFF");
        telemetry.addLine("G1 Triangle (Y): Toggle Low / High Target Speed");
        telemetry.addLine("G1 Square (X): Cycle PIDF Step Size");
        telemetry.addLine("G1 LB / RB: Decrease / Increase Target Velocity");
        telemetry.addLine("G1 D-Pad Up / Down: Adjust P Gain (+/-)");
        telemetry.addLine("G1 D-Pad Left / Right: Adjust F Gain (+/-)");
        telemetry.addLine("G1 Left / Right Stick Y: Adjust Pollen / Nectar Positions");
        telemetry.addLine("G2 Left / Right Stick Y: Adjust Hood MAX / MIN Positions");
        telemetry.addLine("G2 Right Bumper: Load 1 Ball (Rotate 1 Slot Reverse)");
        telemetry.addLine("G2 Square (X): Emergency Stop Transfer");
        telemetry.update();

        waitForStart();

        // Force the dashboard to push its current web-client values into your code's memory registers
        FtcDashboard.getInstance().updateConfig();

        // Start flywheels initially
        shooter.startFlywheels();
        shooter.hoodDefaultPosition();

        while (opModeIsActive()) {
            // Update subsystem states
            shooter.update();
            transfer.update();

            // --- TRANSFER FEED CONTROLS ---

            // G1 Cross (A) or G2 Cross: Feed / Shoot 1 Ball forward
            if (gamepad1.crossWasPressed() || gamepad1.aWasPressed() || gamepad2.crossWasPressed() || gamepad2.aWasPressed()) {
                transfer.Shoot1Ball();
            }

            // G1 Left Trigger (> 0.2) or G2 Left Bumper: Shoot All Balls forward
            if (gamepad1.left_trigger > 0.2 || gamepad2.leftBumperWasPressed()) {
                transfer.ShootAllBalls();
            }

            // G2 Right Bumper: Load 1 Ball reverse
            if (gamepad2.rightBumperWasPressed()) {
                transfer.Load1Ball();
            }

            // G2 Square (X): Emergency Stop Transfer
            if (gamepad2.squareWasPressed() || gamepad2.xWasPressed()) {
                transfer.stop();
            }

            // --- SHOOTER SERVO FEED POSITION CONTROLS ---

            // Right Trigger: Toggle between Pollen and Nectar positions
            boolean currentRightTrigger = gamepad1.right_trigger > 0.2;
            if (currentRightTrigger && !lastRightTrigger) {
                isPollenMode = !isPollenMode;
            }
            lastRightTrigger = currentRightTrigger;

            if (isPollenMode) {
                shooter.setPollenPosition();
            } else {
                shooter.setNectarPosition();
            }

            // --- FLYWHEEL TOGGLE ---

            // Circle button toggles flywheels on/off
            if (gamepad1.circleWasPressed() || gamepad1.bWasPressed()) {
                if (shooter.isRunning()) {
                    shooter.stopFlywheels();
                } else {
                    shooter.startFlywheels();
                }
            }

            // --- PIDF GAIN MANUAL TUNING ---

            // D-Pad Left / Right: Adjust Feed Forward (F) gain
            if (gamepad1.dpadLeftWasPressed()) {
                ShooterConfig.F += stepSizes[stepIndex];
            } else if (gamepad1.dpadRightWasPressed()) {
                ShooterConfig.F -= stepSizes[stepIndex];
            }

            // D-Pad Up / Down: Adjust Proportional (P) gain
            if (gamepad1.dpadUpWasPressed()) {
                ShooterConfig.P += stepSizes[stepIndex];
            } else if (gamepad1.dpadDownWasPressed()) {
                ShooterConfig.P -= stepSizes[stepIndex];
            }

            // Square button: Cycle step size
            if (gamepad1.squareWasPressed() || gamepad1.xWasPressed()) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }

            // Triangle button: Toggle target velocity between slow and fast
            if (gamepad1.triangleWasPressed() || gamepad1.yWasPressed()) {
                if (shooter.getTargetVelocity() >= (ShooterConfig.DEFAULT_HIGH_VELOCITY - ShooterConfig.VELOCITY_TOLERANCE)) {
                    shooter.setVelocity(ShooterConfig.DEFAULT_LOW_VELOCITY);
                } else {
                    shooter.setVelocity(ShooterConfig.DEFAULT_HIGH_VELOCITY);
                }
            }

            // Left and Right Bumpers: Adjust target velocity in increments
            if (gamepad1.rightBumperWasPressed()) {
                double newVel = shooter.getTargetVelocity() + VELOCITY_STEP_TICKS;
                shooter.setVelocity(newVel);
            } else if (gamepad1.leftBumperWasPressed()) {
                double newVel = Math.max(0.0, shooter.getTargetVelocity() - VELOCITY_STEP_TICKS);
                shooter.setVelocity(newVel);
            }

            // --- GAMEPAD 1 SERVO TUNE (Pollen & Nectar Positions) ---

            boolean currentLeftStickUp = gamepad1.left_stick_y < -0.1;
            boolean currentLeftStickDown = gamepad1.left_stick_y > 0.1;

            if (currentLeftStickUp && !lastLeftStickUp) {
                ShooterConfig.SHOOTER_SERVO_SHOOT_POLLEN_POSITION = Range.clip(ShooterConfig.SHOOTER_SERVO_SHOOT_POLLEN_POSITION + 0.01, 0.0, 1.0);
            } else if (currentLeftStickDown && !lastLeftStickDown) {
                ShooterConfig.SHOOTER_SERVO_SHOOT_POLLEN_POSITION = Range.clip(ShooterConfig.SHOOTER_SERVO_SHOOT_POLLEN_POSITION - 0.01, 0.0, 1.0);
            }
            lastLeftStickUp = currentLeftStickUp;
            lastLeftStickDown = currentLeftStickDown;

            boolean currentRightStickUp = gamepad1.right_stick_y < -0.1;
            boolean currentRightStickDown = gamepad1.right_stick_y > 0.1;

            if (currentRightStickUp && !lastRightStickUp) {
                ShooterConfig.SHOOTER_SERVO_SHOOT_NECTAR_POSITION = Range.clip(ShooterConfig.SHOOTER_SERVO_SHOOT_NECTAR_POSITION + 0.05, 0.0, 1.0);
            } else if (currentRightStickDown && !lastRightStickDown) {
                ShooterConfig.SHOOTER_SERVO_SHOOT_NECTAR_POSITION = Range.clip(ShooterConfig.SHOOTER_SERVO_SHOOT_NECTAR_POSITION - 0.05, 0.0, 1.0);
            }
            lastRightStickUp = currentRightStickUp;
            lastRightStickDown = currentRightStickDown;

            // --- GAMEPAD 2 HOOD TUNE (MAX & MIN Positions) ---

            boolean currentLeftStickUp2 = gamepad2.left_stick_y < -0.1;
            boolean currentLeftStickDown2 = gamepad2.left_stick_y > 0.1;

            if (currentLeftStickUp2 && !lastLeftStickUp2) {
                ShooterConfig.SHOOTER_HOOD_MAX = Range.clip(ShooterConfig.SHOOTER_HOOD_MAX + 0.05, 0.0, 1.0);
                shooter.hoodMaxPosition();
            } else if (currentLeftStickDown2 && !lastLeftStickDown2) {
                ShooterConfig.SHOOTER_HOOD_MAX = Range.clip(ShooterConfig.SHOOTER_HOOD_MAX - 0.05, 0.0, 1.0);
                shooter.hoodMaxPosition();
            }
            lastLeftStickUp2 = currentLeftStickUp2;
            lastLeftStickDown2 = currentLeftStickDown2;

            boolean currentRightStickUp2 = gamepad2.right_stick_y < -0.1;
            boolean currentRightStickDown2 = gamepad2.right_stick_y > 0.1;

            if (currentRightStickUp2 && !lastRightStickUp2) {
                ShooterConfig.SHOOTER_HOOD_MIN = Range.clip(ShooterConfig.SHOOTER_HOOD_MIN + 0.05, 0.0, 1.0);
                shooter.hoodMinPosition();
            } else if (currentRightStickDown2 && !lastRightStickDown2) {
                ShooterConfig.SHOOTER_HOOD_MIN = Range.clip(ShooterConfig.SHOOTER_HOOD_MIN - 0.05, 0.0, 1.0);
                shooter.hoodMinPosition();
            }
            lastRightStickUp2 = currentRightStickUp2;
            lastRightStickDown2 = currentRightStickDown2;

            // --- TELEMETRY BROADCAST ---

            StringBuilder atSpeedMsg = new StringBuilder(shooter.isAtSpeed() ? "TRUE" : "FALSE");
            if (shooter.getLastTimeToSpeed() >= 0) {
                atSpeedMsg.append(String.format(Locale.US, " (time to speed: %.3f s)", shooter.getLastTimeToSpeed()));
            }

            StringBuilder flywheelsMsg = new StringBuilder(shooter.isRunning() ? "RUNNING" : "STOPPED");
            if (shooter.getLastStartupTime() >= 0) {
                flywheelsMsg.append(String.format(Locale.US, " (startup time: %.3f s)", shooter.getLastStartupTime()));
            }

            double targetRpm = (shooter.getTargetVelocity() * 60.0) / ShooterConfig.MOTOR_ENCODER_TICKS_PER_REVOLUTION;
            double averageRpm = (shooter.getAverageVelocity() * 60.0) / ShooterConfig.MOTOR_ENCODER_TICKS_PER_REVOLUTION;
            double currentVelocityError = shooter.getTargetVelocity() - shooter.getAverageVelocity();
            double currentRPMError = targetRpm - averageRpm;

            telemetry.addData("Target Velocity", "%.1f ticks/s (Target RPM: %.1f)", shooter.getTargetVelocity(), targetRpm);
            telemetry.addData("Average Velocity", "%.1f ticks/s (Avg RPM: %.1f)", shooter.getAverageVelocity(), averageRpm);
            telemetry.addData("Left / Right Velocity", "L: %.1f | R: %.1f", shooter.getLeftVelocity(), shooter.getRightVelocity());
            telemetry.addData("Velocity Error", "%.2f ticks/sec (%.2f RPM)", currentVelocityError, currentRPMError);
            telemetry.addData("At Speed", atSpeedMsg.toString());
            telemetry.addData("Flywheels Status", flywheelsMsg.toString());
            telemetry.addData("Transfer State", "Power: %.2f | Raw Ticks: %.0f", transfer.getPower(), transfer.getRawTicks());
            telemetry.addData("Pollen/Nectar Servos", "Mode: %s | Pollen: %.2f | Nectar: %.2f", isPollenMode ? "POLLEN" : "NECTAR", ShooterConfig.SHOOTER_SERVO_SHOOT_POLLEN_POSITION, ShooterConfig.SHOOTER_SERVO_SHOOT_NECTAR_POSITION);
            telemetry.addData("Hood Servos", "MAX: %.2f | MIN: %.2f", ShooterConfig.SHOOTER_HOOD_MAX, ShooterConfig.SHOOTER_HOOD_MIN);
            telemetry.addData("PIDF P Gain", "%.4f (G1 D-Pad Up/Down)", ShooterConfig.P);
            telemetry.addData("PIDF F Gain", "%.4f (G1 D-Pad Left/Right)", ShooterConfig.F);
            telemetry.addData("Step Size", "%.4f (G1 Square)", stepSizes[stepIndex]);

            telemetry.addLine("--------------------------------------------------");
            telemetry.addLine("=== Shooter PIDF & Transfer Tuner CONTROLS ===");
            telemetry.addLine("G1 Cross (A): Feed/Shoot 1 Ball (Rotate Transfer 1 Slot Forward)");
            telemetry.addLine("G1 Left Trigger / G2 LB: Shoot All Balls (Rotate 5 Slots Forward)");
            telemetry.addLine("G1 Right Trigger: Toggle Pollen / Nectar Servo Position");
            telemetry.addLine("G1 Circle (B): Toggle Flywheels ON / OFF");
            telemetry.addLine("G1 Triangle (Y): Toggle Target Speed (Low / High Velocity)");
            telemetry.addLine("G1 Square (X): Cycle PIDF Adjustment Step Size");
            telemetry.addLine("G1 LB / RB: Decrease / Increase Target Velocity");
            telemetry.addLine("G1 D-Pad Up / Down: Adjust P Gain (+/-)");
            telemetry.addLine("G1 D-Pad Left / Right: Adjust F Gain (+/-)");
            telemetry.addLine("G1 Left / Right Stick Y: Adjust Pollen / Nectar Servo Positions");
            telemetry.addLine("G2 Left / Right Stick Y: Adjust Hood MAX / MIN Positions");
            telemetry.addLine("G2 Right Bumper: Load 1 Ball (Rotate 1 Slot Reverse)");
            telemetry.addLine("G2 Square (X): Emergency Stop Transfer");

            telemetry.update();
        }

        shooter.stopFlywheels();
        transfer.stop();
    }
}

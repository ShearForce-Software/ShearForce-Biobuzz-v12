package org.firstinspires.ftc.teamcode.ivy.example;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Biobuzz.pedro.Constants;

/**
 * Drive with Pedro and run the intake with commands started and stopped by buttons.
 *   left stick: drive (robot-centric)    right stick x: turn
 *   right bumper (held): intake in       left bumper (held): intake out
 */
@TeleOp(name = "Ivy: Example TeleOp", group = "Example")
public class ExampleIvyTeleOp extends OpMode {

    private Follower follower;
    private Command intakeIn, intakeOut;

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        intakeIn = intake.holdInCommand();
        intakeOut = intake.holdOutCommand();
    }

    @Override
    public void loop() {
        // While held: schedule on press, cancel on release.
        if (gamepad1.rightBumperWasPressed()) intakeIn.schedule();
        if (gamepad1.rightBumperWasReleased()) intakeIn.cancel();
        if (gamepad1.leftBumperWasPressed()) intakeOut.schedule();
        if (gamepad1.leftBumperWasReleased()) intakeOut.cancel();

        // Pedro's robot-centric drive: forward, left, counter-clockwise. Sticks are negative when pushed up / right.
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        follower.update();
        Scheduler.execute();
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
    }

    @Override
    public void stop() {
        Scheduler.reset();
    }
}

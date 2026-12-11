package org.firstinspires.ftc.teamcode.ivy.example;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * An example launcher: a flywheel motor held at a speed by the hub's velocity control, and a feeder motor
 * that pushes everything the robot holds into it. Change the numbers for your launcher.
 *
 * In PathPlanner: spinUp early (it finishes at once and the wheel keeps spinning, so the robot drives on),
 * shootAll once in place, spinDown at the end.
 */
public class Launcher {

    /** Flywheel speed, encoder ticks per second. Find yours by trying shots. */
    public static double SPEED_TPS = 1500;
    /** Within this of SPEED_TPS is at speed. */
    public static double TOLERANCE_TPS = 50;
    /** If not at speed after this long (a low battery), feed anyway. */
    public static double SPIN_UP_TIMEOUT_MS = 2000;
    /** How long the feeder runs: long enough to empty the robot. */
    public static double FEED_MS = 1500;

    private final DcMotorEx launcher;
    private final DcMotor feeder;

    /** "launcher" and "feeder" are the motors' names in the robot's configuration on the Driver Hub. */
    public Launcher(HardwareMap hardwareMap) {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);   // setVelocity needs the encoder
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // let the wheel coast down
        feeder = hardwareMap.get(DcMotor.class, "feeder");
    }

    public void spin()       { launcher.setVelocity(SPEED_TPS); }
    public void spinStop()   { launcher.setVelocity(0); }
    public void feed()       { feeder.setPower(1); }
    public void feedStop()   { feeder.setPower(0); }
    public boolean atSpeed() { return Math.abs(launcher.getVelocity() - SPEED_TPS) < TOLERANCE_TPS; }

    /** Start the flywheel and finish at once. */
    public Command spinUpCommand()   { return instant(this::spin).requiring(this); }
    public Command spinDownCommand() { return instant(() -> { spinStop(); feedStop(); }).requiring(this); }

    /** Spin up if not already, wait until at speed, feed for FEED_MS. The feeder stops even if interrupted. */
    public Command shootAllCommand() {
        return sequential(
                instant(this::spin),
                race(waitUntil(this::atSpeed), waitMs(SPIN_UP_TIMEOUT_MS)),
                deadline(waitMs(FEED_MS), infinite(this::feed).setEnd(end -> feedStop()))
        ).requiring(this);
    }
}

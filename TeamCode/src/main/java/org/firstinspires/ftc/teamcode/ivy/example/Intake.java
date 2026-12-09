package org.firstinspires.ftc.teamcode.ivy.example;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pathplanner.IntakeLoad;

/**
 * An example mechanism: one motor that pulls game pieces in or pushes them out. Ivy has no Subsystem
 * class: any object can be a requirement, so every command that moves the motor requires this Intake,
 * and two of them never run at once (the newer one interrupts the older).
 *
 * The methods do the work; the commands wrap them for gamepad buttons and PathPlanner named commands.
 *
 * held(): is anything in, from the motor's current (IntakeLoad). Call update() every loop; tune
 * LOAD.MARGIN_AMPS on your robot.
 */
public class Intake {

    public static final double POWER = 1.0;

    public static final IntakeLoad.Settings LOAD = new IntakeLoad.Settings();

    private final DcMotorEx motor;
    private final IntakeLoad load = new IntakeLoad(LOAD);

    /** "intake" is the motor's name in the robot's configuration on the Driver Hub. */
    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "intake");
        motor.setDirection(DcMotorSimple.Direction.FORWARD);   // flip if "in" pushes out
    }

    public void in()   { motor.setPower(POWER); }
    public void out()  { motor.setPower(-POWER); }
    public void stop() { motor.setPower(0); }

    /** True when something is in the intake. Read it with the intake running and away from the pickup. */
    public boolean held() { return load.held(); }

    /** Every loop. Reading the current costs a hub read (a few ms). */
    public void update() {
        load.update(motor.getCurrent(CurrentUnit.AMPS), motor.getPower(), System.currentTimeMillis());
    }

    /** Turn on and finish at once; the intake keeps running until told otherwise. */
    public Command inCommand()   { return instant(this::in).requiring(this); }
    public Command outCommand()  { return instant(this::out).requiring(this); }
    public Command stopCommand() { return instant(this::stop).requiring(this); }

    /** In for as long as the command runs, then stop: for a held button, or a Deadline group in PathPlanner. */
    public Command holdInCommand()  { return infinite(this::in).setEnd(end -> stop()).requiring(this); }
    public Command holdOutCommand() { return infinite(this::out).setEnd(end -> stop()).requiring(this); }
}

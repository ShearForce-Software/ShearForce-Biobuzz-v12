package org.firstinspires.ftc.teamcode.ivy.example;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.ivy.IvyPathPlannerOpMode;
import org.firstinspires.ftc.teamcode.pathplanner.NamedCommands;

/**
 * Runs any auto in PathPlanner's "Example" auto folder. Pick it with the D-pad during INIT.
 *
 * The names below are what students type in PathPlanner's Named Command boxes:
 * intakeIn, intakeOut, intakeStop, intakeHold, spinUp, shootAll, spinDown; the conditions ifIntakeLoaded
 * and ifIntakeEmpty; and every robot's waitUntilStopped and waitUntilTimeLeft<N> (PathPlannerOpMode). The same names as ExampleSolversAuto, so the same
 * PathPlanner autos run on either library.
 */
@Autonomous(name = "Ivy: PathPlanner Auto", group = "Example", preselectTeleOp = "Ivy: Example TeleOp")
public class ExampleIvyAuto extends IvyPathPlannerOpMode {

    private Intake intake;

    @Override
    protected String autoFolder() {
        return "Example";
    }

    @Override
    protected void registerCommands(NamedCommands<Command> commands) {
        intake = new Intake(hardwareMap);
        commands.register("intakeIn", intake::inCommand)
                .register("intakeOut", intake::outCommand)
                .register("intakeStop", intake::stopCommand)
                .register("intakeHold", intake::holdInCommand)
                .condition("ifIntakeLoaded", intake::held)
                .condition("ifIntakeEmpty", () -> !intake.held());
        Launcher launcher = new Launcher(hardwareMap);
        commands.register("spinUp", launcher::spinUpCommand)
                .register("shootAll", launcher::shootAllCommand)
                .register("spinDown", launcher::spinDownCommand);
    }

    /** Ivy has no subsystem periodic(): update the intake's load here. */
    @Override
    protected void periodic() {
        intake.update();
    }
}

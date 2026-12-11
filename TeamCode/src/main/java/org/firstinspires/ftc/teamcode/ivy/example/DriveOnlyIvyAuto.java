package org.firstinspires.ftc.teamcode.ivy.example;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.ivy.IvyPathPlannerOpMode;
import org.firstinspires.ftc.teamcode.pathplanner.NamedCommands;

/**
 * The first auto to run: drivetrain and Pinpoint only, no mechanisms. Runs the autos in PathPlanner's
 * "Drive Only" auto folder ("Drive Test": the example's leave-and-park drive). Tune Pedro first.
 */
@Autonomous(name = "Ivy: Drive Only Auto", group = "Example")
public class DriveOnlyIvyAuto extends IvyPathPlannerOpMode {

    @Override
    protected String autoFolder() {
        return "Drive Only";
    }

    @Override
    protected void registerCommands(NamedCommands<Command> commands) {
        // No mechanisms: only every robot's waitUntilStopped and waitUntilTimeLeft<N>.
    }
}

package org.firstinspires.ftc.teamcode.Biobuzz.Auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import com.qualcomm.hardware.lynx.LynxModule;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Biobuzz.pedro.Constants;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.MatchConfig;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.TransferSubsystem;

import java.util.List;

// Pedro 3 + Ivy Core Framework Imports
// Static Ivy Command Structure Imports

@Autonomous(name = "Red-TV-SHOOT-N-Park", group = "Red_TV_Side", preselectTeleOp = "BIOBUZZ TeleOp")
@SuppressWarnings("unused") // Eliminates the "class never used" warning
public class RedTVShootNPark extends LinearOpMode {
    //For Sharing-plan-2
    private Follower follower;
    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Enable bulk caching on all REV Lynx modules (AUTO mode)
        List<LynxModule> allModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allModules) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        MatchConfig.allianceColor = MatchConfig.AllianceColor.RED;
        // Instantiate subsystems
        follower = Constants.createFollower(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, intake, shooter);

        ElapsedTime matchTimer = new ElapsedTime();

        // Target Poses
        Pose startPose = new Pose(60, 135, Math.toRadians(0));
        Pose parkPose = new Pose(11, 120, Math.toRadians(0));

        // Set starting pose
        follower.setPose(startPose);

        // Pedro 3 Path API: Paths replace PathChain completely
        Path startToPark = curve(startPose,
                new Pose(53.7,103, Math.toRadians(0)),
                parkPose).linear(startPose, parkPose);



        // Build the Ivy Autonomous Command Sequence
        schedule(
                sequential(
                        instant(matchTimer::reset),
                        waitMs(15000),
                        transfer.shootAllBallsCommand(),
                        waitMs(100),

                        parallel(
                                shooter.stopFlywheelsCommand(),
                                intake.turnOffCommand(),
                                transfer.stopCommand(),
                                follow(follower, startToPark)



                        // Save final pose for TeleOp
                        ),
                        instant(() -> MatchConfig.currentPose = follower.pose())
                )
        );
        shooter.setPollenPosition();
        shooter.hoodDefaultPosition();
        intake.depollinatorUp();

        waitForStart();
        matchTimer.reset();

        shooter.startFlywheels();

        // Execution loop
        while (opModeIsActive() && !isStopRequested()) {
            follower.update();
            transfer.update();
            shooter.update();
            Scheduler.execute();
        }
    }
}

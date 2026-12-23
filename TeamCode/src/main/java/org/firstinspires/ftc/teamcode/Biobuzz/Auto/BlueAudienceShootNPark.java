package org.firstinspires.ftc.teamcode.Biobuzz.Auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.hardware.lynx.LynxModule;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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

@Autonomous(name = "Blue-Audience-Shoot-n-Park", group = "blue_Audience_Side", preselectTeleOp = "BIOBUZZ TeleOp")
@Disabled
//@SuppressWarnings("unused") // Eliminates the "class never used" warning
public class BlueAudienceShootNPark extends LinearOpMode {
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

        MatchConfig.allianceColor = MatchConfig.AllianceColor.BLUE;
        // Instantiate subsystems
        follower = Constants.createFollower(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, intake, shooter);

        ElapsedTime matchTimer = new ElapsedTime();

        // Start non-blocking background thread for color sensor updates
        transfer.startColorSensorThread();

        // Target Poses
        Pose startPose = new Pose(83, 12, Math.toRadians(180));
        Pose parkPose = new Pose(130, 23, Math.toRadians(180));

        // Set starting pose
        follower.setPose(startPose);

        // Pedro 3 Path API: Paths replace PathChain completely
        Path startToPark = curve(startPose
                , new Pose(105, 23, Math.toRadians(180))
                , parkPose).linear(startPose, parkPose);

        // Build the Ivy Autonomous Command Sequence
        schedule(
                sequential(
                        instant(matchTimer::reset),

                        // Wait 500ms to allow shooter flywheels to reach target velocity
                        waitMs(15000),

                        // Shoot pre-loaded balls
                        transfer.shootAllBallsCommand(),
                        waitMs(100),

                        // Drive to park spot while stopping mechanisms in parallel
                        parallel(
                                shooter.stopFlywheelsCommand(),
                                intake.turnOffCommand(),
                                transfer.stopCommand(),
                                follow(follower, startToPark)
                        ),

                        // Save final pose for TeleOp
                        instant(() -> MatchConfig.currentPose = follower.pose())
                )
        );

        // initialize the servos to the correct positions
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

        // Clean up background thread on exit
        transfer.stopColorSensorThread();
    }
}

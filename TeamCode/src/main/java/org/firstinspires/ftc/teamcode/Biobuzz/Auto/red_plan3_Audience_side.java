package org.firstinspires.ftc.teamcode.Biobuzz.Auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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

// Pedro 3 + Ivy Core Framework Imports
// Static Ivy Command Structure Imports

@Autonomous(name = "RED plan3 Audience Side", group = "Red_Audience_Side", preselectTeleOp = "BIOBUZZ TeleOp")
@Disabled
@SuppressWarnings("unused") // Eliminates the "class never used" warning
public class red_plan3_Audience_side extends LinearOpMode {
    private Follower follower;
    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Record alliance color in MatchConfig
        MatchConfig.allianceColor = MatchConfig.AllianceColor.RED;

        // Instantiate subsystems
        follower = Constants.create(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, intake);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        ElapsedTime matchTimer = new ElapsedTime();

        // Target Poses
        Pose startPose = new Pose(41, 10, 0);
        Pose shootPose = new Pose(40, 10, Math.toRadians(0));
        Pose drivePose2 = new Pose(10, 10, Math.toRadians(90));
        Pose shootPose2 = new Pose(49, 30, Math.toRadians(0));
        Pose drivePose = new Pose(26, 30, Math.toRadians(0));
        Pose drivePose3 = new Pose(26, 92, Math.toRadians(0));
        Pose shootPose3 = new Pose(42, 92, Math.toRadians(0));
        Pose drivePose4 = new Pose(10, 92, Math.toRadians(0));
        Pose parkPoint = new Pose(10, 101, Math.toRadians(0));
        // Set starting pose
        follower.setPose(startPose);

        // Pedro 3 Path API: Paths replace PathChain completely
        Path driveToShoot1 = line(startPose, shootPose).linear(startPose,shootPose);
        Path driveToGarden = line(shootPose, drivePose2).linear(shootPose, drivePose2);
        Path driveToShoot2 = line(drivePose2, shootPose2).linear(drivePose2, shootPose2);
        Path retreat = line(shootPose2, drivePose).linear(shootPose2, drivePose);
        Path driveToEnd = line(drivePose, drivePose3).linear(drivePose, drivePose3);
        Path driveToShoot3 = line(drivePose3, shootPose3).linear(drivePose3, shootPose3);
        Path retreat2 = line(shootPose3, drivePose4).linear(shootPose3, drivePose4);
        Path driveToPark = line(drivePose4, parkPoint).linear(drivePose4, parkPoint);
        // Build the Ivy Autonomous Command Sequence
        schedule(
                sequential(
                        instant(matchTimer::reset),

                        // Segment 1: Drive to Shoot 1 & Shoot
                        follow(follower, driveToShoot1),
                        transfer.shootAllBallsCommand(),


                        // Segment 2: Drive to Shoot 2 & Shoot
                        follow(follower, driveToGarden),
                        follow(follower, driveToShoot2),
                        transfer.shootAllBallsCommand(),
                        follow(follower,retreat),

                        // Segment 3: Drive to opposite side
                        follow(follower, driveToEnd),
                        follow(follower, driveToShoot3),
                        transfer.shootAllBallsCommand(),
                        follow(follower, retreat2),

                        // Segment 4: Drive to Park
                        follow(follower, driveToPark),


                        // Save final pose for TeleOp
                        instant(() -> MatchConfig.currentPose = follower.pose())
                )
        );

        // Start non-blocking background thread for color sensor updates
        transfer.startColorSensorThread();

        waitForStart();
        matchTimer.reset();

        shooter.startFlywheels();

        // Execution loop
        while (opModeIsActive() && !isStopRequested()) {
            follower.update();
            transfer.update();
            Scheduler.execute();
        }

        // Clean up background thread on exit
        transfer.stopColorSensorThread();
    }
}

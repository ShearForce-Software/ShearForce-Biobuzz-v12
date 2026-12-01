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

@Autonomous(name = "RED plan3 TV side", group = "Red_TV_Side", preselectTeleOp = "BIOBUZZ TeleOp")
@Disabled
@SuppressWarnings("unused") // Eliminates the "class never used" warning
public class red_plan3_TV_side extends LinearOpMode {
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
        Pose startPose = new Pose(63, 135, 0);
        Pose collectPollen = new Pose(49, 126, Math.toRadians(90));
        Pose shootPose = new Pose(60, 134, Math.toRadians(90));
        Pose oppositeShoot = new Pose(60, 20, Math.toRadians(180));
        Pose drivePose = new Pose(60, 120, Math.toRadians(0));
        Pose drivePose1 = new Pose(10, 120, Math.toRadians(0));
        Pose parkPose = new Pose(10, 107, Math.toRadians(0));

        // Set starting pose
        follower.setPose(startPose);

        // Pedro 3 Path API: Paths replace PathChain completely
        Path driveToShoot1 = line(startPose, collectPollen).linear(startPose,collectPollen);
        Path collectPollenDrive = line(collectPollen, shootPose).linear(collectPollen,shootPose);
        Path oppositeSide = line(shootPose, oppositeShoot).linear(shootPose,oppositeShoot);
        Path retreat = line(oppositeShoot, drivePose).linear(oppositeShoot,drivePose);
        Path readyToPark = line(drivePose, drivePose1).linear(drivePose,drivePose1);
        Path Park = line(drivePose1, parkPose).linear(drivePose1,parkPose);

        // Build the Ivy Autonomous Command Sequence
        schedule(
                sequential(
                        instant(matchTimer::reset),

                        // Segment 1: Drive to Shoot 1 & Collect
                        transfer.shootAllBallsCommand(),
                        follow(follower, collectPollenDrive),

                        // Segment 2: Drive to Shoot & Return
                        follow(follower, oppositeSide),
                        transfer.shootAllBallsCommand(),
                        follow(follower, retreat),

                        // Segment 3: Park
                        follow(follower, readyToPark),
                        follow(follower, Park),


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

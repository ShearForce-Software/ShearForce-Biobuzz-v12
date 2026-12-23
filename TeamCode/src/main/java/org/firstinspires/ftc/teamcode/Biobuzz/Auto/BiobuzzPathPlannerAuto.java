package org.firstinspires.ftc.teamcode.Biobuzz.Auto;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.CameraSubsystem;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.MatchConfig;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.Biobuzz.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.ivy.IvyPathPlannerOpMode;
import org.firstinspires.ftc.teamcode.pathplanner.NamedCommands;

/**
 * PathPlanner autonomous OpMode utilizing the Ivy command framework and Biobuzz subsystems,
 * mimicking all the commands and positions of _ExampleRedAuto.
 */
@Autonomous(name = "Auto PathPlanner MAGIC", group = "Biobuzz", preselectTeleOp = "BIOBUZZ TeleOp")
@SuppressWarnings("unused")
public class BiobuzzPathPlannerAuto extends IvyPathPlannerOpMode {

    private IntakeSubsystem intake;
    private TransferSubsystem transfer;
    private ShooterSubsystem shooter;
    private CameraSubsystem camera;

    @Override
    protected String autoFolder() {
        return "Biobuzz";
    }

    @Override
    protected void registerCommands(NamedCommands<Command> commands) {
        intake = new IntakeSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        transfer = new TransferSubsystem(hardwareMap, intake, shooter);

        //camera = new CameraSubsystem(hardwareMap);

        // Query camera control bounds and apply settings
        //camera.queryCameraControlBoundsAndApply();

        commands.register("intakeIn", intake::turnOnCommand)
                .register("intakeOn", intake::turnOnCommand)
                .register("intakeOff", intake::turnOffCommand)
                .register("depollinatorDown", intake::depollinatorDownCommand)
                .register("depollinatorUp", intake::depollinatorUpCommand)
                .register("shootAll", transfer::shootAllBallsCommand)
                .register("stopTransfer", transfer::stopCommand)
                .register("spinUp", () -> Commands.instant(shooter::startFlywheels))
                .register("startFlywheels", () -> Commands.instant(shooter::startFlywheels))
                .register("stopFlywheels", shooter::stopFlywheelsCommand)
                .register("setPollen", shooter::setPollenPositionCommand)
                .register("setNectar", shooter::setNectarPositionCommand)
                .register("hoodDefault", shooter::hoodDefaultPositionCommand)
                .register("intakeOut", intake::reverseCommand)
                .register("storePose", () -> Commands.instant(() -> MatchConfig.currentPose = follower.pose()));
    }

    @Override





    public void start() {
        super.start();
        MatchConfig.allianceColor = red ? MatchConfig.AllianceColor.RED : MatchConfig.AllianceColor.BLUE;
        transfer.startColorSensorThread();
        shooter.startFlywheels();
        shooter.setPollenPosition();
        shooter.hoodDefaultPosition();
        intake.depollinatorUp();
    }

    @Override
    protected void periodic() {
        if (transfer != null) transfer.update();
        if (shooter != null) shooter.update();
    }

    @Override
    public void stop() {
        super.stop();
        if (transfer != null) transfer.stopColorSensorThread();
        //if (camera != null) camera.close();
        if (follower != null) MatchConfig.currentPose = follower.pose();
    }
}

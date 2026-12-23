package org.firstinspires.ftc.teamcode.pathplanner;

import com.qualcomm.hardware.lynx.LynxModule;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Biobuzz.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Runs an auto made in PathPlanner. Library-free: solverslib/SolversPathPlannerOpMode and
 * ivy/IvyPathPlannerOpMode fill in the four command-library hooks at the bottom; a robot's auto
 * OpMode extends one of those and says which PathPlanner auto folder is its own and which named
 * commands it has.
 *
 * INIT: Square = Blue, Circle = Red; D-pad left / right picks the auto. The chosen auto is built straight away,
 * so a problem shows on the Driver Hub during INIT, not at PLAY, and an auto with a problem never runs.
 * One auto serves both alliances: one drawn on the other alliance's half runs turned 180 degrees
 * about the field's centre (PathPlannerPaths.FIELD_CENTER_IN).
 *
 * PLAY: the robot's pose becomes the auto's start pose, then the auto runs.
 *
 * Every robot gets two waits, with no mechanism behind them:
 *   waitUntilStopped      done once the robot has driven at least 6 in and then stood still for 0.3 s
 *                         (StopCheck). Race it against a path that ends pushing into something.
 *   waitUntilTimeLeft<N>  done when N seconds of the 30 s auto are left, e.g. waitUntilTimeLeft4. Put it
 *                         in a Race with the rest of the auto, then park.
 *
 * @param <C> the command library's command type
 */
public abstract class PathPlannerOpMode<C> extends OpMode {

    protected Follower follower;
    protected final NamedCommands<C> commands = new NamedCommands<>();

    private PathPlannerFiles files;
    private List<String> autos = new ArrayList<>();
    private int chosen = 0;
    protected boolean red = true;

    private C auto;                  // the chosen auto, built; null if it cannot run
    private Pose startPose;          // null: start wherever the robot is
    private boolean turned;          // drawn on the other alliance's half
    private List<String> warnings = new ArrayList<>();
    private String problem = "";     // why it cannot run
    private String step = "waiting for PLAY";

    /** The auto period, seconds. waitUntilTimeLeft counts down from it, starting at PLAY. */
    public static final double AUTO_SECONDS = 30;
    private final ElapsedTime autoClock = new ElapsedTime();

    /** The PathPlanner auto folder this robot's autos are in. */
    protected abstract String autoFolder();

    /** Build the robot's mechanisms and register what students can use in PathPlanner, by name. */
    protected abstract void registerCommands(NamedCommands<C> commands);

    @Override
    public void init() {
        resetCommands();   // first: nothing left over from the last OpMode
        
        // Enable bulk caching on all REV Lynx modules (AUTO mode)
        List<LynxModule> allModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allModules) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.createFollower(hardwareMap);
        registerWaits();
        registerCommands(commands);   // after: a robot may replace a wait with its own
        files = new PathPlannerFiles(hardwareMap);
        try {
            autos = files.autoNames(autoFolder());
        } catch (Exception e) {
            problem = "cannot list the autos: " + e.getMessage();
        }
        load();
    }

    @Override
    public void init_loop() {
        if (gamepad1.squareWasPressed() && red) { red = false; load(); }
        if (gamepad1.circleWasPressed() && !red) { red = true; load(); }
        if (!autos.isEmpty()) {
            if (gamepad1.dpadRightWasPressed()) { chosen = (chosen + 1) % autos.size(); load(); }
            if (gamepad1.dpadLeftWasPressed())  { chosen = (chosen + autos.size() - 1) % autos.size(); load(); }
        }

        telemetry.addData("Alliance", "%s   (Square = Blue, Circle = Red)", red ? "RED" : "BLUE");
        telemetry.addLine("--- Auto (D-pad left / right) ---");
        for (int i = 0; i < autos.size(); i++) telemetry.addLine((i == chosen ? "> " : "   ") + autos.get(i));
        if (auto == null) {
            telemetry.addLine("!!! CANNOT RUN: " + problem);
        } else if (startPose != null) {
            if (turned) telemetry.addLine("Drawn on the other alliance's half: runs turned 180 degrees");
            telemetry.addLine(String.format("Put the robot on (%.1f, %.1f) facing %.0f degrees",
                    startPose.x(), startPose.y(), Math.toDegrees(startPose.heading())));
        } else {
            telemetry.addLine("Starts wherever the robot is (Reset Odometry is off in PathPlanner)");
        }
        for (String warning : warnings) telemetry.addLine("Note: " + warning);
        telemetry.addData("Files from", files.source());
        telemetry.addData("Named commands", String.join(", ", commands.names()));
    }

    @Override
    public void start() {
        autoClock.reset();
        if (auto == null) {
            telemetry.log().add("Auto not run: " + problem);
            return;
        }
        if (startPose != null) follower.setPose(startPose);
        schedule(auto);
    }

    @Override
    public void loop() {
        follower.update();   // Pedro: read the Pinpoint, drive the wheels
        periodic();
        runCommands();
        Pose pose = follower.pose();
        telemetry.addData("Auto", autos.isEmpty() ? "(none)" : autos.get(chosen));
        telemetry.addData("Step", step);
        telemetry.addData("Time left", "%.1f s", secondsLeft());
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    @Override
    public void stop() {
        resetCommands();
    }

    /** Seconds of the auto period left (negative once it is over). */
    protected double secondsLeft() {
        return AUTO_SECONDS - autoClock.seconds();
    }

    /** Every loop, after Pedro's update and before the commands: update sensors that need it. */
    protected void periodic() {
    }

    private void registerWaits() {
        commands.register("waitUntilStopped", () -> {
            StopCheck check = new StopCheck();   // one per use: it starts from where the robot is when it starts
            return waitUntil(() -> check.update(autoClock.seconds(), follower.pose().x(), follower.pose().y()));
        });
        commands.registerNumbered("waitUntilTimeLeft", seconds -> waitUntil(() -> secondsLeft() <= seconds));
    }

    /** A path, named command or marker is starting: the adapter calls this, for telemetry. */
    protected void onStep(String name) {
        step = name;
    }

    /** Build the chosen auto for the chosen alliance now. */
    private void load() {
        auto = null;
        startPose = null;
        turned = false;
        warnings = new ArrayList<>();
        if (autos.isEmpty()) {
            if (problem.isEmpty()) problem = "no autos in PathPlanner's \"" + autoFolder() + "\" auto folder";
            return;
        }
        try {
            String name = autos.get(chosen);
            AutoReader reader = new AutoReader(files, false);
            AutoStep tree = reader.read(name);
            if (reader.getStartPose() != null && PathPlannerPaths.onRedHalf(reader.getStartPose()) != red) {
                turned = true;
                reader = new AutoReader(files, true);
                tree = reader.read(name);
            }
            auto = build(tree);
            startPose = reader.getStartPose();
            warnings = reader.getWarnings();
            problem = "";
        } catch (Exception e) {
            problem = e.getMessage() != null ? e.getMessage() : e.toString();
        }
    }

    //================================================================================
    // THE COMMAND LIBRARY (SolversPathPlannerOpMode, IvyPathPlannerOpMode)
    //================================================================================

    /** Clear the command scheduler. */
    protected abstract void resetCommands();

    /** The auto as one command. Throws IllegalArgumentException, with a message for INIT, if it cannot be. */
    protected abstract C build(AutoStep auto);

    /** A command that does nothing and is done once the condition is true. */
    protected abstract C waitUntil(BooleanSupplier condition);

    /** Start the auto. */
    protected abstract void schedule(C auto);

    /** Run one loop of the command scheduler. */
    protected abstract void runCommands();
}

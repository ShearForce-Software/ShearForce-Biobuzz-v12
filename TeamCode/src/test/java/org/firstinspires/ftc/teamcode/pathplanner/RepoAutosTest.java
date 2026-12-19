package org.firstinspires.ftc.teamcode.pathplanner;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.fail;

import org.junit.Test;

import java.io.File;
import java.util.Arrays;
import java.util.List;

/**
 * Every auto students saved in PathPlanner (src/main/deploy/pathplanner) reads, for both alliances, and
 * uses only named commands the robot has. Catches a typo on the laptop instead of at INIT on the robot.
 */
public class RepoAutosTest {

    /** The names ExampleSolversAuto and ExampleIvyAuto register. Add yours here when you register one. */
    private static final List<String> NAMES = Arrays.asList(
            "intakeIn", "intakeOn", "intakeOut", "intakeStop", "intakeHold", "spinUp", "startFlywheels", "shootAll", "spinDown",
            "intakeOff", "depollinatorDown", "depollinatorUp", "stopTransfer", "stopFlywheels",
            "setPollen", "setNectar", "hoodDefault", "setPose", "storePose");
    private static final List<String> CONDITIONS = Arrays.asList("ifIntakeLoaded", "ifIntakeEmpty");

    /** The same names as the robot, with each command just its name. */
    private static NamedCommands<String> robotNames() {
        NamedCommands<String> commands = new NamedCommands<>();
        for (String name : NAMES) commands.register(name, () -> name);
        for (String name : CONDITIONS) commands.condition(name, () -> true);
        // Every robot's waits (PathPlannerOpMode.registerWaits).
        commands.register("waitUntilStopped", () -> "waitUntilStopped")
                .registerNumbered("waitUntilTimeLeft", seconds -> "waitUntilTimeLeft " + seconds);
        return commands;
    }

    private final NamedCommands<String> commands = robotNames();

    private final PathPlannerFiles files = new PathPlannerFiles(null, new File("src/main/deploy/pathplanner"));

    @Test
    public void everyAutoReadsAndUsesOnlyKnownNames() throws Exception {
        List<String> autos = files.autoNames();
        assertFalse("no autos found", autos.isEmpty());
        for (String auto : autos) {
            for (boolean turned : new boolean[] {false, true}) {
                checkNames(auto, new AutoReader(files, turned).read(auto));
            }
        }
    }

    private void checkNames(String auto, AutoStep step) {
        if (step.type == AutoStep.Type.NAMED && commands.condition(step.name) == null) {
            try {
                commands.get(step.name);
            } catch (IllegalArgumentException e) {
                fail(auto + ": " + e.getMessage());
            }
        }
        for (AutoStep child : step.children) checkNames(auto, child);
        if (step.path != null) {
            for (AutoStep.Marker marker : step.path.markers) checkNames(auto, marker.command);
        }
    }

    @Test
    public void numberedNamesTakeTheirNumber() {
        assertEquals("waitUntilTimeLeft 4.0", commands.get("waitUntilTimeLeft4"));
        assertEquals("waitUntilTimeLeft 2.5", commands.get("waitUntilTimeLeft2.5"));
        for (String bad : new String[] {"waitUntilTimeLeft", "waitUntilTimeLeftx", "waitUntilTimeLeft-1"}) {
            try {
                commands.get(bad);
                fail(bad);
            } catch (IllegalArgumentException expected) {
            }
        }
    }
}

package org.firstinspires.ftc.teamcode.pathplanner;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;

import org.junit.Test;

import java.io.File;
import java.util.Arrays;
import java.util.List;

/**
 * PathPlanner files to Pedro paths and AutoStep trees, on the laptop, no command library. Reads the
 * fixtures in src/test/resources/pathplanner, never the autos students edit.
 */
public class AutoReaderTest {

    static final File FIXTURES = new File("src/test/resources/pathplanner");
    private final PathPlannerFiles files = new PathPlannerFiles(null, FIXTURES);

    //================================================================================
    // PATHS
    //================================================================================

    /** Metres become inches; the start pose faces the start rotation, the end pose the end rotation. */
    @Test
    public void pathIsInInchesWithItsStartAndEndHeadings() throws Exception {
        Pose start = PathPlannerPaths.startPose(files.path("Start to Flower"));
        Path path = PathPlannerPaths.toPedroPath(files.path("Start to Flower"));

        assertEquals(56, start.x(), 0.01);
        assertEquals(8, start.y(), 0.01);
        assertHeading(90, start.heading());
        assertEquals(11.4203, path.endPose().x(), 0.01);
        assertEquals(47.0096, path.endPose().y(), 0.01);
        assertHeading(180, path.endPose().heading());
    }

    /** Three waypoints = two Pedro curves (markers count on that), with the rotation target where the two meet. */
    @Test
    public void rotationTargetOnAWaypointIsTheHeadingThere() throws Exception {
        List<PathSegment> curves = PathPlannerPaths.toPedroPath(files.path("Flower to Table")).getSegments();

        assertEquals(2, curves.size());
        assertHeading(180, curves.get(0).heading(0));
        assertHeading(-107.8515, curves.get(0).heading(1));
        assertHeading(-107.8515, curves.get(1).heading(0));
        assertHeading(-49.1853, curves.get(1).heading(1));
    }

    /** A rotation target halfway along one straight curve: 0 -> 90 by the middle -> back to 0 at the end. */
    @Test
    public void rotationTargetInsideACurveIsReachedThere() throws Exception {
        Path path = PathPlannerPaths.toPedroPath(files.path("Test Line"));
        PathSegment curve = path.getSegments().get(0);

        assertHeading(0, curve.heading(0));
        assertHeading(45, curve.heading(0.25));
        assertHeading(90, curve.heading(0.5));
        assertHeading(0, curve.heading(1));
        assertEquals(39.37, path.endPose().x(), 0.01);   // 1 metre
    }

    /**
     * Point towards zones on a 1 m line along x, both at the point (0.5 m, 1 m): from 0.25 to 0.75
     * face it, from 0.8 to 0.9 face it with the back (offset 180). Outside them the heading is 0.
     */
    @Test
    public void pointTowardsZoneFacesItsPoint() throws Exception {
        PathSegment line = PathPlannerPaths.toPedroPath(files.path("Face Line")).getSegments().get(0);
        assertHeading(0, line.heading(0.1));
        assertHeading(90, line.heading(0.5));
        assertHeading(Math.toDegrees(Math.atan2(1, 0.5 - 0.3)), line.heading(0.3));
        assertHeading(Math.toDegrees(Math.atan2(1, 0.5 - 0.85)) + 180, line.heading(0.85));
        assertHeading(0, line.heading(0.95));
    }

    /** Only a path with its own Max Velocity (defaults off, not Unlimited) is capped, in inches per second. */
    @Test
    public void ownMaxVelocityIsTheSpeedCapInInchesPerSecond() throws Exception {
        assertEquals(PathPlannerPaths.NO_SPEED_CAP, PathPlannerPaths.maxSpeed(files.path("Test Line")), 0);
        assertEquals(19.685, PathPlannerPaths.maxSpeed(files.path("Slow Line")), 0.001);   // 0.5 m/s
        assertEquals(PathPlannerPaths.NO_SPEED_CAP, PathPlannerPaths.maxSpeed(files.path("Unlimited Line")), 0);
    }

    /** Every point of a turned path is the original's turned 180 degrees about the field's centre; every heading gains 180. */
    @Test
    public void turnedPathIsThePathTurned180DegreesAboutTheCentre() throws Exception {
        double c2 = 2 * PathPlannerPaths.FIELD_CENTER_IN;
        for (String name : new String[] {"Flower to Table", "Face Line"}) {
            Path path = PathPlannerPaths.toPedroPath(files.path(name));
            Path turned = PathPlannerPaths.toPedroPath(PathPlannerPaths.turned180(files.path(name)));
            assertEquals(name, path.getSegments().size(), turned.getSegments().size());
            for (int i = 0; i < path.getSegments().size(); i++) {
                PathSegment a = path.getSegments().get(i), b = turned.getSegments().get(i);
                for (double t = 0; t <= 1.0001; t += 0.05) {
                    assertEquals(name + " x at " + t, c2 - a.curve.get(t).x(), b.curve.get(t).x(), 1e-6);
                    assertEquals(name + " y at " + t, c2 - a.curve.get(t).y(), b.curve.get(t).y(), 1e-6);
                    assertHeading(Math.toDegrees(a.heading(t)) + 180, b.heading(t));
                }
            }
        }
    }

    @Test
    public void wrapDegreesKeepsHalfTurnPositive() {
        assertEquals(180, PathPlannerPaths.wrapDegrees(-180), 0);
        assertEquals(-90, PathPlannerPaths.wrapDegrees(270), 0);
        assertEquals(10, PathPlannerPaths.wrapDegrees(370), 0);
    }

    //================================================================================
    // AUTOS
    //================================================================================

    /** Each robot only lists the autos in its own PathPlanner auto folder. */
    @Test
    public void autosAreListedByFolder() throws Exception {
        assertEquals(Arrays.asList("Other Robot Auto"), files.autoNames("Other Robot"));
        assertTrue(files.autoNames("Test").contains("Every Box"));
        assertTrue(!files.autoNames("Test").contains("Other Robot Auto"));
    }

    /** Every Box: a, (b with Test Line), (wait | forever), (forever | c), d. Its marker m is on Test Line. */
    @Test
    public void autoBecomesATreeOfSteps() throws Exception {
        AutoReader reader = new AutoReader(files, false);
        AutoStep auto = reader.read("Every Box");

        assertEquals(AutoStep.Type.SEQUENTIAL, auto.type);
        assertEquals(5, auto.children.size());
        assertEquals("a", auto.children.get(0).name);
        assertEquals(AutoStep.Type.PARALLEL, auto.children.get(1).type);
        assertEquals(AutoStep.Type.DEADLINE, auto.children.get(2).type);
        assertEquals(AutoStep.Type.WAIT, auto.children.get(2).children.get(0).type);
        assertEquals(AutoStep.Type.RACE, auto.children.get(3).type);
        assertEquals("d", auto.children.get(4).name);

        AutoStep.PathStep path = auto.children.get(1).children.get(1).path;
        assertEquals("Test Line", path.name);
        assertEquals(1, path.markers.size());
        assertEquals("m", path.markers.get(0).command.name);
        assertEquals(0, reader.getStartPose().x(), 0.01);   // Reset Odometry: the first path's start
    }

    @Test
    public void constraintZoneIsReadInInchesPerSecond() throws Exception {
        AutoStep.PathStep path = new AutoReader(files, false).read("Zone").children.get(0).path;
        assertEquals(1, path.zones.size());
        assertEquals(0.25, path.zones.get(0).start, 1e-9);
        assertEquals(0.75, path.zones.get(0).end, 1e-9);
        assertEquals(7.874, path.zones.get(0).maxSpeed, 0.001);   // 0.2 m/s
        assertEquals(19.685, path.maxSpeed, 0.001);               // the path's own 0.5 m/s
    }

    @Test
    public void missingPathIsNamed() throws Exception {
        try {
            new AutoReader(files, false).read("Missing Path");
            fail("read an auto whose path is missing");
        } catch (Exception e) {
            assertTrue(e.getMessage(), e.getMessage().contains("paths/Not There.path"));
        }
    }

    @Test
    public void namedCommandsListTheNamesTheRobotHas() {
        NamedCommands<String> commands = new NamedCommands<String>().register("a", () -> "A").condition("ifReady", () -> true);
        assertEquals("A", commands.get("a"));
        try {
            commands.get("nope");
            fail();
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("no named command \"nope\". It has: a, ifReady"));
        }
        try {
            commands.get("ifReady");
            fail();
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("first box of a Sequential group"));
        }
    }

    /** Pedro headings are radians; compare in degrees the short way round. */
    static void assertHeading(double expectedDegrees, double radians) {
        assertEquals(0, PathPlannerPaths.wrapDegrees(expectedDegrees - Math.toDegrees(radians)), 0.05);
    }
}

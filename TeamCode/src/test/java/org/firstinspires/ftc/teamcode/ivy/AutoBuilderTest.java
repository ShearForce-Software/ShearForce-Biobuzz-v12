package org.firstinspires.ftc.teamcode.ivy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pathplanner.AutoReader;
import org.firstinspires.ftc.teamcode.pathplanner.NamedCommands;
import org.firstinspires.ftc.teamcode.pathplanner.PathPlannerFiles;
import org.firstinspires.ftc.teamcode.pathplanner.PathPlannerPaths;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** The fixture autos as Ivy commands, run on the laptop with a pretend drive. Same cases as the SolversLib test. */
public class AutoBuilderTest {

    private static final PathPlannerFiles FILES = new PathPlannerFiles(null, new File("src/test/resources/pathplanner"));

    private final List<String> ran = new ArrayList<>();
    private final List<String> steps = new ArrayList<>();
    private final List<Double> speedCaps = new ArrayList<>();
    private double progress = 1e9;
    private boolean markersReached = true;
    private boolean ready = true;

    @Before
    @After
    public void resetScheduler() {
        Scheduler.reset();
    }

    @Test
    public void everyKindOfBoxRunsInOrder() throws Exception {
        run(build("Every Box"));
        assertEquals("a", ran.get(0));
        assertEquals("d", ran.get(ran.size() - 1));
        assertTrue(ran.containsAll(Arrays.asList("b", "m", "c")));
        assertEquals(2, ran.stream().filter("forever"::equals).count());
        assertEquals(7, ran.size());
        assertTrue(steps.contains("path Test Line"));
        assertTrue(steps.contains("marker m"));
    }

    @Test
    public void markerNotReachedDoesNotRun() throws Exception {
        markersReached = false;
        run(build("Every Box"));
        assertTrue(!ran.contains("m"));
        assertTrue(ran.contains("d"));
    }

    @Test
    public void eachPathSetsItsOwnSpeedCap() throws Exception {
        run(build("Speeds"));
        assertEquals(Arrays.asList(PathPlannerPaths.NO_SPEED_CAP, 19.685, PathPlannerPaths.NO_SPEED_CAP), rounded(speedCaps));
    }

    @Test
    public void constraintZoneCapsItsStretchThenThePathsCapReturns() throws Exception {
        Command auto = build("Zone");
        progress = 0;
        Scheduler.schedule(auto);
        loops(3);
        assertEquals(Arrays.asList(19.685), rounded(speedCaps));
        progress = 0.5;
        loops(3);
        assertEquals(Arrays.asList(19.685, 7.874), rounded(speedCaps));
        progress = 0.8;
        loops(3);
        assertEquals(Arrays.asList(19.685, 7.874, 19.685), rounded(speedCaps));
    }

    @Test
    public void conditionRunsOnlyItsOwnGroup() throws Exception {
        run(build("If Branch"));
        assertEquals(Arrays.asList("a", "b"), ran);
        ran.clear();
        ready = false;
        run(build("If Branch"));
        assertEquals(Arrays.asList("a", "c", "d"), ran);
    }

    @Test
    public void conditionOutsideTheFirstBoxIsRefused() throws Exception {
        assertBuildFails("If Not First", "first box of a Sequential group");
    }

    @Test
    public void unknownNameSaysWhichNamesTheRobotHas() throws Exception {
        assertBuildFails("Unknown Name", "no named command \"nope\". It has: a, b, c, d, m, forever");
    }

    //================================================================================

    private Command build(String auto) throws Exception {
        NamedCommands<Command> commands = new NamedCommands<>();
        for (String name : new String[] {"a", "b", "c", "d", "m"}) {
            commands.register(name, () -> Command.build().setStart(() -> ran.add(name)).setDone(() -> true));
        }
        commands.register("forever", () -> Command.build().setStart(() -> ran.add("forever")).setDone(() -> false));
        commands.condition("ifReady", () -> ready).condition("ifNotReady", () -> !ready);
        AutoBuilder builder = new AutoBuilder(commands, null, steps::add) {
            @Override
            protected Command follow(Path path) {
                int[] loops = {0};
                return Command.build().setStart(() -> loops[0] = 0).setExecute(() -> loops[0]++)
                        .setDone(() -> loops[0] >= 3 && progress >= 1);
            }

            @Override
            protected Command speedCap(double maxInchesPerSecond) {
                return Command.build().setStart(() -> speedCaps.add(maxInchesPerSecond)).setDone(() -> true);
            }

            @Override
            protected boolean reached(Path path, double position) {
                return markersReached && position <= progress;
            }
        };
        return builder.build(new AutoReader(FILES, false).read(auto));
    }

    private void run(Command auto) {
        Scheduler.schedule(auto);
        for (int loop = 0; loop < 100 && Scheduler.isScheduled(auto); loop++) Scheduler.execute();
        assertTrue("the auto finished", !Scheduler.isScheduled(auto));
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) Scheduler.execute();
    }

    private void assertBuildFails(String auto, String messagePart) throws Exception {
        try {
            build(auto);
            fail("built " + auto);
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains(messagePart));
        }
    }

    private static List<Double> rounded(List<Double> values) {
        List<Double> out = new ArrayList<>();
        for (double v : values) out.add(Double.isInfinite(v) ? v : Math.round(v * 1000) / 1000.0);
        return out;
    }
}

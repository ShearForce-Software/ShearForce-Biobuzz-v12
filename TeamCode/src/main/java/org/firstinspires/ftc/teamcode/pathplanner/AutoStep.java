package org.firstinspires.ftc.teamcode.pathplanner;

import com.pedropathing.paths.Path;

import java.util.ArrayList;
import java.util.List;

/**
 * One box of PathPlanner's auto editor, and everything inside it: what AutoReader makes of an .auto
 * file. It knows nothing about any command library; an adapter (solverslib/AutoBuilder,
 * ivy/AutoBuilder) turns the tree into that library's commands.
 */
public final class AutoStep {

    public enum Type {
        SEQUENTIAL,   // children one after another
        PARALLEL,     // children together; done when ALL are done
        DEADLINE,     // children together; done when the FIRST child is done
        RACE,         // children together; done when ANY child is done
        WAIT,         // waitSeconds
        NAMED,        // name: a robot action the OpMode registered (NamedCommands)
        PATH          // path: follow it with Pedro
    }

    public final Type type;
    public final List<AutoStep> children = new ArrayList<>();
    public String name;          // NAMED
    public double waitSeconds;   // WAIT
    public PathStep path;        // PATH

    public AutoStep(Type type) {
        this.type = type;
    }

    /** A Follow Path box: the Pedro path, its speed and what happens along it. */
    public static final class PathStep {
        public String name;
        public Path pedroPath;
        public double maxSpeed;                                 // inches per second, or PathPlannerPaths.NO_SPEED_CAP
        public final List<Marker> markers = new ArrayList<>();
        public final List<SpeedZone> zones = new ArrayList<>();
    }

    /**
     * An event marker: run command once the robot is at start along the path (in waypoints: 1.5 is
     * halfway from waypoint 1 to 2). With an end, the command is stopped at the end. A marker still
     * running when the path ends is stopped too.
     */
    public static final class Marker {
        public String name;
        public double start;
        public double end = Double.NaN;   // NaN: no end
        public AutoStep command;
    }

    /** A constraint zone: between start and end the speed cap is maxSpeed; after it, the path's own again. */
    public static final class SpeedZone {
        public String name;
        public double start, end, maxSpeed;
    }
}

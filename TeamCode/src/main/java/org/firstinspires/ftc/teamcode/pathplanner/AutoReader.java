package org.firstinspires.ftc.teamcode.pathplanner;

import com.pedropathing.math.Pose;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * Reads a PathPlanner auto into an AutoStep tree, with every path already a Pedro path. Like
 * PathPlannerLib's AutoBuilder in FRC, minus the commands: those are the adapter's job.
 *
 * Anything wrong in the files (a missing path, an empty group, a box with nothing picked) throws an
 * exception whose message says what: the OpMode shows it at INIT and never starts the auto.
 */
public class AutoReader {

    /** The PathPlanner file format this was tested with (PathPlanner 2025 and 2026 save it). */
    public static final String FILE_VERSION = "2025.0";

    private final PathPlannerFiles files;
    private final boolean turned;
    private final List<String> warnings = new ArrayList<>();
    private Pose startPose;

    /** @param turned read every path turned 180 degrees about the field's centre (the other alliance) */
    public AutoReader(PathPlannerFiles files, boolean turned) {
        this.files = files;
        this.turned = turned;
    }

    /** The whole auto as one Sequential step. */
    public AutoStep read(String autoName) throws IOException, JSONException {
        JSONObject auto = files.auto(autoName);
        checkVersion(auto, autoName);
        if (auto.optBoolean("choreoAuto")) throw new IllegalArgumentException("Choreo autos are not supported, only PathPlanner paths");
        AutoStep whole = step(auto.getJSONObject("command"));
        if (!auto.optBoolean("resetOdom", true)) startPose = null;   // "Reset Odometry" unticked: keep the robot's pose
        return whole;
    }

    /** Where the robot must be at PLAY: the first path's start. Null if Reset Odometry is off or there is no path. */
    public Pose getStartPose() {
        return startPose;
    }

    /** Things in the files this code ignores or was not tested with, for INIT telemetry. */
    public List<String> getWarnings() {
        return warnings;
    }

    private AutoStep step(JSONObject json) throws IOException, JSONException {
        String type = json.getString("type");
        JSONObject data = json.getJSONObject("data");
        AutoStep step;
        switch (type) {
            case "named":
                if (data.isNull("name")) throw new IllegalArgumentException("a Named Command box has no name picked");
                step = new AutoStep(AutoStep.Type.NAMED);
                step.name = data.getString("name");
                return step;
            case "wait":
                step = new AutoStep(AutoStep.Type.WAIT);
                step.waitSeconds = data.getDouble("waitTime");
                return step;
            case "path":
                if (data.isNull("pathName")) throw new IllegalArgumentException("a Follow Path box has no path picked");
                step = new AutoStep(AutoStep.Type.PATH);
                step.path = path(data.getString("pathName"));
                return step;
            case "sequential": step = new AutoStep(AutoStep.Type.SEQUENTIAL); break;
            case "parallel":   step = new AutoStep(AutoStep.Type.PARALLEL); break;
            case "deadline":   step = new AutoStep(AutoStep.Type.DEADLINE); break;
            case "race":       step = new AutoStep(AutoStep.Type.RACE); break;
            default: throw new IllegalArgumentException("unknown box type \"" + type + "\" (a newer PathPlanner?)");
        }
        JSONArray list = data.getJSONArray("commands");
        for (int i = 0; i < list.length(); i++) step.children.add(step(list.getJSONObject(i)));
        if (step.children.isEmpty() && step.type != AutoStep.Type.SEQUENTIAL) {
            throw new IllegalArgumentException("an empty " + type + " group");
        }
        return step;
    }

    private AutoStep.PathStep path(String name) throws IOException, JSONException {
        JSONObject json = files.path(name);
        checkVersion(json, name);
        if (turned) json = PathPlannerPaths.turned180(json);
        if (startPose == null) startPose = PathPlannerPaths.startPose(json);

        AutoStep.PathStep path = new AutoStep.PathStep();
        path.name = name;
        path.pedroPath = PathPlannerPaths.toPedroPath(json);
        path.maxSpeed = PathPlannerPaths.maxSpeed(json);

        JSONArray markers = json.optJSONArray("eventMarkers");
        for (int i = 0; markers != null && i < markers.length(); i++) {
            JSONObject m = markers.getJSONObject(i);
            AutoStep.Marker marker = new AutoStep.Marker();
            marker.name = m.optString("name", "marker");
            if (m.isNull("command")) {
                warnings.add(name + ": marker \"" + marker.name + "\" has no command, so it does nothing");
                continue;
            }
            marker.start = m.getDouble("waypointRelativePos");
            if (!m.isNull("endWaypointRelativePos")) marker.end = m.getDouble("endWaypointRelativePos");
            marker.command = step(m.getJSONObject("command"));
            path.markers.add(marker);
        }

        JSONArray zones = json.optJSONArray("constraintZones");
        for (int i = 0; zones != null && i < zones.length(); i++) {
            JSONObject z = zones.getJSONObject(i);
            JSONObject constraints = z.getJSONObject("constraints");
            AutoStep.SpeedZone zone = new AutoStep.SpeedZone();
            zone.name = z.optString("name", "constraint zone");
            zone.start = z.getDouble("minWaypointRelativePos");
            zone.end = z.getDouble("maxWaypointRelativePos");
            zone.maxSpeed = constraints.optBoolean("unlimited")
                    ? PathPlannerPaths.NO_SPEED_CAP : constraints.getDouble("maxVelocity") * PathPlannerPaths.INCHES_PER_METER;
            path.zones.add(zone);
        }
        return path;
    }

    private void checkVersion(JSONObject json, String name) {
        String version = json.optString("version", "?");
        if (!version.equals(FILE_VERSION)) {
            warnings.add(name + ": saved by PathPlanner file version " + version + ", tested with " + FILE_VERSION);
        }
    }
}

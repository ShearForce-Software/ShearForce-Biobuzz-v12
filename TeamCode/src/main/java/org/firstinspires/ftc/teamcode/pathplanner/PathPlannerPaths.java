package org.firstinspires.ftc.teamcode.pathplanner;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.paths.interpolator.PiecewiseInterpolator;
import com.pedropathing.utils.Angle;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.TreeSet;

/**
 * PathPlanner paths as Pedro paths. No command library here: both adapters (solverslib/, ivy/) use it.
 *
 * Each pair of waypoints becomes one cubic Bezier curve (the waypoint, its next control, the next
 * waypoint's previous control, the next waypoint); metres become inches. With this repo's field image
 * in PathPlanner, its x, y and degrees are Pedro's (field corner, inches, counter-clockwise).
 *
 * Heading follows the path's rotations (start state, rotation targets, end state), turning the short
 * way; inside a point towards zone the robot faces the zone's point. Speed: a path with its own Max
 * Velocity is capped at it, and a constraint zone caps its stretch. PathPlanner's acceleration limits
 * and start / end velocities are not used, so its preview gets the shape right but the timing only roughly.
 */
public final class PathPlannerPaths {

    private PathPlannerPaths() {}

    public static final double INCHES_PER_METER = 1 / 0.0254;

    /**
     * The middle of the BIOBUZZ 2026-27 field, inches from the corner (x and y). The field is red's half
     * turned 180 degrees about this point, so one auto serves both alliances (turned180). Red's half is x
     * below it. Another season's field: check its size and which half is whose.
     */
    public static final double FIELD_CENTER_IN = 70.75;

    /** No speed cap: Pedro's own "no constraint" value. */
    public static final double NO_SPEED_CAP = ForesightConfig.Constraint.NONE;

    /** True if this pose is on red's half of the field. */
    public static boolean onRedHalf(Pose pose) {
        return pose.x() < FIELD_CENTER_IN;
    }

    //================================================================================
    // WHILE THE AUTO RUNS (the adapters call these)
    //================================================================================

    /**
     * True once the follower is this far along this path. PathPlanner counts in waypoints: 1.5 is
     * halfway from waypoint 1 to waypoint 2. Pedro says which curve it is on (one per pair of
     * waypoints) and how far along that curve (0 to 1), which is the same thing.
     */
    public static boolean reached(Follower follower, Path path, double position) {
        if (follower.currentPath() != path) return false;   // this path has not started
        int last = path.getSegments().size() - 1;
        int curve = Math.min((int) Math.floor(position), last);
        double along = Math.min(position - curve, 1.0);
        int now = follower.pathIndex();
        return now > curve || (now == curve && follower.parametricCompletion() >= along);
    }

    /** Set Pedro's speed cap, inches per second (NO_SPEED_CAP for none). */
    public static void setSpeedCap(Follower follower, double maxInchesPerSecond) {
        ((Foresight) follower.algorithm()).config.maxVelocityConstraint.set(maxInchesPerSecond);
    }

    //================================================================================
    // FILES TO PEDRO
    //================================================================================

    /** A PathPlanner path as a Pedro path: one Bezier curve per pair of waypoints, chained. */
    public static Path toPedroPath(JSONObject json) throws JSONException {
        JSONArray waypoints = json.getJSONArray("waypoints");
        int curves = waypoints.length() - 1;
        if (curves < 1) throw new IllegalArgumentException("a path needs at least two waypoints");
        List<double[]> rotations = rotations(json, curves);
        List<double[]> facing = pointTowardsZones(json);

        Path[] parts = new Path[curves];
        for (int i = 0; i < curves; i++) {
            JSONObject from = waypoints.getJSONObject(i);
            JSONObject to = waypoints.getJSONObject(i + 1);
            Path curve = Paths.curve(point(from, "anchor"), point(from, "nextControl"),
                    point(to, "prevControl"), point(to, "anchor"));
            parts[i] = curve.heading(heading(curve, i, rotations, facing));
        }
        return curves == 1 ? parts[0] : Paths.path(parts);
    }

    /** The path's first waypoint, facing its start rotation (inches, radians). */
    public static Pose startPose(JSONObject json) throws JSONException {
        Pose first = point(json.getJSONArray("waypoints").getJSONObject(0), "anchor");
        return new Pose(first.x(), first.y(), Math.toRadians(startRotation(json)));
    }

    /**
     * The path's speed cap in inches per second: its own Max Velocity when "Use Default Constraints" is
     * unticked and "Unlimited" is not ticked, otherwise NO_SPEED_CAP.
     */
    public static double maxSpeed(JSONObject json) throws JSONException {
        if (json.optBoolean("useDefaultConstraints", true)) return NO_SPEED_CAP;
        JSONObject constraints = json.getJSONObject("globalConstraints");
        if (constraints.optBoolean("unlimited")) return NO_SPEED_CAP;
        return constraints.getDouble("maxVelocity") * INCHES_PER_METER;
    }

    /**
     * A copy of a path file turned 180 degrees about the field's centre, for the other alliance: every
     * waypoint, control handle and point towards zone's point goes from (x, y) to (2c - x, 2c - y); every
     * rotation gains 180 degrees. Markers and zones are positions along the path, so they stay.
     */
    public static JSONObject turned180(JSONObject path) throws JSONException {
        JSONObject json = new JSONObject(path.toString());
        double c2 = 2 * FIELD_CENTER_IN / INCHES_PER_METER;   // in metres, like the file
        JSONArray waypoints = json.getJSONArray("waypoints");
        for (int i = 0; i < waypoints.length(); i++) {
            for (String key : new String[] {"anchor", "prevControl", "nextControl"}) {
                turnPoint(waypoints.getJSONObject(i).optJSONObject(key), c2);
            }
        }
        JSONArray targets = json.optJSONArray("rotationTargets");
        for (int i = 0; targets != null && i < targets.length(); i++) turnRotation(targets.getJSONObject(i), "rotationDegrees");
        turnRotation(json.optJSONObject("idealStartingState"), "rotation");
        turnRotation(json.optJSONObject("goalEndState"), "rotation");
        JSONArray zones = json.optJSONArray("pointTowardsZones");
        for (int i = 0; zones != null && i < zones.length(); i++) turnPoint(zones.getJSONObject(i).optJSONObject("fieldPosition"), c2);
        return json;
    }

    private static void turnPoint(JSONObject point, double c2) throws JSONException {
        if (point == null) return;   // a first waypoint has no "prevControl", a last one no "nextControl"
        point.put("x", c2 - point.getDouble("x"));
        point.put("y", c2 - point.getDouble("y"));
    }

    private static void turnRotation(JSONObject holder, String key) throws JSONException {
        if (holder != null && holder.has(key)) holder.put(key, wrapDegrees(holder.getDouble(key) + 180));
    }

    /** Any angle to the same one in (-180, 180]. */
    static double wrapDegrees(double degrees) {
        double d = degrees % 360.0;
        if (d > 180.0) d -= 360.0;
        if (d <= -180.0) d += 360.0;
        return d;
    }

    private static double startRotation(JSONObject json) throws JSONException {
        JSONObject startState = json.optJSONObject("idealStartingState");
        return startState != null ? startState.getDouble("rotation") : json.getJSONObject("goalEndState").getDouble("rotation");
    }

    private static Pose point(JSONObject waypoint, String key) throws JSONException {
        JSONObject p = waypoint.getJSONObject(key);
        return new Pose(p.getDouble("x") * INCHES_PER_METER, p.getDouble("y") * INCHES_PER_METER);
    }

    /** Where the heading is set along the path, as {waypoint position, degrees}, sorted. */
    private static List<double[]> rotations(JSONObject json, int curves) throws JSONException {
        List<double[]> rotations = new ArrayList<>();
        rotations.add(new double[] {0, startRotation(json)});
        JSONArray targets = json.optJSONArray("rotationTargets");
        for (int i = 0; targets != null && i < targets.length(); i++) {
            JSONObject target = targets.getJSONObject(i);
            rotations.add(new double[] {target.getDouble("waypointRelativePos"), target.getDouble("rotationDegrees")});
        }
        rotations.add(new double[] {curves, json.getJSONObject("goalEndState").getDouble("rotation")});
        Collections.sort(rotations, (a, b) -> Double.compare(a[0], b[0]));
        return rotations;
    }

    /** The heading (degrees) at a waypoint position, turning the short way between the rotations either side. */
    private static double headingAt(List<double[]> rotations, double position) {
        for (int i = 1; i < rotations.size(); i++) {
            double[] a = rotations.get(i - 1), b = rotations.get(i);
            if (position <= b[0]) {
                if (b[0] <= a[0]) return b[1];
                return a[1] + wrapDegrees(b[1] - a[1]) * (position - a[0]) / (b[0] - a[0]);
            }
        }
        return rotations.get(rotations.size() - 1)[1];
    }

    /** Point towards zones as {start, end, x, y, offset degrees}, in list order (the top one wins). */
    private static List<double[]> pointTowardsZones(JSONObject json) throws JSONException {
        List<double[]> zones = new ArrayList<>();
        JSONArray list = json.optJSONArray("pointTowardsZones");
        for (int i = 0; list != null && i < list.length(); i++) {
            JSONObject zone = list.getJSONObject(i);
            JSONObject point = zone.getJSONObject("fieldPosition");
            zones.add(new double[] {zone.getDouble("minWaypointRelativePos"), zone.getDouble("maxWaypointRelativePos"),
                    point.getDouble("x") * INCHES_PER_METER, point.getDouble("y") * INCHES_PER_METER,
                    zone.optDouble("rotationOffset", 0)});
        }
        return zones;
    }

    /**
     * One curve's heading, piece by piece, cut at the curve's ends, each rotation target and each point
     * towards zone's ends. Inside a zone the robot faces its point; elsewhere it turns linearly between
     * the headings at the piece's ends. Pedro's piecewise heading counts pieces by distance along the curve.
     */
    private static Interpolator heading(Path curve, int index, List<double[]> rotations, List<double[]> facing) {
        TreeSet<Double> cuts = new TreeSet<>(Arrays.asList((double) index, index + 1.0));
        for (double[] r : rotations) if (r[0] > index && r[0] < index + 1) cuts.add(r[0]);
        for (double[] z : facing) {
            if (z[0] > index && z[0] < index + 1) cuts.add(z[0]);
            if (z[1] > index && z[1] < index + 1) cuts.add(z[1]);
        }

        PiecewiseInterpolator heading = Interpolator.piecewise();
        double done = 0, from = index;
        for (double to : cuts.tailSet((double) index, false)) {
            double distance = to >= index + 1 ? 1 : curve.curve.pathCompletion(to - index);
            if (distance <= done) continue;   // two cuts at the same spot: the later one wins
            double[] zone = zoneAt(facing, (from + to) / 2);
            heading.until(distance, zone != null
                    ? facingPoint(zone[2], zone[3], Math.toRadians(zone[4]))
                    : Interpolator.linear(Math.toRadians(headingAt(rotations, from)), Math.toRadians(headingAt(rotations, to))));
            done = distance;
            from = to;
        }
        return heading;
    }

    private static double[] zoneAt(List<double[]> zones, double position) {
        for (double[] z : zones) if (position >= z[0] && position <= z[1]) return z;
        return null;
    }

    /** Face a field point (plus an offset) from wherever the robot is on the curve. */
    private static Interpolator facingPoint(double x, double y, double offsetRadians) {
        return new Interpolator() {
            @Override
            public double interpolate(Curve curve, double t) {
                Vector2D here = curve.get(t);
                return Angle.normalize(Math.atan2(y - here.y(), x - here.x()) + offsetRadians);
            }

            @Override
            public boolean isGeometric() {
                return true;   // Pedro hands over the curve's own t, not a 0-to-1 within the piece
            }
        };
    }
}

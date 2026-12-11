package org.firstinspires.ftc.teamcode.pathplanner;

import java.util.ArrayDeque;

/**
 * Has the robot driven somewhere and then stopped? Logic only; the caller feeds it each loop's time and
 * pose. Unit-tested (StopCheckTest). Behind the PathPlanner name waitUntilStopped: race it against a path
 * that ends pushing into something (a flower or a wall, whose end point the robot is never let reach, so
 * Pedro never finishes the path), and the race ends as soon as the robot is up against it.
 *
 *   MOVED_IN    it must first get this far from where the check started, so a robot still waiting at
 *               its start never counts as stopped
 *   STILL_IN    then moving less than this over the last HOLD_SEC is stopped. a slow path (0.4 m/s,
 *               16 in/s) moves about 5 in in HOLD_SEC, far above it. Don't race it against a path slower
 *               than about 2 in/s
 */
public class StopCheck {

    public static final double MOVED_IN = 6, STILL_IN = 0.5, HOLD_SEC = 0.3;

    private double startX = Double.NaN, startY;
    private boolean moved;
    private final ArrayDeque<double[]> recent = new ArrayDeque<>();   // {time, x, y}, the last HOLD_SEC and one more

    /** Call every loop with the time (seconds) and the pose (inches). True once it has moved and then stopped. */
    public boolean update(double seconds, double x, double y) {
        if (Double.isNaN(startX)) {
            startX = x;
            startY = y;
        }
        if (Math.hypot(x - startX, y - startY) >= MOVED_IN) moved = true;
        recent.addLast(new double[] {seconds, x, y});
        // Keep just enough to span HOLD_SEC: drop the oldest while the next one is already HOLD_SEC old.
        while (recent.size() > 2 && seconds - nextToOldest()[0] >= HOLD_SEC) recent.removeFirst();
        if (!moved || seconds - recent.peekFirst()[0] < HOLD_SEC) return false;
        for (double[] p : recent) {
            if (Math.hypot(x - p[1], y - p[2]) > STILL_IN) return false;
        }
        return true;
    }

    private double[] nextToOldest() {
        java.util.Iterator<double[]> it = recent.iterator();
        it.next();
        return it.next();
    }
}

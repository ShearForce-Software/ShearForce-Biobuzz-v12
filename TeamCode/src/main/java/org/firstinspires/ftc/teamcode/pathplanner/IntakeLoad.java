package org.firstinspires.ftc.teamcode.pathplanner;

import java.util.ArrayDeque;

/**
 * Is anything in the intake: a yes/no from the intake motor's current. Works when a game piece that has gone
 * in stays against the roller, so with the intake running the current rests above the empty roller's. On our
 * robot: empty 1.55 A; once two pollen were in, 2.1-2.25 A. Pressing on the flower loads the roller too, so
 * read it away from what you pick up from (back off first). Log your intake's current to pick MARGIN_AMPS.
 * Logic only; feed it every loop. Unit-tested (IntakeLoadTest).
 *
 *   EMPTY  the average current over EMPTY_MS, once SETTLE_MS of start-up surge has passed, the first time the
 *          intake runs: the roller spinning empty. Start the intake before the robot reaches the pickup. Kept
 *          for the rest of the OpMode (a restart with pollen already in would read it too high).
 *   HELD   the average of the last WINDOW_MS is more than MARGIN_AMPS above EMPTY.
 */
public class IntakeLoad {

    /** Public fields so FTC Dashboard can change them (put an instance in a @Config class); read every loop. */
    public static class Settings {
        /** Above the empty roller by more than this = something in. Says "in" when empty: raise it. Misses a game piece: lower it. */
        public double MARGIN_AMPS = 0.3;
        /** Ignored after the intake starts (the start-up surge). */
        public double SETTLE_MS = 300;
        /** How long the empty roller is averaged over, after SETTLE_MS. */
        public double EMPTY_MS = 300;
        /** How far back held() averages. */
        public double WINDOW_MS = 300;
        /** Intake power below this counts as not running (feeding a shooter runs it at 0: that load is not a game piece). */
        public double MIN_IN_POWER = 0.1;
    }

    private final Settings settings;
    private long startMs = -1;
    private double emptySum;
    private int emptyCount;
    private boolean emptyDone;
    private final ArrayDeque<double[]> recent = new ArrayDeque<>();   // {ms, amps}, the last WINDOW_MS

    public IntakeLoad(Settings settings) {
        this.settings = settings;
    }

    /** Call every loop: the intake motor's current (amps), its power (+ = in) and the time in ms. */
    public void update(double amps, double intakePower, long nowMs) {
        if (intakePower < settings.MIN_IN_POWER) {
            startMs = -1;
            recent.clear();
            return;
        }
        if (startMs < 0) startMs = nowMs;
        long since = nowMs - startMs;
        if (!emptyDone && since >= settings.SETTLE_MS) {
            if (since < settings.SETTLE_MS + settings.EMPTY_MS) {
                emptySum += amps;
                emptyCount++;
            } else {
                emptyDone = emptyCount > 0;
            }
        }
        recent.addLast(new double[]{nowMs, amps});
        while (recent.peekFirst()[0] < nowMs - settings.WINDOW_MS) recent.removeFirst();
    }

    /** The empty roller's current, amps, or NaN before it has been measured. */
    public double empty() {
        return emptyDone ? emptySum / emptyCount : Double.NaN;
    }

    /** The average current over the last WINDOW_MS, amps, or NaN when the intake is not running. */
    public double recentAmps() {
        if (recent.isEmpty()) return Double.NaN;
        double sum = 0;
        for (double[] r : recent) sum += r[1];
        return sum / recent.size();
    }

    /** True when something is in the intake: the recent current is MARGIN_AMPS above the empty roller's. */
    public boolean held() {
        double e = empty(), r = recentAmps();
        return !Double.isNaN(e) && !Double.isNaN(r) && r > e + settings.MARGIN_AMPS;
    }
}

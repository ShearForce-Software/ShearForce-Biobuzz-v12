package org.firstinspires.ftc.teamcode.pathplanner;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** StopCheck, fed a pose every 20 ms like a Control Hub loop. */
public class StopCheckTest {

    private static final double LOOP = 0.02;

    /** Standing still at the start (shooting, waiting) is not stopped: it has to move first. */
    @Test
    public void stillAtTheStartIsNotStopped() {
        StopCheck check = new StopCheck();
        for (double t = 0; t < 3; t += LOOP) assertFalse(check.update(t, 80, 10));
    }

    /** Driving at Pedro's slowest auto speed (16 in/s) is not stopped. */
    @Test
    public void slowDrivingIsNotStopped() {
        StopCheck check = new StopCheck();
        for (double t = 0; t < 3; t += LOOP) assertFalse(check.update(t, 80 + 16 * t, 10));
    }

    /** Drive 40 in, then stand against the flower: stopped HOLD_SEC after it stops, not before. */
    @Test
    public void stopsHoldSecAfterArriving() {
        StopCheck check = new StopCheck();
        double t = 0;
        for (; t < 1.0; t += LOOP) assertFalse(check.update(t, 80 + 40 * t, 10));   // arrives at x 120 at 1.0 s
        double arrived = t;
        boolean stopped = false;
        for (; t < arrived + StopCheck.HOLD_SEC - 2 * LOOP; t += LOOP) assertFalse(check.update(t, 120, 10));
        for (; t < arrived + StopCheck.HOLD_SEC + 2 * LOOP && !stopped; t += LOOP) stopped = check.update(t, 120, 10);
        assertTrue("not stopped " + StopCheck.HOLD_SEC + " s after arriving", stopped);
    }

    /** Pushing against the flower, the Pinpoint jitters a few hundredths of an inch: still stopped. */
    @Test
    public void jitterAgainstTheFlowerIsStopped() {
        StopCheck check = new StopCheck();
        double t = 0;
        for (; t < 1.0; t += LOOP) check.update(t, 80 + 40 * t, 10);
        boolean stopped = false;
        for (int i = 0; i < 30 && !stopped; i++, t += LOOP) stopped = check.update(t, 120 + (i % 2) * 0.05, 10 - (i % 3) * 0.04);
        assertTrue(stopped);
    }
}

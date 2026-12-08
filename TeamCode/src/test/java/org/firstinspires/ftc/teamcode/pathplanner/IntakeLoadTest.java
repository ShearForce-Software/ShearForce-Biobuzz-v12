package org.firstinspires.ftc.teamcode.pathplanner;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Currents from one of our intakes at power 1.0, one sample every 30 ms as its auto logged them:
 * empty 1.55 A; two pollen in, backed off the flower, 2.1-2.25 A. Default Settings (0.3 A margin).
 */
public class IntakeLoadTest {

    private final IntakeLoad load = new IntakeLoad(new IntakeLoad.Settings());
    private long now;

    /** This current for this long at this intake power, one sample per 30 ms. */
    private void feed(double amps, double power, long ms) {
        for (long t = 0; t < ms; t += 30) {
            load.update(amps, power, now);
            now += 30;
        }
    }

    @Test
    public void emptyRollerIsNotHeld() {
        feed(3.0, 1.0, 300);    // start-up surge, ignored
        feed(1.55, 1.0, 2000);  // driving to the flower, then backed off with nothing in
        assertEquals(1.55, load.empty(), 0.01);
        assertFalse(load.held());
    }

    @Test
    public void twoPollenInIsHeld() {
        feed(1.55, 1.0, 1000);
        feed(3.4, 1.0, 300);    // going through
        feed(2.15, 1.0, 600);   // in, backed off the flower
        assertTrue(load.held());
    }

    @Test
    public void heldIsReadOverTheLastWindowOnly() {
        feed(1.55, 1.0, 1000);
        feed(3.2, 1.0, 1000);   // pressing on the flower, nothing in
        feed(1.55, 1.0, 600);   // backed off: empty again
        assertFalse(load.held());
    }

    @Test
    public void notRunningOrFeedingIsNotRead() {
        assertFalse(load.held());            // never ran: no empty level yet
        feed(1.55, 1.0, 1000);
        feed(4.0, 0, 500);                   // shooting: the auto feeds power 0, not a pollen
        assertFalse(load.held());
        assertEquals(1.55, load.empty(), 0.01);
    }

    @Test
    public void emptyLevelIsKeptWhenTheIntakeStartsAgain() {
        feed(1.55, 1.0, 1000);
        feed(0, 0, 500);                     // intakeStop
        feed(2.2, 1.0, 1000);                // started again with pollen already in
        assertEquals(1.55, load.empty(), 0.01);
        assertTrue(load.held());
    }
}

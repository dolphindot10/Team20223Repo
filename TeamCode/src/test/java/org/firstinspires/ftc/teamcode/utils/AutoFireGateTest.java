package org.firstinspires.ftc.teamcode.utils;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class AutoFireGateTest {

    private static final double PULSE = 0.6;

    @Test
    public void notHeldNeverFeeds() {
        AutoFireGate gate = new AutoFireGate();
        assertFalse(gate.update(false, true, 0, PULSE));
        assertFalse(gate.update(false, true, 1, PULSE));
    }

    @Test
    public void heldButNotReadyWaits() {
        AutoFireGate gate = new AutoFireGate();
        assertFalse(gate.update(true, false, 0, PULSE));
        assertFalse(gate.update(true, false, 0.5, PULSE));
        // becomes ready -> feeds
        assertTrue(gate.update(true, true, 0.6, PULSE));
    }

    @Test
    public void rpmDipDuringFeedDoesNotStopTheBall() {
        AutoFireGate gate = new AutoFireGate();
        assertTrue(gate.update(true, true, 0, PULSE));
        // wheel slows as the ball goes through: not ready, still feeding
        assertTrue(gate.update(true, false, 0.3, PULSE));
        assertTrue(gate.update(true, false, 0.59, PULSE));
        assertTrue(gate.isFeeding(0.59));
        // feed over, still not ready -> waits for the wheel
        assertFalse(gate.update(true, false, 0.6, PULSE));
        assertFalse(gate.isFeeding(0.6));
        // back at speed -> next ball
        assertTrue(gate.update(true, true, 0.9, PULSE));
    }

    @Test
    public void lettingGoFinishesTheBallThenStops() {
        AutoFireGate gate = new AutoFireGate();
        assertTrue(gate.update(true, true, 0, PULSE));
        assertTrue(gate.update(false, true, 0.2, PULSE));
        assertFalse(gate.update(false, true, 0.7, PULSE));
    }

    @Test
    public void heldAndStaysReadyKeepsFeeding() {
        AutoFireGate gate = new AutoFireGate();
        for (double t = 0; t < 3; t += 0.02) {
            assertTrue("at " + t, gate.update(true, true, t, PULSE));
        }
    }
}

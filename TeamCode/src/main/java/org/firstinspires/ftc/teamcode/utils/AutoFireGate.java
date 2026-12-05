package org.firstinspires.ftc.teamcode.utils;

// decides when the transfer runs while the shoot button is held
// a feed only STARTS when the shooter is ready, then always runs for pulseSec,
// because the rpm dips as the ball goes through and stopping halfway jams the ball.
// after a feed it waits until ready again, so every ball leaves at the right speed
public class AutoFireGate {

    private double feedEndSec = Double.NEGATIVE_INFINITY;

    // call every loop. true = run the transfer this loop
    public boolean update(boolean held, boolean ready, double nowSec, double pulseSec) {
        // a ball already going in is always finished, even if the button is let go
        if (nowSec < feedEndSec) return true;
        if (held && ready) {
            feedEndSec = nowSec + pulseSec;
            return true;
        }
        return false;
    }

    // true while a feed is running
    public boolean isFeeding(double nowSec) {
        return nowSec < feedEndSec;
    }
}

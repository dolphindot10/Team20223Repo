package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.utils.AimingHelper;
import org.firstinspires.ftc.teamcode.utils.ShooterConfig;

// one shot for auto: spin up for where we are, wait until ready (with a timeout), shoot one ball
// doesnt block, so it works in OpMode state machines:
//
//   autoShooter.start(getRuntime());              // once, when you want a ball
//   AutoShooter.Status s = autoShooter.update(pose, getRuntime());  // every loop
//   if (s == DONE) ...next ball...   if (s == TIMED_OUT || s == OUT_OF_RANGE) ...give up or move...
//
// while it runs it calls shooter.update() and spindexer.update() itself, dont call them again that loop
public class AutoShooter {

    public enum Status {
        IDLE,          // start() not called yet
        SPINNING_UP,   // lining up the ball and waiting for isReadyToFire
        FIRING,        // the transfer is pushing the ball, it always finishes
        DONE,          // ball shot, spindexer moved to the next slot
        TIMED_OUT,     // wheel wasnt ready in AUTO_READY_TIMEOUT_SEC, nothing shot
        OUT_OF_RANGE   // too close or too far for the table, nothing shot
    }

    private final ShooterSubsystem shooter;
    private final TransferSubsystem transfer;
    private final SpindexerSubsystem spindexer;
    private final AimingHelper aiming;

    private Status status = Status.IDLE;
    private double startSec;
    private double distance;

    public AutoShooter(ShooterSubsystem shooter, TransferSubsystem transfer,
                       SpindexerSubsystem spindexer, AimingHelper aiming) {
        this.shooter = shooter;
        this.transfer = transfer;
        this.spindexer = spindexer;
        this.aiming = aiming;
    }

    // start one shot. the timeout counts from here
    public void start(double nowSec) {
        startSec = nowSec;
        status = Status.SPINNING_UP;
    }

    // call every loop until it says DONE, TIMED_OUT or OUT_OF_RANGE. the wheel keeps spinning after
    public Status update(Pose pose, double nowSec) {
        if (status == Status.SPINNING_UP || status == Status.FIRING) {
            distance = aiming.getShotDistance(pose);
            shooter.aimAt(distance);
        }
        shooter.update();

        switch (status) {
            case SPINNING_UP:
                if (!shooter.inRange(distance)) {
                    transfer.stop();
                    status = Status.OUT_OF_RANGE;
                    break;
                }
                // lines the slot up and grips while the wheel comes up to speed,
                // then only pushes once isReadyToFire
                transfer.update(spindexer, true, shooter.isReadyToFire());
                if (transfer.getState() == TransferSubsystem.State.FEEDING) {
                    status = Status.FIRING;
                } else if (nowSec - startSec > ShooterConfig.AUTO_READY_TIMEOUT_SEC) {
                    transfer.stop();
                    status = Status.TIMED_OUT;
                }
                break;

            case FIRING:
                // wantFeed false = finish this ball, dont start another
                transfer.update(spindexer, false, true);
                if (!transfer.isBusy()) status = Status.DONE;
                break;

            default:
                break;
        }
        spindexer.update();
        return status;
    }

    public Status getStatus() {
        return status;
    }

    // distance the last update used (shooter exit to the near edge)
    public double getDistance() {
        return distance;
    }

    // stop trying. a ball already being pushed gets cut off, so only use this when you have to
    public void cancel() {
        transfer.stop();
        status = Status.IDLE;
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Grips a ball from the spindexer with two servos, then a motor carries it into the shooter. */
public class TransferSubsystem {

    public enum State { IDLE, INDEXING, GRIPPING, FEEDING, RELEASING }

    // ---- PLACEHOLDERS: MEASURE THESE (positions kept close together so the first test is gentle) ----
    public static double RELEASE_POS = 0.40;
    public static double GRIP_POS = 0.60;
    public static double FEED_POWER = 0.9;
    public static double GRIP_SEC = 0.25;
    public static double FEED_SEC = 0.60;
    public static double RELEASE_SEC = 0.25;

    private DcMotorEx transferMotor;
    private Servo gripServo1;
    private Servo gripServo2;

    private State state = State.IDLE;
    private boolean ballFed = false;
    private final ElapsedTime stateTimer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        transferMotor = hwMap.get(DcMotorEx.class, "transferMotor");
        gripServo1 = hwMap.get(Servo.class, "transferServo1");
        gripServo2 = hwMap.get(Servo.class, "transferServo2");

        transferMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        // The grip servos are assumed to face each other, so one is mirrored.
        // If they move the same way instead of squeezing together, change this to FORWARD.
        gripServo1.setDirection(Servo.Direction.FORWARD);
        gripServo2.setDirection(Servo.Direction.REVERSE);

        stop();
    }

    /**
     * Call EVERY loop. While wantFeed is true, shoots slot after slot:
     * turn spindexer, grip, (wait for okToFire), run motor, release, next slot.
     * Letting go of wantFeed cancels, except a ball already being fed is always finished.
     */
    public void update(SpindexerSubsystem spindexer, boolean wantFeed, boolean okToFire) {
        switch (state) {
            case IDLE:
                if (wantFeed) {
                    spindexer.goToTransfer();
                    enter(State.INDEXING);
                }
                break;

            case INDEXING:
                if (!wantFeed) {
                    enter(State.IDLE);
                } else if (spindexer.isSettled()) {
                    grip();
                    enter(State.GRIPPING);
                }
                break;

            case GRIPPING:
                if (!wantFeed) {
                    ballFed = false;
                    release();
                    enter(State.RELEASING);
                } else if (stateTimer.seconds() >= GRIP_SEC && okToFire) {
                    transferMotor.setPower(FEED_POWER);
                    enter(State.FEEDING);
                }
                break;

            case FEEDING:
                // okToFire is ignored here on purpose: RPM dips as the ball goes through.
                if (stateTimer.seconds() >= FEED_SEC) {
                    ballFed = true;
                    release();
                    enter(State.RELEASING);
                }
                break;

            case RELEASING:
                if (stateTimer.seconds() >= RELEASE_SEC) {
                    if (ballFed) spindexer.next();
                    ballFed = false;
                    enter(State.IDLE);
                }
                break;
        }
    }

    /** Nothing else may move the spindexer while this is true. */
    public boolean isBusy() {
        return state != State.IDLE;
    }

    public State getState() {
        return state;
    }

    /** Grip and run the motor right now, without the spindexer (used by auto). */
    public void feed() {
        grip();
        transferMotor.setPower(FEED_POWER);
    }

    /** Stop everything, let go, and forget the current cycle. */
    public void stop() {
        if (transferMotor == null) return;
        release();
        ballFed = false;
        enter(State.IDLE);
    }

    private void grip() {
        gripServo1.setPosition(GRIP_POS);
        gripServo2.setPosition(GRIP_POS);
    }

    private void release() {
        transferMotor.setPower(0.0);
        gripServo1.setPosition(RELEASE_POS);
        gripServo2.setPosition(RELEASE_POS);
    }

    private void enter(State next) {
        state = next;
        stateTimer.reset();
    }
}

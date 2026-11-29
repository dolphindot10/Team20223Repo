package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.Constants;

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
        // tryGet = null instead of crashing if its not in the config
        transferMotor = hwMap.tryGet(DcMotorEx.class, Constants.TRANSFER_MOTOR_NAME);
        gripServo1 = hwMap.tryGet(Servo.class, Constants.TRANSFER_SERVO_1_NAME);
        gripServo2 = hwMap.tryGet(Servo.class, Constants.TRANSFER_SERVO_2_NAME);

        if (transferMotor != null) {
            transferMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            transferMotor.setDirection(Constants.TRANSFER_REVERSED
                    ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
        }

        // The grip servos are assumed to face each other, so one is mirrored.
        // If they move the same way instead of squeezing together, change this to FORWARD.
        if (gripServo1 != null) gripServo1.setDirection(Servo.Direction.FORWARD);
        if (gripServo2 != null) gripServo2.setDirection(Servo.Direction.REVERSE);
        // POLLEN ONLY: if the grip is fixed for one ball size, drop both servos
        // and have grip() and release() only run the motor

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
                    runMotor(FEED_POWER);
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
        runMotor(FEED_POWER);
    }

    /** Stop everything, let go, and forget the current cycle. */
    public void stop() {
        release();
        ballFed = false;
        enter(State.IDLE);
    }

    private void grip() {
        setGrip(GRIP_POS);
    }

    private void release() {
        runMotor(0.0);
        setGrip(RELEASE_POS);
    }

    private void setGrip(double pos) {
        if (gripServo1 != null) gripServo1.setPosition(pos);
        if (gripServo2 != null) gripServo2.setPosition(pos);
    }

    private void runMotor(double power) {
        if (transferMotor != null) transferMotor.setPower(power);
    }

    // just the motor, no spindexer or grip. for manual driving
    public void runManual(double power) {
        state = State.IDLE;
        runMotor(power);
    }

    // false = transfer motor missing from the config
    public boolean isConnected() {
        return transferMotor != null;
    }

    private void enter(State next) {
        state = next;
        stateTimer.reset();
    }
}

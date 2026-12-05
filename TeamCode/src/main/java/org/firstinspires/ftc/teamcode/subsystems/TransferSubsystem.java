package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.Constants;

/** A motor carries a ball from the spindexer into the shooter. A servo closes on the ball first, then opens again. */
public class TransferSubsystem {

    public enum State { IDLE, INDEXING, GRIPPING, FEEDING, RELEASING }

    // ---- PLACEHOLDERS: MEASURE THESE (positions kept close together so the first test is gentle) ----
    public static double FEED_POWER = Constants.TRANSFER_POWER;
    public static double GRIP_SEC = 0.25;
    public static double FEED_SEC = 0.60;
    public static double RELEASE_SEC = 0.25;

    private DcMotorEx transferMotor;
    private Servo gapServo; // positional mode
    private double openPos = Constants.TRANSFER_OPEN_POS;
    private double closedPos = Constants.TRANSFER_CLOSED_POS;
    private boolean closed = false;
    private double lastPos = Double.NaN;
    private final ElapsedTime gripTimer = new ElapsedTime();

    private State state = State.IDLE;
    private boolean ballFed = false;
    private final ElapsedTime stateTimer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        // tryGet = null instead of crashing if its not in the config
        transferMotor = hwMap.tryGet(DcMotorEx.class, Constants.TRANSFER_MOTOR_NAME);
        gapServo = hwMap.tryGet(Servo.class, Constants.TRANSFER_SERVO_NAME);

        if (transferMotor != null) {
            transferMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            transferMotor.setDirection(Constants.TRANSFER_REVERSED
                    ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
        }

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

    // teleop button: open or closed
    public void setClosed(boolean close) {
        if (close) grip();
        else setServoOpen();
    }

    public boolean isClosed() {
        return closed;
    }

    private void setServoOpen() {
        closed = false;
        setServo(openPos);
    }

    // teleop: hold the button = close, wait for the grip, then run the motor
    public void shoot(double power) {
        state = State.IDLE;
        grip();
        runMotor(gripped() ? power : 0);
    }

    // teleop: button let go = stop and open
    public void openAndStop() {
        state = State.IDLE;
        release();
    }

    private void grip() {
        if (!closed) gripTimer.reset();
        closed = true;
        setServo(closedPos);
    }

    private void release() {
        runMotor(0.0);
        closed = false;
        setServo(openPos);
    }

    // true once its had time to squeeze, or right away if the servo isnt set up
    private boolean gripped() {
        boolean servoSetUp = gapServo != null && !Double.isNaN(openPos) && !Double.isNaN(closedPos);
        return !servoSetUp || gripTimer.seconds() >= GRIP_SEC;
    }

    // only sends it when it changes
    private void setServo(double pos) {
        if (gapServo == null || Double.isNaN(pos) || pos == lastPos) return;
        gapServo.setPosition(pos);
        lastPos = pos;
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

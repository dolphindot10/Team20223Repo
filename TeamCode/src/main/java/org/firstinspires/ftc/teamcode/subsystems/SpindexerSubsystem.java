package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.Constants;

// 4 slot spindexer. two axons on one gear so both ALWAYS get the same power
// moves to a slot using the axon position wire. if that fails it moves by time
// put slot 1 at the intake by hand before INIT
// started from arya's version, same method names so the transfer still works
public class SpindexerSubsystem {

    private CRServo servo1;
    private CRServo servo2;
    private AnalogInput analog0; // axon position wires
    private AnalogInput analog2;
    private AnalogInput sensor; // the one we use, they turn together

    // position wire tracking, in total servo degrees since INIT
    private double servoDeg = 0;
    private double lastRawDeg = 0;
    private boolean seeking = false;
    private double targetDeg = 0;
    private double targetSlot = 0;
    private double startError = 0;
    private String problem = null; // why we gave up on the wire
    private boolean aligned = false;

    private int slot = 0;
    private boolean reversed2 = Constants.SPINDEXER_SERVO_2_REVERSED;

    // where we think it is, counted in slots (0 = slot 1 at the intake)
    private double position = 0;
    private double moveFrom = 0;
    private double moveBy = 0;
    private double moveSec = 0;
    private final ElapsedTime moveTimer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        servo1 = hwMap.tryGet(CRServo.class, Constants.SPINDEXER_SERVO_1_NAME);
        servo2 = hwMap.tryGet(CRServo.class, Constants.SPINDEXER_SERVO_2_NAME);

        analog0 = hwMap.tryGet(AnalogInput.class, Constants.SPINDEXER_ANALOG_0_NAME);
        analog2 = hwMap.tryGet(AnalogInput.class, Constants.SPINDEXER_ANALOG_2_NAME);

        reversed2 = Constants.SPINDEXER_SERVO_2_REVERSED;
        if (servo1 != null) servo1.setDirection(direction(Constants.SPINDEXER_SERVO_1_REVERSED));
        if (servo2 != null) servo2.setDirection(direction(reversed2));

        slot = 0;
        position = 0;
        moveBy = 0;
        moveSec = 0;
        seeking = false;
        problem = null;
        servoDeg = 0;
        sensor = analog0 != null ? analog0 : analog2;
        if (sensor != null) lastRawDeg = rawDeg();
        alignTo(Constants.SPINDEXER_ALIGN_DEG);
        setPower(0);
    }

    // makes the slot spots line up with the transfer, using the servo angle at a lined up spot
    // NaN = wherever it was at INIT counts as lined up
    public void alignTo(double alignDeg) {
        // the servo angle only tells us the slot if slots repeat every whole servo turn
        boolean wholeSlots = Math.abs(360.0 / degPerSlot() - Math.round(360.0 / degPerSlot())) < 1e-6;
        aligned = hasPosition() && !Double.isNaN(alignDeg) && wholeSlots;
        if (!aligned) return;
        track();
        double off = rawDeg() - alignDeg;
        if (Constants.SPINDEXER_ANALOG_REVERSED) off = -off;
        servoDeg = ((off % 360) + 360) % 360;
        lastRawDeg = rawDeg();
        position = wrap(servoDeg / degPerSlot());
    }

    // one click: go to the next lined up spot that way (+1 or -1)
    public void step(int direction) {
        if (!hasPosition()) {
            if (direction > 0) next();
            else previous();
            goToIntake();
            return;
        }
        track();
        // count from where its going if its still moving, so fast clicks add up
        double from = (seeking ? targetDeg : servoDeg) / degPerSlot();
        // already right on a spot counts as being there
        double to = direction > 0 ? Math.floor(from + 0.1) + 1 : Math.ceil(from - 0.1) - 1;
        slot = (int) wrap(to);
        targetSlot = wrap(to);
        targetDeg = to * degPerSlot();
        startError = Math.abs(targetDeg - servoDeg);
        seeking = true;
        moveTimer.reset();
        moveSec = 0;
        seek();
    }

    // servo angle from the wire (0 to 360), NaN if there isnt one
    public double getServoAngle() {
        return sensor == null ? Double.NaN : rawDeg();
    }

    // true if the slot spots come from SPINDEXER_ALIGN_DEG
    public boolean isAligned() {
        return aligned;
    }

    // true if we know where it is from the axon wire
    public boolean hasPosition() {
        return sensor != null && problem == null;
    }

    public String getProblem() {
        return problem;
    }

    // where it is in slots, 0 = slot 1 at the intake
    public double getPosition() {
        return position;
    }

    // false = a servo is missing from the config. dont run just one
    public boolean isConnected() {
        return servo1 != null && servo2 != null;
    }

    // volts on each axon wire, NaN if its not in the config
    public double getAnalog0() {
        return analog0 == null ? Double.NaN : analog0.getVoltage();
    }

    public double getAnalog2() {
        return analog2 == null ? Double.NaN : analog2.getVoltage();
    }

    public boolean hasServo1() {
        return servo1 != null;
    }

    public boolean hasServo2() {
        return servo2 != null;
    }

    // for the test opmode: flip which way servo 2 pushes
    public void flipServo2() {
        stop();
        reversed2 = !reversed2;
        if (servo2 != null) servo2.setDirection(direction(reversed2));
    }

    public boolean isServo2Reversed() {
        return reversed2;
    }

    // for the test opmode: run just one servo (1 or 2), or both (0)
    // the other one gets turned fully off so it can be pushed around by the gear
    public void testSpin(int which, double power) {
        moveBy = 0;
        seeking = false;
        if (which == 0) {
            enable(servo1);
            enable(servo2);
            setPower(power);
            return;
        }
        CRServo on = which == 1 ? servo1 : servo2;
        CRServo off = which == 1 ? servo2 : servo1;
        disable(off);
        enable(on);
        if (on != null) on.setPower(power);
    }

    private void enable(CRServo servo) {
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
    }

    private void disable(CRServo servo) {
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
    }

    private static DcMotorSimple.Direction direction(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    public void next() {
        slot = (slot + 1) % Constants.SPINDEXER_SLOTS;
    }

    public void previous() {
        slot = (slot + Constants.SPINDEXER_SLOTS - 1) % Constants.SPINDEXER_SLOTS;
    }

    // put the current slot at the intake
    public void goToIntake() {
        moveTo(slot);
    }

    // put the current slot at the transfer
    public void goToTransfer() {
        moveTo(slot + Constants.SPINDEXER_TRANSFER_OFFSET_SLOTS);
    }

    // call every loop, this tracks the wire and stops the servos
    public void update() {
        track();
        if (seeking) {
            seek();
            return;
        }
        if (moveBy == 0) return;
        if (moveTimer.seconds() >= moveSec) {
            setPower(0);
            position = wrap(moveFrom + moveBy);
            moveBy = 0;
        }
    }

    // true once the move is done and had a moment to stop
    public boolean isSettled() {
        return !seeking && moveBy == 0 && moveTimer.seconds() >= moveSec + Constants.SPINDEXER_SETTLE_SEC;
    }

    // wherever it is now counts as slot 1 at the intake
    public void zeroHere() {
        stop();
        slot = 0;
        position = 0;
        servoDeg = 0;
    }

    public int getSlot() {
        return slot;
    }

    // spin by hand. forgets any timed move
    public void spin(double power) {
        moveBy = 0;
        seeking = false;
        setPower(power);
    }

    public void stop() {
        position = estimate();
        moveBy = 0;
        seeking = false;
        setPower(0);
    }

    private void moveTo(double target) {
        target = wrap(target);
        if (hasPosition()) {
            seekTo(target);
            return;
        }

        // already going there (or there)
        if (Math.abs(shortest(target - wrap(moveBy == 0 ? position : moveFrom + moveBy))) < 0.01) return;

        // start from wherever we are now, even mid move
        moveFrom = estimate();
        moveBy = shortest(target - moveFrom);
        moveSec = Math.abs(moveBy) * Constants.SPINDEXER_SEC_PER_SLOT;
        moveTimer.reset();
        setPower(Math.signum(moveBy) * Constants.SPINDEXER_POWER);
    }

    private void seekTo(double target) {
        if (seeking && target == targetSlot) return; // already on the way
        track();
        double error = shortest(target - position) * degPerSlot();
        if (!seeking && Math.abs(error) <= Constants.SPINDEXER_TOLERANCE_DEG) return;
        targetSlot = target;
        targetDeg = servoDeg + error;
        startError = Math.abs(error);
        seeking = true;
        moveTimer.reset();
        moveSec = 0;
        seek();
    }

    // push toward the target, slower as we get close
    private void seek() {
        double error = targetDeg - servoDeg;
        if (Math.abs(error) <= Constants.SPINDEXER_TOLERANCE_DEG) {
            finishSeek();
        } else if (Math.abs(error) > startError + 40) {
            problem = "axon wire reads BACKWARDS, flip SPINDEXER_ANALOG_REVERSED";
            finishSeek();
        } else if (moveTimer.seconds() > Constants.SPINDEXER_MOVE_TIMEOUT_SEC + startError / 100) {
            problem = "didnt get there. jammed or axon wire unplugged";
            finishSeek();
        } else {
            double power = Math.max(Constants.SPINDEXER_MIN_POWER,
                    Math.min(Constants.SPINDEXER_MAX_POWER, Math.abs(error) * Constants.SPINDEXER_KP));
            setPower(Math.signum(error) * power);
        }
    }

    private void finishSeek() {
        seeking = false;
        setPower(0);
        moveTimer.reset(); // settle time starts now
        moveSec = 0;
    }

    // add up how far the servo turned since last loop
    private void track() {
        if (!hasPosition()) return;
        double raw = rawDeg();
        double change = raw - lastRawDeg;
        if (change > 180) change -= 360; // wrapped past 360
        if (change < -180) change += 360;
        lastRawDeg = raw;
        servoDeg += Constants.SPINDEXER_ANALOG_REVERSED ? -change : change;
        position = wrap(servoDeg / degPerSlot());
    }

    // 0 to 3.3 volts is one servo turn
    private double rawDeg() {
        return sensor.getVoltage() / 3.3 * 360.0;
    }

    private double degPerSlot() {
        return 360.0 / Constants.SPINDEXER_SLOTS / Constants.SPINDEXER_GEAR_RATIO;
    }

    // best guess of where it is right now
    private double estimate() {
        if (moveBy == 0) return position;
        double done = Math.min(1.0, moveTimer.seconds() / moveSec);
        return wrap(moveFrom + moveBy * done);
    }

    private double wrap(double slots) {
        double n = Constants.SPINDEXER_SLOTS;
        return ((slots % n) + n) % n;
    }

    // go the short way around
    private double shortest(double slots) {
        double n = Constants.SPINDEXER_SLOTS;
        double d = wrap(slots);
        return d > n / 2 ? d - n : d;
    }

    private void setPower(double power) {
        if (!isConnected()) return;
        servo1.setPower(power);
        servo2.setPower(power);
    }
}

/* ============================================================
   IF THE goBILDA SERVOS GET SWITCHED TO NORMAL (position) MODE
   - change both to "Servo" in the driver hub config
   - this is arya's way, exact spots and no drifting

   public static double[] INTAKE_POS = {0.30, 0.385, 0.47, 0.555};
   public static double[] TRANSFER_POS = {0.47, 0.555, 0.64, 0.725};

   private Servo servo1, servo2;

   public void goToIntake()   { moveTo(INTAKE_POS[slot]); }
   public void goToTransfer() { moveTo(TRANSFER_POS[slot]); }

   private void moveTo(double pos) {
       servo1.setPosition(pos);
       servo2.setPosition(pos);
       // keep arya's settle timer here, wait longer for bigger moves
   }
   ============================================================ */

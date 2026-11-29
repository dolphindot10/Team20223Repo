package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.Constants;

// 4 slot spindexer. two servos on one gear so both ALWAYS get the same power
// goBILDA continuous rotation = no position, so we move by time
// put slot 1 at the intake by hand before INIT, and expect it to drift
// started from arya's version, same method names so the transfer still works
public class SpindexerSubsystem {

    private CRServo servo1;
    private CRServo servo2;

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

        reversed2 = Constants.SPINDEXER_SERVO_2_REVERSED;
        if (servo1 != null) servo1.setDirection(direction(Constants.SPINDEXER_SERVO_1_REVERSED));
        if (servo2 != null) servo2.setDirection(direction(reversed2));

        slot = 0;
        position = 0;
        moveBy = 0;
        moveSec = 0;
        setPower(0);
    }

    // false = a servo is missing from the config. dont run just one
    public boolean isConnected() {
        return servo1 != null && servo2 != null;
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

    // call every loop, this is what stops the servos
    public void update() {
        if (moveBy == 0) return;
        if (moveTimer.seconds() >= moveSec) {
            setPower(0);
            position = wrap(moveFrom + moveBy);
            moveBy = 0;
        }
    }

    // true once the move is done and had a moment to stop
    public boolean isSettled() {
        return moveBy == 0 && moveTimer.seconds() >= moveSec + Constants.SPINDEXER_SETTLE_SEC;
    }

    public int getSlot() {
        return slot;
    }

    // spin by hand. forgets any timed move
    public void spin(double power) {
        moveBy = 0;
        setPower(power);
    }

    public void stop() {
        position = estimate();
        moveBy = 0;
        setPower(0);
    }

    private void moveTo(double target) {
        target = wrap(target);

        // already going there (or there)
        if (Math.abs(shortest(target - wrap(moveBy == 0 ? position : moveFrom + moveBy))) < 0.01) return;

        // start from wherever we are now, even mid move
        moveFrom = estimate();
        moveBy = shortest(target - moveFrom);
        moveSec = Math.abs(moveBy) * Constants.SPINDEXER_SEC_PER_SLOT;
        moveTimer.reset();
        setPower(Math.signum(moveBy) * Constants.SPINDEXER_POWER);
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
   IF WE SWITCH TO AN AXON SERVO (has a position wire)
   - plug the analog wire into an analog port, name it spindexerAnalog
   - add to utils/Constants:
       SPINDEXER_ANALOG_NAME = "spindexerAnalog"
       SPINDEXER_GEAR_RATIO = 3.0        spindexer turns per servo turn, check CAD
       SPINDEXER_KP = 0.01               power per degree of error
       SPINDEXER_TOLERANCE_DEG = 3.0
   - then swap these pieces into the class above, no more timing

   private AnalogInput analog;
   private double servoDeg = 0;      // total degrees the servo has turned
   private double lastRawDeg = 0;
   private double targetDeg = 0;

   // in init:
   analog = hwMap.get(AnalogInput.class, Constants.SPINDEXER_ANALOG_NAME);
   lastRawDeg = rawDeg();

   // analog is 0 to 3.3 volts for one servo turn
   private double rawDeg() {
       return analog.getVoltage() / 3.3 * 360.0;
   }

   // call every loop
   public void update() {
       double raw = rawDeg();
       double change = raw - lastRawDeg;
       if (change > 180) change -= 360;     // wrapped past 360 -> 0
       if (change < -180) change += 360;
       servoDeg += change;
       lastRawDeg = raw;

       double error = targetDeg - servoDeg;
       double power = Math.max(-0.5, Math.min(0.5, error * Constants.SPINDEXER_KP));
       if (Math.abs(error) < Constants.SPINDEXER_TOLERANCE_DEG) power = 0;
       setPower(power);
   }

   private void moveTo(double slots) {
       double wanted = slots * (360.0 / Constants.SPINDEXER_SLOTS) / Constants.SPINDEXER_GEAR_RATIO;
       double oneTurn = 360.0 / Constants.SPINDEXER_GEAR_RATIO;
       // pick the closest copy of that spot
       while (wanted - targetDeg > oneTurn / 2) wanted -= oneTurn;
       while (targetDeg - wanted > oneTurn / 2) wanted += oneTurn;
       targetDeg = wanted;
   }

   public boolean isSettled() {
       return Math.abs(targetDeg - servoDeg) < Constants.SPINDEXER_TOLERANCE_DEG;
   }
   ============================================================ */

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

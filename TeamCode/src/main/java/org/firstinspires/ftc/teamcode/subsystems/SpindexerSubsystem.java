package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/** 4-slot spindexer. Two servos are locked to one gear, so both ALWAYS get the same position. */
public class SpindexerSubsystem {

    public static final int SLOTS = 4;

    // ---- PLACEHOLDERS: MEASURE THESE ----
    /** Servo position that puts each slot at the intake. */
    public static double[] INTAKE_POS = {0.30, 0.385, 0.47, 0.555};
    /** Servo position that puts each slot at the transfer. */
    public static double[] TRANSFER_POS = {0.47, 0.555, 0.64, 0.725};
    /** Time to wait after a move = SETTLE_BASE_SEC + servo travel * SETTLE_SEC_PER_UNIT. */
    public static double SETTLE_BASE_SEC = 0.15;
    public static double SETTLE_SEC_PER_UNIT = 1.5;

    private Servo servo1;
    private Servo servo2;

    private int slot = 0;
    private double commandedPos = INTAKE_POS[0];
    private double settleSec = 0.0;
    private final ElapsedTime moveTimer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        servo1 = hwMap.get(Servo.class, "spindexerServo1");
        servo2 = hwMap.get(Servo.class, "spindexerServo2");
        slot = 0;
        moveTo(INTAKE_POS[0]);
        settleSec = SETTLE_BASE_SEC + SETTLE_SEC_PER_UNIT; // start position unknown, assume the longest move
        moveTimer.reset();
    }

    public void next() {
        slot = (slot + 1) % SLOTS;
    }

    public void previous() {
        slot = (slot + SLOTS - 1) % SLOTS;
    }

    /** Put the current slot at the intake. */
    public void goToIntake() {
        moveTo(INTAKE_POS[slot]);
    }

    /** Put the current slot at the transfer. */
    public void goToTransfer() {
        moveTo(TRANSFER_POS[slot]);
    }

    /** True once the last move has had time to finish. (Timed: the servos give no position feedback.) */
    public boolean isSettled() {
        return moveTimer.seconds() >= settleSec;
    }

    public int getSlot() {
        return slot;
    }

    private void moveTo(double pos) {
        double travel = Math.abs(pos - commandedPos);
        if (travel > 0.002) {
            // If the last move was interrupted, its leftover time still counts.
            double leftover = Math.max(0.0, settleSec - moveTimer.seconds());
            settleSec = leftover + SETTLE_BASE_SEC + travel * SETTLE_SEC_PER_UNIT;
            moveTimer.reset();
        }
        commandedPos = pos;
        servo1.setPosition(pos);
        servo2.setPosition(pos);
    }
}

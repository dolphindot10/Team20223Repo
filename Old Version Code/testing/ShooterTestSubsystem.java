package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.Constants;

// the 2 flywheel motors, plus the hood and mover servos if they're in the config
// both get the same speed so they stay synced
public class ShooterTestSubsystem {

    private DcMotorEx left;
    private DcMotorEx right;
    private double targetRpm = 0;
    private boolean rightReversed = false;

    private DcMotorEx transfer;
    private Servo hoodServo;
    private Servo mover1;
    private Servo mover2;

    // NaN = hasnt moved yet
    private double hood = Double.NaN;
    private double mover = Double.NaN;

    // each ball remembers its own mover spot
    private boolean nectar = false;
    private double pollenMover = Double.NaN;
    private double nectarMover = Double.NaN;

    // same thing for the transfer
    private Servo transferServo;
    private double transferPos = Double.NaN;
    private double pollenTransfer = TestConstants.TRANSFER_POLLEN_POS;
    private double nectarTransfer = TestConstants.TRANSFER_NECTAR_POS;

    public void init(HardwareMap hwMap) {
        left = hwMap.get(DcMotorEx.class, TestConstants.SHOOTER_LEFT_MOTOR_NAME);
        right = hwMap.get(DcMotorEx.class, TestConstants.SHOOTER_RIGHT_MOTOR_NAME);

        left.setDirection(DcMotorSimple.Direction.FORWARD);
        // starts NOT reversed, triangle in the rpm  test flips it
        rightReversed = TestConstants.REVERSE_RIGHT_MOTOR;
        right.setDirection(rightReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        transfer = hwMap.tryGet(DcMotorEx.class, Constants.TRANSFER_MOTOR_NAME);
        if (transfer != null) transfer.setDirection(Constants.TRANSFER_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // dont send these a position here, nothing should move in init
        hoodServo = hwMap.tryGet(Servo.class, TestConstants.HOOD_SERVO_NAME);
        transferServo = hwMap.tryGet(Servo.class, TestConstants.TRANSFER_SERVO_NAME);
        mover1 = hwMap.tryGet(Servo.class, TestConstants.MOVER_SERVO_1_NAME);
        mover2 = hwMap.tryGet(Servo.class, TestConstants.MOVER_SERVO_2_NAME);
        if (mover2 != null) mover2.setDirection(TestConstants.MOVER_2_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        // velocity mode needs both encoder cables plugged in
        PIDFCoefficients pidf = new PIDFCoefficients(
                TestConstants.P, TestConstants.I, TestConstants.D, TestConstants.F);
        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, dont brake the wheel
        }
    }

    // same speed to both, thats what keeps them synced
    public void setRpm(double rpm) {
        targetRpm = Math.max(0, Math.min(TestConstants.MAX_RPM, rpm));
        double ticksPerSec = targetRpm * TestConstants.TICKS_PER_REV / 60.0;
        left.setVelocity(ticksPerSec);
        right.setVelocity(ticksPerSec);
    }

    // spin just one motor, the other one stays off
    public void setOneRpm(boolean useLeft, double rpm) {
        targetRpm = Math.max(0, Math.min(TestConstants.MAX_RPM, rpm));
        double ticksPerSec = targetRpm * TestConstants.TICKS_PER_REV / 60.0;
        left.setVelocity(useLeft ? ticksPerSec : 0);
        right.setVelocity(useLeft ? 0 : ticksPerSec);
    }

    // flip which way the right motor spins. stops first so it doesnt slam
    public void flipRight() {
        stop();
        rightReversed = !rightReversed;
        right.setDirection(rightReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }

    public boolean isRightReversed() {
        return rightReversed;
    }

    // push a ball into the flywheel
    public void feed(boolean on) {
        if (transfer != null) transfer.setPower(on ? TestConstants.FEED_POWER : 0);
    }

    public boolean hasTransfer() {
        return transfer != null;
    }

    public boolean hasHood() {
        return hoodServo != null;
    }

    public boolean hasMover() {
        return mover1 != null || mover2 != null;
    }

    // first press goes to the middle, after that it steps
    public void nudgeHood(double step) {
        if (hoodServo == null) return;
        hood = next(hood, step);
        hoodServo.setPosition(hood);
    }

    public void nudgeMover(double step) {
        if (mover1 == null && mover2 == null) return;
        moveMover(next(mover, step));
        if (nectar) nectarMover = mover;
        else pollenMover = mover;
    }

    public void nudgeTransfer(double step) {
        if (transferServo == null) return;
        moveTransfer(next(transferPos, step));
        if (nectar) nectarTransfer = transferPos;
        else pollenTransfer = transferPos;
    }

    // switch balls. goes to that ball's spot if we found one already
    public void setNectar(boolean isNectar) {
        nectar = isNectar;
        double saved = nectar ? nectarMover : pollenMover;
        if (!Double.isNaN(saved)) moveMover(saved);
        double savedTransfer = nectar ? nectarTransfer : pollenTransfer;
        if (!Double.isNaN(savedTransfer)) moveTransfer(savedTransfer);
    }

    public boolean isNectar() {
        return nectar;
    }

    public double getHood() {
        return hood;
    }

    public double getMover() {
        return mover;
    }

    // false = we havent found this ball's gaps yet, so the wheels could still be set for the other ball
    public boolean gapsSet() {
        if (hasMover() && Double.isNaN(nectar ? nectarMover : pollenMover)) return false;
        return transferServo == null || !Double.isNaN(nectar ? nectarTransfer : pollenTransfer);
    }

    public boolean hasTransferServo() {
        return transferServo != null;
    }

    public double getTransfer() {
        return transferPos;
    }

    private void moveTransfer(double position) {
        if (transferServo == null) return;
        transferPos = position;
        transferServo.setPosition(position);
    }

    private void moveMover(double position) {
        mover = position;
        if (mover1 != null) mover1.setPosition(position);
        if (mover2 != null) mover2.setPosition(position);
    }

    private double next(double now, double step) {
        if (Double.isNaN(now)) return TestConstants.SERVO_START_POS;
        return Math.max(0, Math.min(1, now + step));
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getLeftRpm() {
        return Math.abs(left.getVelocity()) * 60.0 / TestConstants.TICKS_PER_REV;
    }

    public double getRightRpm() {
        return Math.abs(right.getVelocity()) * 60.0 / TestConstants.TICKS_PER_REV;
    }

    public void stop() {
        setRpm(0);
    }
}

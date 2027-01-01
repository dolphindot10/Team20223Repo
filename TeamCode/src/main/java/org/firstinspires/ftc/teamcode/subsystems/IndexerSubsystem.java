package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

// the indexer, one motor that moves balls from the intake up to the shooters
public class IndexerSubsystem {
    // the motor
    private DcMotorEx motor;

    // the last power we sent
    private double power = 0;

    // runs once on INIT
    public void init(HardwareMap hwMap) {
        // find it by name
        motor = hwMap.tryGet(DcMotorEx.class, Constants.INDEXER_MOTOR_NAME);

        // not there? try the old name transfer_motor
        if (motor == null) motor = hwMap.tryGet(DcMotorEx.class, Constants.TRANSFER_MOTOR_NAME);

        // still nothing, give up. no crash
        if (motor == null) return;

        // flip INDEXER_REVERSED in Constants if balls go down
        motor.setDirection(Constants.INDEXER_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // just use power
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // stop right away at power 0
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // + moves balls up, - moves them down
    // p is the power we get, power is the one we save
    public void setPower(double p) {
        power = p;

        // a one line if. only runs the motor if it was found
        if (motor != null) motor.setPower(p);
    }

    // indexer off
    public void stop() {
        setPower(0);
    }

    // what power its running at
    public double getPower() {
        return power;
    }

    // how fast it really spins
    // only for the screen, nothing waits for it
    public double getRpm() {
        if (motor == null) return 0;

        // ticks per second / ticks per turn = turns per second. times 60 = rpm
        return motor.getVelocity() / Constants.INDEXER_TICKS_PER_REV * 60.0;
    }

    // false = not in the config
    public boolean isConnected() {
        return motor != null;
    }
}

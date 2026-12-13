package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

// WHAT THIS IS
// the new robot's indexer. one motor, and a belt turns both wheels
// opmodes say "spin at 0.5 power" and this file talks to the motor
//
// power = how hard the motor pushes. 1 = full forward, -1 = full backward, 0 = off
public class IndexerSubsystem {

    // DcMotorEx = a motor that can also read its speed
    // null = nothing found in the config with that name
    private DcMotorEx motor;

    // the power we last asked for, so the opmode can show it "(Yeah I dont understand this one)"
    private double power = 0;

    // runs once at INIT. finds the motor and sets it up
    public void init(HardwareMap hwMap) {
        // tryGet gives null instead of crashing if the name isnt in the config
        motor = hwMap.tryGet(DcMotorEx.class, Constants.INDEXER_MOTOR_NAME);
        if (motor == null) return; // no motor, nothing to set up "(what does return mean?)"

        // which way counts as forward. flip INDEXER_REVERSED in Constants if balls go the wrong way
        motor.setDirection(Constants.INDEXER_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD); //"(What does the "?" mean and what does the ":" mean?)"

        // plain power, no speed control. the encoder still counts so we can show rpm
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // BRAKE = when power goes to 0, stop right away
        // so balls dont keep rolling into the flywheel
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // spin at this power. -1 to 1, + = forward, - = backward
    public void setPower(double p) {
        power = p;
        if (motor != null) motor.setPower(p); // only if the motor exists
    }

    // stop (brakes)
    public void stop() {
        setPower(0);
    }

    // the power we asked for
    public double getPower() {
        return power;
    }

    // how fast its REALLY spinning
    // getVelocity = ticks per second. divide by ticks per turn, times 60 seconds = rpm
    // only right if INDEXER_TICKS_PER_REV in Constants matches the real motor
    public double getRpm() {
        if (motor == null) return 0;
        return motor.getVelocity() / Constants.INDEXER_TICKS_PER_REV * 60.0;
    }

    // false = the motor isnt in the config. opmodes use this to show a warning
    public boolean isConnected() {
        return motor != null;
    }
}

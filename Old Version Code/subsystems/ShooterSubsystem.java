package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.LookupTable;
import org.firstinspires.ftc.teamcode.utils.ShooterConfig;
import org.firstinspires.ftc.teamcode.utils.ShooterLUT;

// flywheel (2 motors on one shaft), the 2 mover servos, and the hood
// looks up how fast to spin from how far away the hive is
public class ShooterSubsystem {

    private DcMotorEx motor1;
    private DcMotorEx motor2;
    private Servo mover1;
    private Servo mover2;
    private Servo hood; // null if not in the config

    // one set of tables per ball size
    private LookupTable pollenRpm;
    private LookupTable nectarRpm;
    private LookupTable pollenHood;
    private LookupTable nectarHood;
    private ShooterLUT lut;

    private boolean nectar = false; // false = pollen
    private double targetRpm = 0;
    private int readyLoops = 0;

    public void init(HardwareMap hwMap) {
        // tryGet = null instead of crashing if its not in the config
        motor1 = hwMap.tryGet(DcMotorEx.class, Constants.SHOOTER_MOTOR_1_NAME);
        motor2 = hwMap.tryGet(DcMotorEx.class, Constants.SHOOTER_MOTOR_2_NAME);
        mover1 = hwMap.tryGet(Servo.class, Constants.MOVER_SERVO_1_NAME);
        mover2 = hwMap.tryGet(Servo.class, Constants.MOVER_SERVO_2_NAME);
        if (mover2 != null && Constants.MOVER_SERVO_2_REVERSED) mover2.setDirection(Servo.Direction.REVERSE);
        hood = hwMap.tryGet(Servo.class, Constants.HOOD_SERVO_NAME);

        // which motor spins backwards is set in Constants
        if (motor1 != null) motor1.setDirection(Constants.SHOOTER_MOTOR_1_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        if (motor2 != null) motor2.setDirection(Constants.SHOOTER_MOTOR_2_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // velocity mode needs the encoder plugged in on BOTH motors
        PIDFCoefficients pidf = new PIDFCoefficients(
                Constants.SHOOTER_P, Constants.SHOOTER_I, Constants.SHOOTER_D, Constants.SHOOTER_F);
        for (DcMotorEx m : new DcMotorEx[]{motor1, motor2}) {
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast, dont brake a heavy wheel
        }

        setHoodPosition(Constants.HOOD_DOWN_POS);

        // crashes right here if a table is set up wrong, not mid match
        pollenRpm = new LookupTable(Constants.POLLEN_DISTANCES, Constants.POLLEN_RPM);
        nectarRpm = new LookupTable(Constants.NECTAR_DISTANCES, Constants.NECTAR_RPM);
        pollenHood = new LookupTable(Constants.POLLEN_DISTANCES, Constants.POLLEN_HOOD);
        nectarHood = new LookupTable(Constants.NECTAR_DISTANCES, Constants.NECTAR_HOOD);
        lut = ShooterLUT.fromConfig();

        setNectar(false);
        // POLLEN ONLY: no setNectar, no nectar tables, no mover buttons
        // setMoverPosition(Constants.MOVER_POLLEN_POS);
    }

    // false = a flywheel motor is missing from the config
    public boolean isConnected() {
        return motor1 != null && motor2 != null;
    }

    // hood by hand (dpad). does nothing until USE_HOOD is on
    public void setHoodPosition(double position) {
        if (Constants.USE_HOOD && hood != null) hood.setPosition(position);
    }

    // pick which ball we're shooting. moves the mover to fit it
    public void setNectar(boolean isNectar) {
        nectar = isNectar;
        setMoverPosition(isNectar ? Constants.MOVER_NECTAR_POS : Constants.MOVER_POLLEN_POS);
    }

    // does nothing until USE_MOVER is on
    public void setMoverPosition(double position) {
        if (!Constants.USE_MOVER || mover1 == null || mover2 == null) return;
        mover1.setPosition(position);
        mover2.setPosition(position);
    }

    public boolean isNectar() {
        return nectar;
    }

    // the rpm table for the ball we have right now
    private LookupTable rpmTable() {
        // POLLEN ONLY: return pollenRpm;
        return nectar ? nectarRpm : pollenRpm;
    }

    // true if this distance is inside the table. outside it we dont shoot
    public boolean inRange(double distance) {
        if (Constants.USE_SHOOTER_LUT) return lut.inRange(nearEdge(distance));
        return rpmTable().inRange(distance);
    }

    // what the table says for this distance (doesnt spin anything)
    public double getTableRpm(double distance) {
        if (Constants.USE_SHOOTER_LUT) return lut.rpm(nearEdge(distance));
        return rpmTable().get(distance);
    }

    // ShooterLUT wants the distance to the near edge of the cell, we have the middle
    private static double nearEdge(double distance) {
        return distance - ShooterConfig.HIVE_CENTER_TO_NEAR_EDGE_IN - ShooterConfig.SHOOTER_EXIT_OFFSET_IN;
    }

    // spin up for a shot from this far away
    public void aimAt(double distance) {
        aimAt(distance, 0);
    }

    // trim = extra rpm on top of the table
    public void aimAt(double distance, double trim) {
        setRpm(getTableRpm(distance) + trim);

        if (Constants.USE_HOOD && hood != null) {
            LookupTable hoodTable = nectar ? nectarHood : pollenHood;
            hood.setPosition(hoodTable.get(distance));
        }
    }

    // not shooting, go to idle speed
    public void idle() {
        setRpm(Constants.IDLE_RPM);
    }

    // spin both motors at this wheel rpm. used by aimAt and the tuning opmode
    public void setRpm(double rpm) {
        targetRpm = rpm;
        double ticksPerSec = rpmToTicks(rpm);
        if (motor1 != null) motor1.setVelocity(ticksPerSec);
        if (motor2 != null) motor2.setVelocity(ticksPerSec);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    // each motor by itself, to spot one thats not doing its job
    public double getMotor1Rpm() {
        return motor1 == null ? 0 : ticksToRpm(Math.abs(motor1.getVelocity()));
    }

    public double getMotor2Rpm() {
        return motor2 == null ? 0 : ticksToRpm(Math.abs(motor2.getVelocity()));
    }

    // how fast the wheel is actually going, average of both motors
    public double getActualRpm() {
        if (!isConnected()) return 0;
        double avg = (Math.abs(motor1.getVelocity()) + Math.abs(motor2.getVelocity())) / 2.0;
        return ticksToRpm(avg);
    }

    // call this every loop so the ready check can count
    public void update() {
        boolean close = targetRpm > 0
                && Math.abs(getActualRpm() - targetRpm) <= Constants.SHOOTER_READY_RPM;
        readyLoops = close ? readyLoops + 1 : 0;
    }

    // true once the wheel has been at speed for a few loops in a row
    public boolean isReady() {
        return readyLoops >= Constants.SHOOTER_READY_LOOPS;
    }

    public void stop() {
        setRpm(0);
    }

    // wheel rpm -> motor ticks per second
    private double rpmToTicks(double rpm) {
        return rpm * Constants.FLYWHEEL_GEAR_RATIO * Constants.SHOOTER_TICKS_PER_REV / 60.0;
    }

    // motor ticks per second -> wheel rpm
    private double ticksToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / Constants.SHOOTER_TICKS_PER_REV / Constants.FLYWHEEL_GEAR_RATIO;
    }
}

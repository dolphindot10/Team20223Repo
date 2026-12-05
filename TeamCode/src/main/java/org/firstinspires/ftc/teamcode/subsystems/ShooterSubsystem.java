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
// distance everywhere in here = flat inches from the shooter exit to the NEAR EDGE of the cell
// (AimingHelper.getShotDistance). shooter numbers live in ShooterConfig
public class ShooterSubsystem {

    private DcMotorEx motor1;
    private DcMotorEx motor2;
    private Servo mover1;
    private Servo mover2;
    private Servo hood; // null if not in the config

    // pollen rpm, picked by ShooterConfig.LUT_MODE (fixed 70 deg hood unless LEGACY)
    private ShooterLUT pollenLut;

    // one set of tables per ball size
    private LookupTable nectarRpm;
    private LookupTable pollenHood;
    private LookupTable nectarHood;

    private boolean nectar = false; // false = pollen
    private double targetRpm = 0;
    private int readyLoops = 0;
    private double hoodPos = Double.NaN;

    public void init(HardwareMap hwMap) {
        // tryGet = null instead of crashing if its not in the config
        motor1 = hwMap.tryGet(DcMotorEx.class, Constants.SHOOTER_MOTOR_1_NAME);
        motor2 = hwMap.tryGet(DcMotorEx.class, Constants.SHOOTER_MOTOR_2_NAME);
        mover1 = hwMap.tryGet(Servo.class, Constants.MOVER_SERVO_1_NAME);
        mover2 = hwMap.tryGet(Servo.class, Constants.MOVER_SERVO_2_NAME);
        if (mover2 != null && Constants.MOVER_SERVO_2_REVERSED) mover2.setDirection(Servo.Direction.REVERSE);
        hood = hwMap.tryGet(Servo.class, Constants.HOOD_SERVO_NAME);

        // the motors face each other on the shaft, so one is reversed (ShooterConfig, has how to check)
        // both get the SAME velocity. two motors add torque, not speed
        if (motor1 != null) motor1.setDirection(ShooterConfig.MOTOR_1_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        if (motor2 != null) motor2.setDirection(ShooterConfig.MOTOR_2_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // velocity mode needs the encoder plugged in on BOTH motors
        PIDFCoefficients pidf = new PIDFCoefficients(
                ShooterConfig.P, ShooterConfig.I, ShooterConfig.D, ShooterConfig.F);
        for (DcMotorEx m : new DcMotorEx[]{motor1, motor2}) {
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast, dont brake a heavy wheel
        }

        setHoodPosition(fixedHood() ? ShooterConfig.HOOD_70_DEG_POS : Constants.HOOD_DOWN_POS);

        // crashes right here if a table is set up wrong, not mid match
        pollenLut = ShooterLUT.fromConfig();
        nectarRpm = new LookupTable(Constants.NECTAR_DISTANCES, Constants.NECTAR_RPM);
        pollenHood = new LookupTable(Constants.POLLEN_DISTANCES, Constants.POLLEN_HOOD);
        nectarHood = new LookupTable(Constants.NECTAR_DISTANCES, Constants.NECTAR_HOOD);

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
        hoodPos = position;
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

    // false = LEGACY mode, the hood follows the old hood tables
    private boolean fixedHood() {
        return ShooterConfig.LUT_MODE != ShooterConfig.LutMode.LEGACY_POLLEN_TABLE;
    }

    public ShooterConfig.LutMode getLutMode() {
        return pollenLut.getMode();
    }

    // true if this distance is inside the table. outside it we dont shoot
    public boolean inRange(double distance) {
        // POLLEN ONLY: return pollenLut.inRange(distance);
        return nectar ? nectarRpm.inRange(distance) : pollenLut.inRange(distance);
    }

    // what the table says for this distance (doesnt spin anything)
    public double getTableRpm(double distance) {
        // POLLEN ONLY: return pollenLut.rpm(distance);
        return nectar ? nectarRpm.get(distance) : pollenLut.rpm(distance);
    }

    // spin up for a shot from this far away
    public void aimAt(double distance) {
        aimAt(distance, 0);
    }

    // trim = extra rpm on top of the table
    public void aimAt(double distance, double trim) {
        setRpm(getTableRpm(distance) + trim);

        if (fixedHood()) {
            setHoodPosition(ShooterConfig.HOOD_70_DEG_POS);
        } else {
            LookupTable hoodTable = nectar ? nectarHood : pollenHood;
            setHoodPosition(hoodTable.get(distance));
        }
    }

    // not shooting, go to idle speed
    public void idle() {
        setRpm(Constants.IDLE_RPM);
    }

    // spin both motors at this wheel rpm. used by aimAt and the tuning opmode
    public void setRpm(double rpm) {
        targetRpm = rpm;
        double ticksPerSec = ShooterLUT.rpmToTicksPerSec(rpm);
        if (motor1 != null) motor1.setVelocity(ticksPerSec);
        if (motor2 != null) motor2.setVelocity(ticksPerSec);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    // each motor by itself, to spot one thats not doing its job
    public double getMotor1Rpm() {
        return motor1 == null ? 0 : ShooterLUT.ticksPerSecToRpm(Math.abs(motor1.getVelocity()));
    }

    public double getMotor2Rpm() {
        return motor2 == null ? 0 : ShooterLUT.ticksPerSecToRpm(Math.abs(motor2.getVelocity()));
    }

    // how fast the wheel is actually going, average of both encoders (both are plugged in)
    // NOT the sum: they're on one shaft, so they spin the same speed
    public double getActualRpm() {
        if (!isConnected()) return 0;
        return (getMotor1Rpm() + getMotor2Rpm()) / 2.0;
    }

    // call this every loop so the ready check can count
    public void update() {
        boolean close = ShooterLUT.withinTolerance(getActualRpm(), targetRpm, ShooterConfig.READY_TOLERANCE_PCT);
        readyLoops = close ? readyLoops + 1 : 0;
    }

    // true once the wheel has been within READY_TOLERANCE_PCT of the target for READY_LOOPS loops in a row
    public boolean isReadyToFire() {
        return readyLoops >= ShooterConfig.READY_LOOPS;
    }

    // old name, same check
    public boolean isReady() {
        return isReadyToFire();
    }

    // where the hood was told to go (it only moves if USE_HOOD is on)
    public double getHoodPosition() {
        return hoodPos;
    }

    public void stop() {
        setRpm(0);
    }
}

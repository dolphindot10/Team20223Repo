package org.firstinspires.ftc.teamcode.utils;

// STAGE 1 THEORETICAL - recalibrate
// every number in here came from the shooter simulator (tools/ftc_shooter_sim, README 7b)
// or is a placeholder. none of it has been checked on the real robot yet.
// run the field test plan in README 7b with TeleOp_ShooterTuning, then fix these.
//
// not final on purpose, so a tuning opmode or FTC Dashboard can change them later
public class ShooterConfig {

    //WHICH RPM TABLE

    public enum LutMode {
        // the old Constants.POLLEN_RPM table (placeholder numbers, keyed on distance to the cell CENTRE)
        LEGACY_POLLEN_TABLE,
        // the simulator curve below, fixed 70 deg hood
        FORMULA_70,
        // MEASURED_DISTANCES / MEASURED_RPM below. swap in field numbers as you get them
        MEASURED_TABLE
    }

    public static LutMode LUT_MODE = LutMode.FORMULA_70;

    //FIXED HOOD (70 deg)

    // the hood stays at one angle, only the RPM changes with distance
    public static double FIXED_LAUNCH_ANGLE_DEG = 70;

    // PLACEHOLDER. servo position that gives a 70 deg launch. 0.5 = where the hood sits now,
    // so turning on USE_HOOD doesnt make it jump. the sim's 0.9091 is from a made up servo map, dont use it.
    // find the real one on the field (README 7b step 1) with TeleOp_ShooterTuning
    public static double HOOD_70_DEG_POS = 0.5;

    //FORMULA_70: rpm = A*d*d + B*d + C   (d = inches to the NEAR EDGE of the cell opening)

    public static double FORMULA_A = -0.00641719;
    public static double FORMULA_B = 14.2543;
    public static double FORMULA_C = 1504.02;

    // the fit was only checked between these. closer or farther gets clamped, never extrapolated
    public static double FORMULA_MIN_IN = 24;
    public static double FORMULA_MAX_IN = 90;

    //MEASURED_TABLE (distance to near edge, inches -> wheel RPM)

    // seeded from sample_lut_fixed_70deg.csv "Target RPM" column (THEORETICAL, not measured yet)
    // replace a row with the middle of the real pass band once you measure it
    // distances have to go smallest to biggest
    public static double[] MEASURED_DISTANCES = {24, 30, 36, 42, 48, 54, 60, 66, 72, 78, 84, 90};
    public static double[] MEASURED_RPM = {1855, 1920, 2000, 2085, 2170, 2260, 2340, 2420, 2500, 2580, 2655, 2730};

    //WHERE THE DISTANCE IS MEASURED

    // the tables want flat distance from the shooter exit to the NEAR EDGE of the cell opening,
    // not the middle. the *_CELL_X/Y spots in Constants are the middle, so we take this off.
    // 7 = half of the 14 in side. ASSUMES we shoot along the 14 in side of the cell.
    // check on the real field which way the opening faces us
    public static double HIVE_CENTER_TO_NEAR_EDGE_IN = 7;

    // how far the ball leaves in front of the turret axis, along the shot (the turret points at the cell)
    // 0 = leaves right at the turret axis. measure it from the CAD
    public static double SHOOTER_EXIT_OFFSET_IN = 0;

    //FLYWHEEL MOTORS (two goBILDA 5203 bare motors on one shaft, 1:1)

    // both FORWARD is what the robot ran with before, and what works (reversing the right one
    // made them fight and the wheel stopped). to check after any change: run TeleOp_ShooterOneMotorTest on each motor alone at low power
    // (~500 rpm, triangle switches motor). both have to spin the wheel the shooting way (ball goes OUT).
    // if one goes backwards, flip it here. if BOTH go backwards, flip both.
    // that test always runs the left motor FORWARD, so if you set MOTOR_1_REVERSED true, check left by eye
    public static boolean MOTOR_1_REVERSED = false; // left_turret_motor
    public static boolean MOTOR_2_REVERSED = false; // right_turret_motor

    // goBILDA 5203 bare motor (1:1): 28 encoder counts per motor turn (7 pulses x 4)
    public static double TICKS_PER_REV = 28;

    // motor turns per wheel turn. 1.0 = direct drive. adding a second motor adds torque, NOT rpm
    public static double GEAR_RATIO = 1.0;

    // velocity PIDF, the same on both motors. these were tuned on the robot.
    // retune (F first, then P) if the flywheel, its weight, or how it acts on a low battery changes
    // F = 32767 / max ticks per sec (~2800)
    public static double P = 1.2;
    public static double I = 0;
    public static double D = 0;
    public static double F = 11.7;

    //READY TO FIRE

    // ready = actual RPM within this % of the target. the sim allows only ~2-3% total error
    public static double READY_TOLERANCE_PCT = 1.5;

    // ...for this many loops in a row, so one lucky reading doesnt fire
    public static int READY_LOOPS = 3;

    // auto gives up on a shot if the wheel isnt ready by then
    public static double AUTO_READY_TIMEOUT_SEC = 1.5;

    //TUNING OPMODE STEPS

    public static double TUNING_RPM_STEP = 25;
    public static double TUNING_HOOD_STEP = 0.005;
}

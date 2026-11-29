package org.firstinspires.ftc.teamcode.utils;

// numbers we might need to change go here
public class Constants {

    //CONFIG NAMES (match the driver hub exactly)

    // control hub
    public static final String BACK_RIGHT_MOTOR_NAME = "back_right_motor";
    public static final String INTAKE_MOTOR_NAME = "intake_motor";

    // expansion hub
    public static final String FRONT_LEFT_MOTOR_NAME = "front_left_motor";
    public static final String FRONT_RIGHT_MOTOR_NAME = "front_right_motor";
    public static final String BACK_LEFT_MOTOR_NAME = "back_left_motor";
    public static final String TRANSFER_MOTOR_NAME = "transfer_motor";
    public static final String SPINDEXER_SERVO_1_NAME = "spindex_1_servo";
    public static final String SPINDEXER_SERVO_2_NAME = "spindex_2_servo";

    // not in the config yet, the code skips these until they are
    public static final String TRANSFER_SERVO_1_NAME = "transferServo1";
    public static final String TRANSFER_SERVO_2_NAME = "transferServo2";

    //MOTOR DIRECTIONS (flip one if it spins the wrong way)

    public static final boolean FRONT_LEFT_REVERSED = true;
    public static final boolean BACK_LEFT_REVERSED = true;
    public static final boolean FRONT_RIGHT_REVERSED = false;
    public static final boolean BACK_RIGHT_REVERSED = false;
    public static final boolean INTAKE_REVERSED = false;
    public static final boolean TRANSFER_REVERSED = false;

    //TELEOP

    // sticks smaller than this count as 0
    public static final double STICK_DEADBAND = 0.05;

    // drive speed while holding the slow button
    public static final double SLOW_DRIVE_SPEED = 0.35;

    // how far the turret goes at full stick in manual
    public static final double TURRET_MANUAL_DEG = 90;

    // where teleop thinks it starts if no auto ran first (x, y, heading degrees)
    public static final double[] TELEOP_START = {72, 24, 0};

    // flywheel speed when its on but we're not auto aiming
    public static final double BASE_SHOOTER_RPM = 2000;

    //SPINDEXER (continuous rotation servos, so everything is timed)

    public static final int SPINDEXER_SLOTS = 4;

    // find the real one in TeleOp_SpindexerTest
    public static final double SPINDEXER_POWER = 0.5;

    // seconds to move one slot at that power. time it in TeleOp_Calibration
    public static final double SPINDEXER_SEC_PER_SLOT = 0.4;

    // how many slots from the intake spot to the transfer spot
    public static final double SPINDEXER_TRANSFER_OFFSET_SLOTS = 2;

    // wait after stopping before we trust it
    public static final double SPINDEXER_SETTLE_SEC = 0.15;

    // if the servos fight on the gear (hum, dont move), flip ONE of these
    // if it turns the wrong way, flip BOTH
    public static final boolean SPINDEXER_SERVO_1_REVERSED = false;
    public static final boolean SPINDEXER_SERVO_2_REVERSED = false;

    //VISION (Limelight)

    // pipeline 6 is the apriltag one
    public static final int VISION_PIPELINE = 6;

    // how fast it turns to face the tag. too high and it shakes
    // if it turns the wrong way make this negative
    public static final double AIM_KP = 0.02;

    // stop turning when its this close (degrees)
    public static final double AIM_DEADBAND_DEG = 1.0;

    // fastest it can turn while aiming
    public static final double AIM_MAX_POWER = 0.5;

    // give up aiming after this many seconds
    public static final double AIM_TIMEOUT_SEC = 2.0;

    //AIMING (pedro coordinates, inches)

    // middle of each cell opening when that cell is up
    // (0,0) = audience corner on the red side. worked out from the manual, measure on the real field
    public static final double RED_FAR_CELL_X = 59.25;
    public static final double RED_FAR_CELL_Y = 88.6;
    public static final double RED_AUDIENCE_CELL_X = 59.25;
    public static final double RED_AUDIENCE_CELL_Y = 55.4;
    public static final double BLUE_FAR_CELL_X = 84.75;
    public static final double BLUE_FAR_CELL_Y = 88.6;
    public static final double BLUE_AUDIENCE_CELL_X = 84.75;
    public static final double BLUE_AUDIENCE_CELL_Y = 55.4;

    // which cell is up when the match starts (manual 10.3.1)
    // the cell pointing at a flower starts down. double check on the field
    public static final boolean RED_FAR_CELL_STARTS_UP = false;
    public static final boolean BLUE_FAR_CELL_STARTS_UP = true;

    // where the turret spins compared to the middle of the robot
    // 0 = right in the middle. ashwin measures this from the CAD
    public static final double TURRET_FORWARD_IN = 0;
    public static final double TURRET_LEFT_IN = 0;

    // where you put the robot before INIT in the test opmodes (pedro coordinates)
    // pedro only knows where it is if this matches real life
    public static final double TEST_START_X = 72;
    public static final double TEST_START_Y = 72;
    public static final double TEST_START_HEADING_DEG = 0;

    //SHOOTER

    // 1 = left, 2 = right. both on the control hub
    public static final String SHOOTER_MOTOR_1_NAME = "left_turret_motor";
    public static final String SHOOTER_MOTOR_2_NAME = "right_turret_motor";

    // not in the config yet
    public static final String MOVER_SERVO_NAME = "flywheelShiftServo";
    public static final String HOOD_SERVO_NAME = "hoodServo";

    // both false matches what the rpm test was left at
    // if the motors fight each other, set ONE of these true
    public static final boolean SHOOTER_MOTOR_1_REVERSED = false;
    public static final boolean SHOOTER_MOTOR_2_REVERSED = false;

    // hood spots for dpad up / down
    public static final double HOOD_UP_POS = 0.75;
    public static final double HOOD_DOWN_POS = 0.25;

    // goBILDA 5000 series, 28 ticks per motor turn
    public static final double SHOOTER_TICKS_PER_REV = 28;

    // motor turns per wheel turn. 1.0 = direct drive. ask ashwin
    public static final double FLYWHEEL_GEAR_RATIO = 1.0;

    // velocity PIDF. tune F first, then P, BEFORE filling the tables
    // F = 32767 / max ticks per sec (~2800)
    public static final double SHOOTER_P = 1.2;
    public static final double SHOOTER_I = 0;
    public static final double SHOOTER_D = 0;
    public static final double SHOOTER_F = 11.7;

    // ready = this close to the target for this many loops in a row
    public static final double SHOOTER_READY_RPM = 50;
    public static final int SHOOTER_READY_LOOPS = 3;

    // speed when we're not aiming. 0 = off
    public static final double IDLE_RPM = 0;

    // mover servo spots for each ball size. find by nudging in the tuning opmode
    // guessed from the old X/Y buttons, swap if backwards
    public static final double MOVER_POLLEN_POS = 0.1;
    public static final double MOVER_NECTAR_POS = 0.9;
    // POLLEN ONLY: mover just stays at MOVER_POLLEN_POS, NECTAR_POS can go

    // hood is moved by hand right now, so this stays off
    public static final boolean USE_HOOD = false;

    // the tables only work for the hood spot they were tuned at
    // if someone moves the hood, retune
    public static final String HOOD_SETTING_NOTE = "not tuned yet";

    // shooting tables. distance (inches) -> wheel RPM
    // placeholder numbers, fill these in with TeleOp_ShooterTuning
    // distances have to go smallest to biggest. keep RPM under ~5000
    public static final double[] POLLEN_DISTANCES = {36, 48, 60, 72, 96, 120};
    public static final double[] POLLEN_RPM = {2600, 2800, 3000, 3250, 3700, 4150};

    // POLLEN ONLY: delete the two nectar lines and NECTAR_HOOD
    public static final double[] NECTAR_DISTANCES = {36, 48, 60, 72, 96, 120};
    public static final double[] NECTAR_RPM = {2600, 2800, 3000, 3250, 3700, 4150};

    // hood tables, only used if USE_HOOD is on. same distances as above
    public static final double[] POLLEN_HOOD = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
    public static final double[] NECTAR_HOOD = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5};

    //TURRET

    // placeholder config name
    public static final String TURRET_SERVO_NAME = "turretServo";

    // 5 turn servo wants the full 500-2500 pulse to use all 5 turns
    // double check on the goBILDA page for 2000-0025-0502
    public static final double TURRET_PWM_MIN_US = 500;
    public static final double TURRET_PWM_MAX_US = 2500;

    // servo spot where the turret points straight forward. find it in TeleOp_TurretTest
    public static final double TURRET_CENTER_POS = 0.5;

    // how much servo position moves the turret 1 degree
    // 5 turn servo = 1800 degrees over 0-1, gear 176/64 = 2.75
    // so 2.75 / 1800. check it in TeleOp_TurretTest
    public static final double TURRET_POS_PER_DEG = 2.75 / 1800.0;

    // furthest the turret can go each way (degrees) so wires dont wrap
    public static final double TURRET_MIN_DEG = -180;
    public static final double TURRET_MAX_DEG = 180;

    // servo cant tell us where it is, so we wait after moving
    // wait = min + this much per degree moved. guesses, time it for real
    public static final double TURRET_SETTLE_MS_PER_DEG = 5;
    public static final double TURRET_SETTLE_MIN_MS = 100;

    // moves smaller than this dont restart the wait (tracking makes tiny moves)
    public static final double TURRET_SETTLE_IGNORE_DEG = 2;

    //AUTO TC3 (red spots, blue is the same turned around the middle of the field)

    // red side robot. (x, y, heading degrees) in pedro inches
    // start = back touching the far wall, facing the audience
    public static final double[] TC3_START = {62.5, 135, 270};
    public static final double[] TC3_SHOOT = {59, 126, 270};
    public static final double[] TC3_GARDEN_IN = {36, 11, 180};
    public static final double[] TC3_GARDEN_OUT = {12, 11, 180};
    public static final double[] TC3_PARK = {12, 108, 180};

    // control points that bend the garden paths around the hive (left lane)
    public static final double[] TC3_TO_GARDEN_C1 = {12, 118};
    public static final double[] TC3_TO_GARDEN_C2 = {16, 28};
    public static final double[] TC3_FROM_GARDEN_C1 = {24, 26};
    public static final double[] TC3_FROM_GARDEN_C2 = {12, 118};

    // how long we wait at the shoot spot for the partner to tip the hive
    public static final double TC3_TIP_WAIT_SEC = 5.0;

    // give up shooting after this long. 4 balls, one slot at a time
    public static final double TC3_FEED_SEC = 8.0;

    // shoot anyway if the shooter isnt ready after this long
    public static final double TC3_READY_TIMEOUT_SEC = 1.5;

    // past this match time after the first shots, skip the garden and park
    public static final double TC3_SKIP_GARDEN_AFTER_SEC = 14.0;

    // intake power while sweeping the garden
    public static final double TC3_INTAKE_POWER = 1.0;
}

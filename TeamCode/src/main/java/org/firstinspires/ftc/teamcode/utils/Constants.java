package org.firstinspires.ftc.teamcode.utils;

// numbers we might need to change go here
public class Constants {

    //WHICH END IS FRONT (limelight end, the shooter faces it)

    // true if pushing the stick forward moves the other end first
    // or if square in TeleOp_DrivetrainTest spins the back right wheel
    public static final boolean DRIVE_FRONT_FLIPPED = false;

    // true if pushing the robot front first makes x go DOWN after pressing options
    public static final boolean PINPOINT_FRONT_FLIPPED = false;

    //CONFIG NAMES (match the driver hub exactly)
    //
    // the code only uses these NAMES, not the port numbers. set up the robot config on the
    // driver hub like this, with these names and device types:
    //
    // CONTROL HUB
    //   motor 0   left_turret_motor    goBILDA 5202/3/4 motor   left shooter
    //   motor 1   right_turret_motor   goBILDA 5202/3/4 motor   right shooter
    //   motor 2   back_right_motor     goBILDA 5202/3/4 motor
    //   motor 3   back_left_motor      goBILDA 5202/3/4 motor
    //   servo 0   transferServo        Servo
    //   servo 1   hoodServo            Servo
    //   servo 2   moverServo1          Servo                    shooter adjuster LEFT (pollen/nectar)
    //   servo 3   moverServo2          Servo                    shooter adjuster RIGHT
    //   I2C 2     pinpoint             goBILDA Pinpoint
    //
    // EXPANSION HUB
    //   motor 0   transfer_motor       goBILDA 5202/3/4 motor
    //   motor 1   front_left_motor     goBILDA 5202/3/4 motor
    //   motor 2   intake_motor         goBILDA 5202/3/4 motor
    //   motor 3   front_right_motor    goBILDA 5202/3/4 motor
    //   servo 3   turretServo          Servo
    //   servo 4   spindex_1_servo      Continuous Rotation Servo  (axon in continuous mode)
    //   servo 5   spindex_2_servo      Continuous Rotation Servo
    //   analog 0  spindexAnalog0       Analog Input             axon position wire
    //   analog 2  spindexAnalog2       Analog Input             axon position wire
    //   I2C 3     transferColor        its real sensor type     next to the transfer. needs color AND distance
    //                                                            (e.g. REV Color Sensor V3)

    // drive. the flipped names are only for DRIVE_FRONT_FLIPPED, the ports dont change
    public static final String BACK_RIGHT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "front_left_motor" : "back_right_motor";   // control hub motor 2
    public static final String BACK_LEFT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "front_right_motor" : "back_left_motor";    // control hub motor 3
    public static final String FRONT_LEFT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "back_right_motor" : "front_left_motor";   // expansion hub motor 1
    public static final String FRONT_RIGHT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "back_left_motor" : "front_right_motor";  // expansion hub motor 3

    // expansion hub motors 0 and 2
    public static final String TRANSFER_MOTOR_NAME = "transfer_motor";
    public static final String INTAKE_MOTOR_NAME = "intake_motor";

    // expansion hub servos 4 and 5
    public static final String SPINDEXER_SERVO_1_NAME = "spindex_1_servo";
    public static final String SPINDEXER_SERVO_2_NAME = "spindex_2_servo";

    // control hub servo 0. slides the transfer wheels to fit the ball
    public static final String TRANSFER_SERVO_NAME = "transferServo";

    // expansion hub analog 0 and 2, the axon position wires.
    // we dont know which wire goes with which servo, and it doesnt matter:
    // both servos turn the same gear, so the code reads analog 0 (or 2 if 0 is missing)
    public static final String SPINDEXER_ANALOG_0_NAME = "spindexAnalog0";
    public static final String SPINDEXER_ANALOG_2_NAME = "spindexAnalog2";

    // expansion hub I2C 3, by the transfer
    public static final String TRANSFER_COLOR_NAME = "transferColor";

    //TRANSFER

    // transfer servo: open = spindexer can turn, closed = squeezes the pollen to send it up
    // found with TeleOp_ServoTest on the robot (open 180 deg, closed 300 deg)
    public static final double TRANSFER_OPEN_POS = 0.600;
    public static final double TRANSFER_CLOSED_POS = 1.000;

    // POLLEN ONLY: the mover and hood servos just hold 0.5 (USE_MOVER and USE_HOOD in SHOOTER)
    // put each gear on with its servo AT 0.5, then set that one true. true too early = it jumps

    // color sensor, only shown on the driver station. closer than this = theres a ball
    public static final double BALL_CLOSE_CM = 5;
    // hue ranges, check the numbers on the driver station with real balls
    public static final double YELLOW_HUE_MIN = 45;
    public static final double YELLOW_HUE_MAX = 130;
    public static final double BLUE_HUE_MIN = 180;
    public static final double BLUE_HUE_MAX = 300;

    // full power. teleop, autos and the shooter tests all use this
    public static final double TRANSFER_POWER = 1.0;


    //MOTOR DIRECTIONS (flip one if it spins the wrong way)

    // teleop and auto both use these. check with TeleOp_DrivetrainTest
    // second value is for DRIVE_FRONT_FLIPPED, dont change it by itself
    public static final boolean FRONT_LEFT_REVERSED = DRIVE_FRONT_FLIPPED ? !true : false;
    public static final boolean BACK_LEFT_REVERSED = DRIVE_FRONT_FLIPPED ? !true : true;
    public static final boolean FRONT_RIGHT_REVERSED = DRIVE_FRONT_FLIPPED ? !true : true;
    public static final boolean BACK_RIGHT_REVERSED = DRIVE_FRONT_FLIPPED ? !false : true;
    public static final boolean INTAKE_REVERSED = false;
    public static final boolean TRANSFER_REVERSED = true; // was spinning downwards on the robot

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
    public static final double BASE_SHOOTER_RPM = 2700;

    //SPINDEXER (2 axons in continuous mode on one gear)

    public static final int SPINDEXER_SLOTS = 4;

    // spin by hand power. its geared up so keep it low
    public static final double SPINDEXER_POWER = 0.25;

    // only used if the axon wire doesnt work. seconds per slot at that power, a guess
    public static final double SPINDEXER_SEC_PER_SLOT = 0.3;

    // spindexer turns per servo turn. 60 tooth on the servos, 24 on the spindexer (CAD)
    public static final double SPINDEXER_GEAR_RATIO = 2.5;

    // true if the position number goes DOWN when spinning right in TeleOp_SpindexerTest
    public static final boolean SPINDEXER_ANALOG_REVERSED = false;

    // moving to a slot with the axon wire. degrees are servo degrees, 36 = one slot
    public static final double SPINDEXER_KP = 0.006;
    public static final double SPINDEXER_MIN_POWER = 0.06;
    public static final double SPINDEXER_MAX_POWER = 0.25;
    public static final double SPINDEXER_TOLERANCE_DEG = 2.5;
    public static final double SPINDEXER_MOVE_TIMEOUT_SEC = 1.5;

    // servo angle when a slot lines up with the transfer. NaN = not found yet
    // line one up by hand in TeleOp_SpindexerTest and copy the "Servo angle" number here
    public static final double SPINDEXER_ALIGN_DEG = Double.NaN;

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

    // where the turret spins compared to the middle of the robot (from the CAD)
    public static final double TURRET_FORWARD_IN = -0.3;
    public static final double TURRET_LEFT_IN = 1.9;

    //TURN TO HIVE (whole robot turns, turret stays straight)

    // 0 = shoots out the front (intake side). 180 if it shoots out the back
    public static final double SHOOTER_FACING_DEG = 0;

    // lined up when its this close (degrees)
    public static final double HIVE_AIM_DEG = 3;

    // can shoot when its this close (degrees)
    public static final double HIVE_READY_DEG = 5;

    // weakest turn that still moves the robot. raise it if it stops early
    public static final double HIVE_TURN_MIN_POWER = 0.15;

    // where you put the robot before INIT in the test opmodes (pedro coordinates)
    // pedro only knows where it is if this matches real life
    public static final double TEST_START_X = 72;
    public static final double TEST_START_Y = 72;
    public static final double TEST_START_HEADING_DEG = 0;

    //SHOOTER

    // 1 = left (control hub motor 0), 2 = right (control hub motor 1)
    public static final String SHOOTER_MOTOR_1_NAME = "left_turret_motor";
    public static final String SHOOTER_MOTOR_2_NAME = "right_turret_motor";

    // shooter adjusters, switch between POLLEN and NECTAR. they face each other so one is flipped
    // 1 = LEFT (control hub servo 2), 2 = RIGHT (control hub servo 3)
    public static final String MOVER_SERVO_1_NAME = "moverServo1";
    public static final String MOVER_SERVO_2_NAME = "moverServo2";
    public static final boolean MOVER_SERVO_2_REVERSED = true;

    // control hub servo 1
    public static final String HOOD_SERVO_NAME = "hoodServo";

    // motor directions, encoder ticks, gear ratio, velocity PIDF, ready check
    // and the fixed 70 deg hood RPM table are in ShooterConfig

    // hood spots for dpad up / down
    public static final double HOOD_UP_POS = 0.75;
    public static final double HOOD_DOWN_POS = 0.5;

    // speed when we're not aiming. 0 = off
    public static final double IDLE_RPM = 0;

    // mover servo spots for each ball size. find by nudging in the tuning opmode
    public static final double MOVER_POLLEN_POS = 0.5;
    public static final double MOVER_NECTAR_POS = 0.5; // same on purpose, pollen only
    // POLLEN ONLY: mover just stays at MOVER_POLLEN_POS, NECTAR_POS can go

    // only true once the gears are on with the servos AT 0.5
    public static final boolean USE_HOOD = false;
    public static final boolean USE_MOVER = false;

    // the tables only work for the hood spot they were tuned at
    // if someone moves the hood, retune
    public static final String HOOD_SETTING_NOTE = "not tuned yet";

    // shooting tables. distance (inches, to the cell MIDDLE) -> wheel RPM
    // only used when ShooterConfig.LUT_MODE = LEGACY_POLLEN_TABLE. kept to compare against the 70 deg curve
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

    // expansion hub servo 3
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

    //SHOOTING SPOT (red audience side, blue and far are mirrored)

    // where we always shoot from. 43 in from the cell, spot E on the test map
    public static final double[] SHOOT_SPOT = {60, 12};

    // robot center with its back touching the wall behind the spot. 9 = half of 18 in, measure it
    public static final double[] SHOOT_START = {60, 9};

    // 0 = use the lookup table. put a number here to always shoot this rpm from the spot
    public static final double SPOT_RPM = 0;

    // driving to the spot
    public static final double SPOT_KP = 0.04;
    public static final double SPOT_MIN_POWER = 0.15;
    public static final double SPOT_MAX_POWER = 0.5;
    public static final double SPOT_ARRIVE_IN = 1.5;
    public static final double SPOT_TIMEOUT_SEC = 5.0;
    // stop if we get this much farther from the spot
    public static final double SPOT_WRONG_WAY_IN = 10;
    // auto wont shoot if its further off the spot than this
    public static final double SPOT_CLOSE_ENOUGH_IN = 4;

    // auto only drives 3 in, so give up fast if something is wrong
    public static final double SHOOT_AUTO_DRIVE_SEC = 2.0;
    // it starts facing the hive, so this far off means its spinning
    public static final double SHOOT_AUTO_SPUN_DEG = 45;

    // auto stops shooting here
    public static final double SHOOT_AUTO_END_SEC = 29;

    // robot center stays out of this box (hive frame plus robot)
    public static final double HIVE_KEEP_OUT_MIN_X = 32.6;
    public static final double HIVE_KEEP_OUT_MAX_X = 111.4;
    public static final double HIVE_KEEP_OUT_MIN_Y = 37.2;
    public static final double HIVE_KEEP_OUT_MAX_Y = 106.8;

    //AUTO TC3 (red spots, blue is the same turned around the middle of the field)

    // red side robot. (x, y, heading degrees) in pedro inches
    // start = back touching the far wall, facing the audience
    public static final double[] TC3_START = {62.5, 135, 270};
    public static final double[] TC3_SHOOT = {57.3, 126, 270};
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

    // dont shoot if the robot is turned further off than this (degrees)
    public static final double TC3_AIM_DEG = 8;

    // past this match time after the first shots, skip the garden and park
    public static final double TC3_SKIP_GARDEN_AFTER_SEC = 14.0;

    // intake power while sweeping the garden
    public static final double TC3_INTAKE_POWER = 1.0;
}

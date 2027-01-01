package org.firstinspires.ftc.teamcode.utils;

// you only need to read down to where it says OLDER STUFF
// public static final = every file can use it, and it never changes while the robot runs
// numbers we might need to change go here
public class Constants {

    //======== NEW ROBOT. everything to change at a competition is in here ========

    //SERVO NUMBERS (find them with GateServoTest, NaN = that servo wont move)

    // gate 1 = pollen, gate 2 = nectar
    // NaN = not a number, means we didnt find it yet
    // when you find the number, type it over Double.NaN. example: = 0.412;
    public static final double GATE_1_CLOSED = Double.NaN;
    public static final double GATE_1_OPEN = Double.NaN;
    public static final double GATE_2_CLOSED = Double.NaN;
    public static final double GATE_2_OPEN = Double.NaN;

    // number when the turret points straight ahead, and when it points 90 degrees LEFT
    public static final double POLLEN_TURRET_STRAIGHT = Double.NaN;
    public static final double POLLEN_TURRET_LEFT_90 = Double.NaN;
    public static final double NECTAR_TURRET_STRAIGHT = Double.NaN;
    public static final double NECTAR_TURRET_LEFT_90 = Double.NaN;

    // flower ramp, one servo on each side. unplug the other one while you find these
    // up = folded so the robot fits in 18 inches, down = just off the floor
    public static final double RAMP_LEFT_UP = Double.NaN;
    public static final double RAMP_LEFT_DOWN = Double.NaN;
    public static final double RAMP_RIGHT_UP = Double.NaN;
    public static final double RAMP_RIGHT_DOWN = Double.NaN;

    //SHOOTING

    // rpm for each distance (inches, middle of the turret to the hive spot below)
    // from the CAD physics, matched to the 12/14 shots. in between it figures out by itself
    // wont shoot closer than the first number or farther than the last
    // {} = a list. they line up: 35 in goes with 3185 rpm, 40 in goes with 3060
    public static final double[] POLLEN_TABLE_IN = {35, 40, 45, 50, 55, 60, 65};
    public static final double[] POLLEN_TABLE_RPM = {3185, 3060, 3035, 3060, 3100, 3160, 3225};
    public static final double[] NECTAR_TABLE_IN = {40, 45, 50, 55, 60, 65};
    public static final double[] NECTAR_TABLE_RPM = {3300, 3090, 3010, 2990, 3000, 3030};

    // fixes the whole table at once. find it with ShotTest
    // best rpm on the robot / rpm in the table. shots short = higher, shots long = lower
    // example: 1.03 makes every rpm in the pollen table 3 percent higher
    public static final double POLLEN_RPM_SCALE = 1.0;
    public static final double NECTAR_RPM_SCALE = 1.0;

    // 0 = right in front of the hive opening. farther to the side than this the ball cant get in
    public static final double POLLEN_MAX_SIDE_DEG = 65;
    public static final double NECTAR_MAX_SIDE_DEG = 55;

    // flywheel counts as ready this close to the target rpm, this many loops in a row
    // example: we want 3000, so 2925 to 3075 counts as ready
    public static final double FLYWHEEL_READY_RPM = 75;
    public static final int FLYWHEEL_READY_LOOPS = 3;
    // if its close but never quite ready, shoot anyway after this long
    public static final double SPEED_WAIT_SEC = 2.0;
    // close = at least this much of the target rpm
    public static final double SPEED_CLOSE = 0.85;
    // between balls the indexer waits for the flywheel, but not longer than this
    public static final double FEED_PAUSE_SEC = 0.5;
    // time for the gate to swing open before the indexer pushes
    public static final double GATE_OPEN_SEC = 0.25;
    // after this many seconds of shooting the ball count goes back to 0
    public static final double FIRE_CLEAR_SEC = 2.0;

    // player 2 dpad steps
    public static final double RPM_TRIM_STEP = 50;
    public static final double TURRET_NUDGE_DEG = 2;
    // hold create + dpad moves the hive spot this many inches
    public static final double HIVE_STEP_IN = 0.5;
    // player 1 hold L1 + dpad moves the robot's x y this many inches, keep holding the dpad to go faster
    public static final double ROBOT_STEP_IN = 1;
    public static final double ROBOT_STEP_WAIT_SEC = 0.4;
    public static final double ROBOT_STEP_REPEAT_SEC = 0.1;

    // no pinpoint = turrets straight, rpm for this distance, driver aims the robot
    public static final double NO_PINPOINT_DISTANCE_IN = 50;

    //POWERS (0 to 1)

    // 0 = off, 1 = full power
    public static final double INTAKE_POWER = 0.8;
    // the robot rolls forward this fast by itself while it intakes. 0 = off
    public static final double INTAKE_DRIVE_POWER = 0.2;
    // indexer while the intake runs, so balls move up to the gates. 0 = off
    public static final double INDEXER_INTAKE_POWER = 0.3;
    public static final double INDEXER_FIRE_POWER = 0.6;

    //BALL COUNTER (rev 2m distance sensor by the intake)

    // closer than this = theres a ball. find it with BallCounterTest
    public static final double BALL_NEAR_CM = 8;
    // has to get this much farther before the ball counts as gone
    public static final double BALL_GONE_EXTRA_CM = 2;
    // the rules say 4 at most
    public static final int MAX_BALLS = 4;
    // how long the controller shakes at 4, in milliseconds. 1000 = 1 second
    public static final int FULL_RUMBLE_MS = 1500;

    //FLOWER RAMP

    // seconds to swing all the way. bigger = slower
    public static final double RAMP_MOVE_SEC = 1.0;

    //TURRETS

    // how far each one can turn left or right. smaller if the wires pull
    public static final double TURRET_LIMIT_DEG = 135;
    // about how fast it turns, so the code knows how long to wait. a guess, lower = waits longer
    public static final double TURRET_DEG_PER_SEC = 200;

    // middle of each turret compared to the middle of the robot (inches). from the CAD
    // forward = toward the intake, minus = behind the middle
    public static final double POLLEN_TURRET_FORWARD_IN = -5.61;
    public static final double POLLEN_TURRET_LEFT_IN = 0;
    public static final double NECTAR_TURRET_FORWARD_IN = 1.26;
    public static final double NECTAR_TURRET_LEFT_IN = 0;

    //FIELD (inches, 0,0 = audience corner on the red side)

    // wall to wall
    public static final double FIELD_SIZE_IN = 141.5;
    // from the CAD with the ramp up, check with a tape
    public static final double ROBOT_LENGTH_IN = 17.2;
    public static final double ROBOT_WIDTH_IN = 17.3;

    // HIVE COORDS, change these (or live: controller 2 hold create + dpad). {x, y} on the floor under the middle of each opening
    // turrets aim here and the rpm distance is measured to here
    // first number is x (toward blue), second is y (toward the far wall)
    public static final double[] RED_AUDIENCE_HIVE = {58, 56.15};
    public static final double[] RED_FAR_HIVE = {58, 85.35};
    public static final double[] BLUE_AUDIENCE_HIVE = {83.5, 56.15};
    public static final double[] BLUE_FAR_HIVE = {83.5, 85.35};

    //AUTOS

    // {start}, {drive here first}, {park}. same points as the pedro visualizer
    // each {x, y} is one spot, and the outside {} is the list of 3 spots
    public static final double[][] RED_AUDIENCE_PATH = {{63, 9}, {22, 24}, {14, 108}};
    public static final double[][] RED_FAR_PATH = {{63, 132.5}, {63, 120}, {14, 108}};
    public static final double[][] BLUE_AUDIENCE_PATH = {{78.5, 9}, {78.5, 21.5}, {127.5, 33.5}};
    public static final double[][] BLUE_FAR_PATH = {{78.5, 132.5}, {119.5, 117.5}, {127.5, 33.5}};

    // seconds of feeding balls, and when to give up if its never ready
    public static final double AUTO_FIRE_SEC = 4.0;
    public static final double AUTO_SHOOT_MAX_SEC = 9.0;
    // goes to park at this time no matter what
    public static final double AUTO_PARK_BY_SEC = 21;
    // red far and blue audience: seconds to wait for the partner to tip the hive
    public static final int AUTO_TIP_WAIT_SEC = 8;

    // driving. max = top speed, min = slowest that still moves the robot
    // KP = how hard it pushes for each inch or degree its off. shakes = lower it
    public static final double AUTO_DRIVE_KP = 0.04;
    public static final double AUTO_DRIVE_MIN = 0.15;
    public static final double AUTO_DRIVE_MAX = 0.5;
    public static final double AUTO_TURN_KP = 0.015;
    public static final double AUTO_TURN_MAX = 0.3;
    // this close to the point counts as there
    public static final double AUTO_ARRIVE_IN = 1.5;
    // gives up on a point after this long
    public static final double AUTO_LEG_TIMEOUT_SEC = 6;
    // stops if it gets this much farther from the point, something is backwards
    public static final double AUTO_WRONG_WAY_IN = 10;
    // no pinpoint = just drive forward this long to get off the wall
    public static final double AUTO_BLIND_POWER = 0.3;
    public static final double AUTO_BLIND_SEC = 0.4;

    //FLYWHEELS

    // true if it spins backwards. not checked yet
    public static final boolean POLLEN_FLYWHEEL_REVERSED = false;
    public static final boolean NECTAR_FLYWHEEL_REVERSED = false;

    // 6000 rpm bare gobilda = 28 ticks per motor turn
    // tick = the smallest turn the motor can feel. it counts them to know its speed
    public static final double FLYWHEEL_TICKS_PER_REV = 28;
    // wheel turns per motor turn. 1.0 = same speed
    public static final double FLYWHEEL_RATIO = 1.0;

    // speed control. always reads low = raise F a little. slow to recover = raise P a little
    // F = the main push for a speed. P = extra push when the speed is off. I and D not used
    public static final double FLYWHEEL_P = 1.2;
    public static final double FLYWHEEL_I = 0;
    public static final double FLYWHEEL_D = 0;
    public static final double FLYWHEEL_F = 11.7;

    // ShotTest: the front edge of the hive opening is this much closer than the hive spot
    public static final double HIVE_EDGE_IN = 4.7;

    // FlywheelTest starts here and cant go past the max
    public static final double FLYWHEEL_START_RPM = 3000;
    public static final double FLYWHEEL_MAX_RPM = 6000;

    //NEW ROBOT CONFIG NAMES (match the driver hub exactly, drive and intake names are below)

    // if one letter is different the code cant find it
    public static final String POLLEN_FLYWHEEL_NAME = "pollen_flywheel";
    public static final String NECTAR_FLYWHEEL_NAME = "nectar_flywheel";
    public static final String POLLEN_TURRET_NAME = "pollen_turret_servo";
    public static final String NECTAR_TURRET_NAME = "nectar_turret_servo";
    public static final String GATE_1_SERVO_NAME = "gate_1_servo";
    public static final String GATE_2_SERVO_NAME = "gate_2_servo";
    public static final String RAMP_LEFT_SERVO_NAME = "ramp_left_servo";
    public static final String RAMP_RIGHT_SERVO_NAME = "ramp_right_servo";
    public static final String BALL_DISTANCE_NAME = "ball_distance";

    //======== OLDER STUFF. drive names, drive directions and the sticks are still used,
    //======== the rest is from the old robot ========

    //WHICH END IS FRONT (limelight end, the shooter faces it)

    // true if pushing the stick forward moves the other end first
    // or if square in MecanumDrive spins the back right wheel
    public static final boolean DRIVE_FRONT_FLIPPED = false;

    // do the corner reset, turn the robot to heading 0, then push it by hand
    // push forward and x goes DOWN = flip the first one
    // push left and y goes DOWN = flip the second one
    public static final boolean FORWARD_POD_REVERSED = false;
    public static final boolean SIDE_POD_REVERSED = true;

    //CONFIG NAMES (match the driver hub exactly)

    // control hub
    public static final String BACK_RIGHT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "front_left_motor" : "back_right_motor";
    public static final String INTAKE_MOTOR_NAME = "intake_motor";

    // expansion hub
    public static final String FRONT_LEFT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "back_right_motor" : "front_left_motor";
    public static final String FRONT_RIGHT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "back_left_motor" : "front_right_motor";
    public static final String BACK_LEFT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "front_right_motor" : "back_left_motor";
    public static final String TRANSFER_MOTOR_NAME = "transfer_motor";
    public static final String SPINDEXER_SERVO_1_NAME = "spindex_1_servo";
    public static final String SPINDEXER_SERVO_2_NAME = "spindex_2_servo";

    // control hub. slides the transfer wheels to fit the ball
    public static final String TRANSFER_SERVO_NAME = "transferServo";

    // expansion hub. axon position wires and the color sensor by the transfer
    public static final String SPINDEXER_ANALOG_0_NAME = "spindexAnalog0";
    public static final String SPINDEXER_ANALOG_2_NAME = "spindexAnalog2";
    public static final String TRANSFER_COLOR_NAME = "Color_Sensor_Transfer";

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

    // auto: how long the color sensor gets to see yellow before the slot counts as empty
    public static final double COLOR_WAIT_SEC = 0.5;
    // auto: time to open the transfer again after a shot
    public static final double TRANSFER_OPEN_SEC = 0.25;

    // true = rpm comes from ShooterLUT (ShooterConfig picks formula or measured table)
    // false = the old POLLEN_DISTANCES / POLLEN_RPM table here
    public static final boolean USE_SHOOTER_LUT = true;

    // full power. teleop, autos and the shooter tests all use this
    public static final double TRANSFER_POWER = 1.0;

    //MOTOR DIRECTIONS (flip one if it spins the wrong way)

    // teleop and auto both use these. check with MecanumDrive
    // second value is for DRIVE_FRONT_FLIPPED, dont change it by itself
    public static final boolean FRONT_LEFT_REVERSED = DRIVE_FRONT_FLIPPED ? !true : false;
    public static final boolean BACK_LEFT_REVERSED = DRIVE_FRONT_FLIPPED ? !true : false;
    public static final boolean FRONT_RIGHT_REVERSED = DRIVE_FRONT_FLIPPED ? !false : true;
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

    // spindexer turns per servo turn. 3:1, small gear on the axons, big gear on the spindexer (Vish)
    // so 90 deg of spindexer = 270 deg of servo
    public static final double SPINDEXER_GEAR_RATIO = 1.0 / 3.0;

    // true if the position number goes DOWN when spinning right in TeleOp_SpindexerTest
    public static final boolean SPINDEXER_ANALOG_REVERSED = false;

    // moving to a slot with the axon wire. degrees are servo degrees, 270 = one slot
    public static final double SPINDEXER_KP = 0.006;
    public static final double SPINDEXER_MIN_POWER = 0.06;
    public static final double SPINDEXER_MAX_POWER = 0.25;
    public static final double SPINDEXER_TOLERANCE_DEG = 2.5;
    // plus 1 sec for every 100 deg it has to go
    public static final double SPINDEXER_MOVE_TIMEOUT_SEC = 1.5;

    // servo angle when a slot lines up with the transfer. NaN = not found yet
    // only works if a slot is a whole fraction of a servo turn. with 3:1 it isnt, so its ignored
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

    // 1 = left, 2 = right. both on the control hub
    public static final String SHOOTER_MOTOR_1_NAME = "left_turret_motor";
    public static final String SHOOTER_MOTOR_2_NAME = "right_turret_motor";

    // shooter adjusters, left and right. they face each other so one is flipped
    public static final String MOVER_SERVO_1_NAME = "moverServo1";
    public static final String MOVER_SERVO_2_NAME = "moverServo2";
    public static final boolean MOVER_SERVO_2_REVERSED = true;

    public static final String HOOD_SERVO_NAME = "hoodServo";

    // both false matches what the rpm test was left at
    // if the motors fight each other, set ONE of these true
    public static final boolean SHOOTER_MOTOR_1_REVERSED = false;
    public static final boolean SHOOTER_MOTOR_2_REVERSED = false;

    // hood spots for dpad up / down
    public static final double HOOD_UP_POS = 0.75;
    public static final double HOOD_DOWN_POS = 0.5;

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
    public static final double MOVER_POLLEN_POS = 0.5;
    public static final double MOVER_NECTAR_POS = 0.5; // same on purpose, pollen only
    // POLLEN ONLY: mover just stays at MOVER_POLLEN_POS, NECTAR_POS can go

    // only true once the gears are on with the servos AT 0.5
    public static final boolean USE_HOOD = false;
    public static final boolean USE_MOVER = false;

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

    // player 2 dpad left/right moves the turret this much per press. hold = again every TURRET_REPEAT_SEC
    public static final double TURRET_STEP_DEG = 8;
    public static final double TURRET_REPEAT_SEC = 0.3;

    // placeholder config name
    public static final String TURRET_SERVO_NAME = "turret_move_servo";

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
    // x 63 keeps the robot clear of the flowers on the far and audience walls
    public static final double[] SHOOT_SPOT = {63, 12};

    // robot center with its back touching the wall behind the spot. 9 = half of 18 in, measure it
    public static final double[] SHOOT_START = {63, 9};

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

    // auto stops shooting here and goes to park
    public static final double SHOOT_PARK_BY_SEC = 20;

    // park spot (red, blue is turned around the middle). robot center 14 in off the red wall
    // so about 6 in of it is in the loading zone (red wall, tile 5)
    public static final double[] PARK_SPOT = {14, 108};
    // from the audience start it goes around the hive through here, clear of the red wall flower
    public static final double[] PARK_WAYPOINT = {22, 24};
    // a part of the park drive taking longer than this counts as done
    public static final double PARK_LEG_TIMEOUT_SEC = 6;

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

    //AUTO WAIT SHOOT (Auto_WaitShoot, shoots from the start spot)
    public static final double WAIT_SHOOT_WAIT_SEC = 8.0;
    // flywheel rpm for every shot. 0 = use the lut instead
    public static final double WAIT_SHOOT_RPM = 3000;
    // transfer spinning and servo pushed in this long per ball
    public static final double WAIT_SHOOT_PUSH_SEC = 0.8;
    // spindexer runs this long to bring the next ball up
    public static final double WAIT_SHOOT_SPINDEX_SEC = 0.15;
    // guess, change if the pulse doesnt move it one slot
    public static final double WAIT_SHOOT_SPINDEX_POWER = 1.0;
    // after shooting: back up, turn left, go forward
    public static final double WAIT_SHOOT_BACK_IN = 12;
    public static final double WAIT_SHOOT_TURN_DEG = 90; // + = left
    // slowest the turn goes near the end, raise it if it stops short
    public static final double WAIT_SHOOT_TURN_MIN_POWER = 0.2;
    public static final double WAIT_SHOOT_FORWARD_IN = 20;
    // no pinpoint = drive by time instead (guesses)
    public static final double WAIT_SHOOT_BLIND_POWER = 0.3;
    public static final double WAIT_SHOOT_BLIND_SEC_PER_IN = 0.06;
    public static final double WAIT_SHOOT_BLIND_TURN_SEC = 1.0;

    //AUTO WAIT SHOOT PATH (Auto_WaitShootPath, red only, points from the pedro visualizer)
    // {x, y, heading deg}. start = tile in front of the hive, back touching the wall
    public static final double[] WAIT_PATH_START = {56, 8, 90};
    public static final double[] WAIT_PATH_POINT_1 = {86.3661, 115.3745, 90};
    public static final double[] WAIT_PATH_POINT_2 = {11.9246, 115.3031, 0.055};
    // a path taking longer than this counts as done
    public static final double WAIT_PATH_TIMEOUT_SEC = 8;

    //AUTO PARK (Auto_Park, starts in the corner facing the park spot)
    // how far forward. dpad up/down in INIT changes it by 6 in
    public static final double PARK_FORWARD_IN = 36;
    // no pinpoint = drive this power, this many seconds per foot
    public static final double PARK_BLIND_POWER = 0.3;
    public static final double PARK_BLIND_SEC_PER_FT = 0.7;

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

    //NEW ROBOT INDEXER (one motor, belt to both wheels)

    public static final String INDEXER_MOTOR_NAME = "indexer_motor";
    public static final boolean INDEXER_REVERSED = true;

    // bare gobilda (6000 rpm, no gearbox) = 28 ticks per turn (Vish 2026-12-12)
    public static final double INDEXER_TICKS_PER_REV = 28;

    public static final double INDEXER_START_POWER = 0.5;
    public static final double INTAKE_START_POWER = 0.5;

}

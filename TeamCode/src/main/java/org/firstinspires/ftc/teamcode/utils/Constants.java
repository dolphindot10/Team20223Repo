package org.firstinspires.ftc.teamcode.utils;

public class Constants {
    public static final double GATE_1_CLOSED = Double.NaN;
    public static final double GATE_1_OPEN = Double.NaN;
    public static final double GATE_2_CLOSED = Double.NaN;
    public static final double GATE_2_OPEN = Double.NaN;

    public static final double POLLEN_TURRET_STRAIGHT = Double.NaN;
    public static final double POLLEN_TURRET_LEFT_90 = Double.NaN;
    public static final double NECTAR_TURRET_STRAIGHT = Double.NaN;
    public static final double NECTAR_TURRET_LEFT_90 = Double.NaN;

    public static final double RAMP_LEFT_UP = Double.NaN;
    public static final double RAMP_LEFT_DOWN = Double.NaN;
    public static final double RAMP_RIGHT_UP = Double.NaN;
    public static final double RAMP_RIGHT_DOWN = Double.NaN;

    public static final double[] POLLEN_TABLE_IN = {35, 40, 45, 50, 55, 60, 65};
    public static final double[] POLLEN_TABLE_RPM = {3185, 3060, 3035, 3060, 3100, 3160, 3225};
    public static final double[] NECTAR_TABLE_IN = {40, 45, 50, 55, 60, 65};
    public static final double[] NECTAR_TABLE_RPM = {3300, 3090, 3010, 2990, 3000, 3030};

    public static final double POLLEN_RPM_SCALE = 1.0;
    public static final double NECTAR_RPM_SCALE = 1.0;

    public static final double POLLEN_MAX_SIDE_DEG = 65;
    public static final double NECTAR_MAX_SIDE_DEG = 55;

    public static final double FLYWHEEL_READY_RPM = 75;
    public static final int FLYWHEEL_READY_LOOPS = 3;
    public static final double SPEED_WAIT_SEC = 2.0;
    public static final double SPEED_CLOSE = 0.85;
    public static final double FEED_PAUSE_SEC = 0.5;
    public static final double GATE_OPEN_SEC = 0.25;
    public static final double FIRE_CLEAR_SEC = 2.0;

    public static final double RPM_TRIM_STEP = 50;
    public static final double TURRET_NUDGE_DEG = 2;
    public static final double HIVE_STEP_IN = 0.5;
    public static final double ROBOT_STEP_IN = 1;
    public static final double ROBOT_STEP_WAIT_SEC = 0.4;
    public static final double ROBOT_STEP_REPEAT_SEC = 0.1;

    public static final double NO_PINPOINT_DISTANCE_IN = 50;

    public static final double INTAKE_POWER = 0.8;
    public static final double INTAKE_DRIVE_POWER = 0.2;
    public static final double INDEXER_INTAKE_POWER = 0.3;
    public static final double INDEXER_FIRE_POWER = 0.6;

    public static final double BALL_NEAR_CM = 8;
    public static final double BALL_GONE_EXTRA_CM = 2;
    public static final int MAX_BALLS = 4;
    public static final int FULL_RUMBLE_MS = 1500;

    public static final double RAMP_MOVE_SEC = 1.0;

    public static final double TURRET_LIMIT_DEG = 135;
    public static final double TURRET_DEG_PER_SEC = 200;

    public static final double POLLEN_TURRET_FORWARD_IN = -5.61;
    public static final double POLLEN_TURRET_LEFT_IN = 0;
    public static final double NECTAR_TURRET_FORWARD_IN = 1.26;
    public static final double NECTAR_TURRET_LEFT_IN = 0;

    public static final double FIELD_SIZE_IN = 141.5;
    public static final double ROBOT_LENGTH_IN = 17.2;
    public static final double ROBOT_WIDTH_IN = 17.3;

    public static final double[] RED_AUDIENCE_HIVE = {58, 56.15};
    public static final double[] RED_FAR_HIVE = {58, 85.35};
    public static final double[] BLUE_AUDIENCE_HIVE = {83.5, 56.15};
    public static final double[] BLUE_FAR_HIVE = {83.5, 85.35};

    public static final double[][] RED_AUDIENCE_PATH = {{63, 9}, {22, 24}, {14, 108}};
    public static final double[][] RED_FAR_PATH = {{63, 132.5}, {63, 120}, {14, 108}};
    public static final double[][] BLUE_AUDIENCE_PATH = {{78.5, 9}, {78.5, 21.5}, {127.5, 33.5}};
    public static final double[][] BLUE_FAR_PATH = {{78.5, 132.5}, {119.5, 117.5}, {127.5, 33.5}};

    public static final double AUTO_FIRE_SEC = 4.0;
    public static final double AUTO_SHOOT_MAX_SEC = 9.0;
    public static final double AUTO_PARK_BY_SEC = 21;
    public static final int AUTO_TIP_WAIT_SEC = 8;

    public static final double AUTO_DRIVE_KP = 0.04;
    public static final double AUTO_DRIVE_MIN = 0.15;
    public static final double AUTO_DRIVE_MAX = 0.5;
    public static final double AUTO_TURN_KP = 0.015;
    public static final double AUTO_TURN_MAX = 0.3;
    public static final double AUTO_ARRIVE_IN = 1.5;
    public static final double AUTO_LEG_TIMEOUT_SEC = 6;
    public static final double AUTO_WRONG_WAY_IN = 10;
    public static final double AUTO_BLIND_POWER = 0.3;
    public static final double AUTO_BLIND_SEC = 0.4;

    public static final boolean POLLEN_FLYWHEEL_REVERSED = false;
    public static final boolean NECTAR_FLYWHEEL_REVERSED = false;

    public static final double FLYWHEEL_TICKS_PER_REV = 28;
    public static final double FLYWHEEL_RATIO = 1.0;

    public static final double FLYWHEEL_P = 1.2;
    public static final double FLYWHEEL_I = 0;
    public static final double FLYWHEEL_D = 0;
    public static final double FLYWHEEL_F = 11.7;

    public static final double HIVE_EDGE_IN = 4.7;

    public static final double FLYWHEEL_START_RPM = 3000;
    public static final double FLYWHEEL_MAX_RPM = 6000;

    public static final String POLLEN_FLYWHEEL_NAME = "pollen_flywheel";
    public static final String NECTAR_FLYWHEEL_NAME = "nectar_flywheel";
    public static final String POLLEN_TURRET_NAME = "pollen_turret_servo";
    public static final String NECTAR_TURRET_NAME = "nectar_turret_servo";
    public static final String GATE_1_SERVO_NAME = "gate_1_servo";
    public static final String GATE_2_SERVO_NAME = "gate_2_servo";
    public static final String RAMP_LEFT_SERVO_NAME = "ramp_left_servo";
    public static final String RAMP_RIGHT_SERVO_NAME = "ramp_right_servo";
    public static final String BALL_DISTANCE_NAME = "ball_distance";

    public static final boolean DRIVE_FRONT_FLIPPED = false;

    public static final boolean FORWARD_POD_REVERSED = false;
    public static final boolean SIDE_POD_REVERSED = true;

    public static final String BACK_RIGHT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "front_left_motor" : "back_right_motor";
    public static final String INTAKE_MOTOR_NAME = "intake_motor";

    public static final String FRONT_LEFT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "back_right_motor" : "front_left_motor";
    public static final String FRONT_RIGHT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "back_left_motor" : "front_right_motor";
    public static final String BACK_LEFT_MOTOR_NAME = DRIVE_FRONT_FLIPPED ? "front_right_motor" : "back_left_motor";
    public static final String TRANSFER_MOTOR_NAME = "transfer_motor";
    public static final String SPINDEXER_SERVO_1_NAME = "spindex_1_servo";
    public static final String SPINDEXER_SERVO_2_NAME = "spindex_2_servo";

    public static final String TRANSFER_SERVO_NAME = "transferServo";

    public static final String SPINDEXER_ANALOG_0_NAME = "spindexAnalog0";
    public static final String SPINDEXER_ANALOG_2_NAME = "spindexAnalog2";
    public static final String TRANSFER_COLOR_NAME = "Color_Sensor_Transfer";

    public static final double TRANSFER_OPEN_POS = 0.600;
    public static final double TRANSFER_CLOSED_POS = 1.000;

    public static final double BALL_CLOSE_CM = 5;
    public static final double YELLOW_HUE_MIN = 45;
    public static final double YELLOW_HUE_MAX = 130;
    public static final double BLUE_HUE_MIN = 180;
    public static final double BLUE_HUE_MAX = 300;

    public static final double COLOR_WAIT_SEC = 0.5;
    public static final double TRANSFER_OPEN_SEC = 0.25;

    public static final boolean USE_SHOOTER_LUT = true;

    public static final double TRANSFER_POWER = 1.0;

    public static final boolean FRONT_LEFT_REVERSED = DRIVE_FRONT_FLIPPED ? !true : false;
    public static final boolean BACK_LEFT_REVERSED = DRIVE_FRONT_FLIPPED ? !true : false;
    public static final boolean FRONT_RIGHT_REVERSED = DRIVE_FRONT_FLIPPED ? !false : true;
    public static final boolean BACK_RIGHT_REVERSED = DRIVE_FRONT_FLIPPED ? !false : true;
    public static final boolean INTAKE_REVERSED = false;
    public static final boolean TRANSFER_REVERSED = true;

    public static final double STICK_DEADBAND = 0.05;

    public static final double SLOW_DRIVE_SPEED = 0.35;

    public static final double TURRET_MANUAL_DEG = 90;

    public static final double[] TELEOP_START = {72, 24, 0};

    public static final double BASE_SHOOTER_RPM = 2700;

    public static final int SPINDEXER_SLOTS = 4;

    public static final double SPINDEXER_POWER = 0.25;

    public static final double SPINDEXER_SEC_PER_SLOT = 0.3;

    public static final double SPINDEXER_GEAR_RATIO = 1.0 / 3.0;

    public static final boolean SPINDEXER_ANALOG_REVERSED = false;

    public static final double SPINDEXER_KP = 0.006;
    public static final double SPINDEXER_MIN_POWER = 0.06;
    public static final double SPINDEXER_MAX_POWER = 0.25;
    public static final double SPINDEXER_TOLERANCE_DEG = 2.5;
    public static final double SPINDEXER_MOVE_TIMEOUT_SEC = 1.5;

    public static final double SPINDEXER_ALIGN_DEG = Double.NaN;

    public static final double SPINDEXER_TRANSFER_OFFSET_SLOTS = 2;

    public static final double SPINDEXER_SETTLE_SEC = 0.15;

    public static final boolean SPINDEXER_SERVO_1_REVERSED = false;
    public static final boolean SPINDEXER_SERVO_2_REVERSED = false;

    public static final int VISION_PIPELINE = 6;

    public static final double AIM_KP = 0.02;

    public static final double AIM_DEADBAND_DEG = 1.0;

    public static final double AIM_MAX_POWER = 0.5;

    public static final double AIM_TIMEOUT_SEC = 2.0;

    public static final double RED_FAR_CELL_X = 59.25;
    public static final double RED_FAR_CELL_Y = 88.6;
    public static final double RED_AUDIENCE_CELL_X = 59.25;
    public static final double RED_AUDIENCE_CELL_Y = 55.4;
    public static final double BLUE_FAR_CELL_X = 84.75;
    public static final double BLUE_FAR_CELL_Y = 88.6;
    public static final double BLUE_AUDIENCE_CELL_X = 84.75;
    public static final double BLUE_AUDIENCE_CELL_Y = 55.4;

    public static final boolean RED_FAR_CELL_STARTS_UP = false;
    public static final boolean BLUE_FAR_CELL_STARTS_UP = true;

    public static final double TURRET_FORWARD_IN = -0.3;
    public static final double TURRET_LEFT_IN = 1.9;

    public static final double SHOOTER_FACING_DEG = 0;

    public static final double HIVE_AIM_DEG = 3;

    public static final double HIVE_READY_DEG = 5;

    public static final double HIVE_TURN_MIN_POWER = 0.15;

    public static final double TEST_START_X = 72;
    public static final double TEST_START_Y = 72;
    public static final double TEST_START_HEADING_DEG = 0;

    public static final String SHOOTER_MOTOR_1_NAME = "left_turret_motor";
    public static final String SHOOTER_MOTOR_2_NAME = "right_turret_motor";

    public static final String MOVER_SERVO_1_NAME = "moverServo1";
    public static final String MOVER_SERVO_2_NAME = "moverServo2";
    public static final boolean MOVER_SERVO_2_REVERSED = true;

    public static final String HOOD_SERVO_NAME = "hoodServo";

    public static final boolean SHOOTER_MOTOR_1_REVERSED = false;
    public static final boolean SHOOTER_MOTOR_2_REVERSED = false;

    public static final double HOOD_UP_POS = 0.75;
    public static final double HOOD_DOWN_POS = 0.5;

    public static final double SHOOTER_TICKS_PER_REV = 28;

    public static final double FLYWHEEL_GEAR_RATIO = 1.0;

    public static final double SHOOTER_P = 1.2;
    public static final double SHOOTER_I = 0;
    public static final double SHOOTER_D = 0;
    public static final double SHOOTER_F = 11.7;

    public static final double SHOOTER_READY_RPM = 50;
    public static final int SHOOTER_READY_LOOPS = 3;

    public static final double IDLE_RPM = 0;

    public static final double MOVER_POLLEN_POS = 0.5;
    public static final double MOVER_NECTAR_POS = 0.5;

    public static final boolean USE_HOOD = false;
    public static final boolean USE_MOVER = false;

    public static final String HOOD_SETTING_NOTE = "not tuned yet";

    public static final double[] POLLEN_DISTANCES = {36, 48, 60, 72, 96, 120};
    public static final double[] POLLEN_RPM = {2600, 2800, 3000, 3250, 3700, 4150};

    public static final double[] NECTAR_DISTANCES = {36, 48, 60, 72, 96, 120};
    public static final double[] NECTAR_RPM = {2600, 2800, 3000, 3250, 3700, 4150};

    public static final double[] POLLEN_HOOD = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
    public static final double[] NECTAR_HOOD = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5};

    public static final double TURRET_STEP_DEG = 8;
    public static final double TURRET_REPEAT_SEC = 0.3;

    public static final String TURRET_SERVO_NAME = "turret_move_servo";

    public static final double TURRET_PWM_MIN_US = 500;
    public static final double TURRET_PWM_MAX_US = 2500;

    public static final double TURRET_CENTER_POS = 0.5;

    public static final double TURRET_POS_PER_DEG = 2.75 / 1800.0;

    public static final double TURRET_MIN_DEG = -180;
    public static final double TURRET_MAX_DEG = 180;

    public static final double TURRET_SETTLE_MS_PER_DEG = 5;
    public static final double TURRET_SETTLE_MIN_MS = 100;

    public static final double TURRET_SETTLE_IGNORE_DEG = 2;

    public static final double[] SHOOT_SPOT = {63, 12};

    public static final double[] SHOOT_START = {63, 9};

    public static final double SPOT_RPM = 0;

    public static final double SPOT_KP = 0.04;
    public static final double SPOT_MIN_POWER = 0.15;
    public static final double SPOT_MAX_POWER = 0.5;
    public static final double SPOT_ARRIVE_IN = 1.5;
    public static final double SPOT_TIMEOUT_SEC = 5.0;
    public static final double SPOT_WRONG_WAY_IN = 10;
    public static final double SPOT_CLOSE_ENOUGH_IN = 4;

    public static final double SHOOT_AUTO_DRIVE_SEC = 2.0;
    public static final double SHOOT_AUTO_SPUN_DEG = 45;

    public static final double SHOOT_PARK_BY_SEC = 20;

    public static final double[] PARK_SPOT = {14, 108};
    public static final double[] PARK_WAYPOINT = {22, 24};
    public static final double PARK_LEG_TIMEOUT_SEC = 6;

    public static final double HIVE_KEEP_OUT_MIN_X = 32.6;
    public static final double HIVE_KEEP_OUT_MAX_X = 111.4;
    public static final double HIVE_KEEP_OUT_MIN_Y = 37.2;
    public static final double HIVE_KEEP_OUT_MAX_Y = 106.8;

    public static final double[] TC3_START = {62.5, 135, 270};
    public static final double[] TC3_SHOOT = {57.3, 126, 270};
    public static final double[] TC3_GARDEN_IN = {36, 11, 180};
    public static final double[] TC3_GARDEN_OUT = {12, 11, 180};
    public static final double[] TC3_PARK = {12, 108, 180};

    public static final double[] TC3_TO_GARDEN_C1 = {12, 118};
    public static final double[] TC3_TO_GARDEN_C2 = {16, 28};
    public static final double[] TC3_FROM_GARDEN_C1 = {24, 26};
    public static final double[] TC3_FROM_GARDEN_C2 = {12, 118};

    public static final double WAIT_SHOOT_WAIT_SEC = 8.0;
    public static final double WAIT_SHOOT_RPM = 3000;
    public static final double WAIT_SHOOT_PUSH_SEC = 0.8;
    public static final double WAIT_SHOOT_SPINDEX_SEC = 0.15;
    public static final double WAIT_SHOOT_SPINDEX_POWER = 1.0;
    public static final double WAIT_SHOOT_BACK_IN = 12;
    public static final double WAIT_SHOOT_TURN_DEG = 90;
    public static final double WAIT_SHOOT_TURN_MIN_POWER = 0.2;
    public static final double WAIT_SHOOT_FORWARD_IN = 20;
    public static final double WAIT_SHOOT_BLIND_POWER = 0.3;
    public static final double WAIT_SHOOT_BLIND_SEC_PER_IN = 0.06;
    public static final double WAIT_SHOOT_BLIND_TURN_SEC = 1.0;

    public static final double[] WAIT_PATH_START = {56, 8, 90};
    public static final double[] WAIT_PATH_POINT_1 = {86.3661, 115.3745, 90};
    public static final double[] WAIT_PATH_POINT_2 = {11.9246, 115.3031, 0.055};
    public static final double WAIT_PATH_TIMEOUT_SEC = 8;

    public static final double PARK_FORWARD_IN = 36;
    public static final double PARK_BLIND_POWER = 0.3;
    public static final double PARK_BLIND_SEC_PER_FT = 0.7;

    public static final double TC3_TIP_WAIT_SEC = 5.0;

    public static final double TC3_FEED_SEC = 8.0;

    public static final double TC3_READY_TIMEOUT_SEC = 1.5;

    public static final double TC3_AIM_DEG = 8;

    public static final double TC3_SKIP_GARDEN_AFTER_SEC = 14.0;

    public static final double TC3_INTAKE_POWER = 1.0;

    public static final String INDEXER_MOTOR_NAME = "indexer_motor";
    public static final boolean INDEXER_REVERSED = true;

    public static final double INDEXER_TICKS_PER_REV = 28;

    public static final double INDEXER_START_POWER = 0.5;
    public static final double INTAKE_START_POWER = 0.5;
}

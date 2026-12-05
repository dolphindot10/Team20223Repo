package org.firstinspires.ftc.teamcode.testing;

// numbers just for the test opmodes in this folder
// the real robot code uses utils/Constants instead
public class TestConstants {

    //DRIVETRAIN TEST

    // power for the one wheel spin buttons. dpad up/down changes it
    public static final double WHEEL_TEST_POWER = 0.3;

    //SHOOTER TEST

    // config names on the driver hub, change them to match
    public static final String SHOOTER_LEFT_MOTOR_NAME = "left_turret_motor";
    public static final String SHOOTER_RIGHT_MOTOR_NAME = "right_turret_motor";

    // which way the right motor starts. triangle in the rpm test flips it
    // follows the match setting so the one motor test checks what the match code really does.
    // once you know the right way, set it in ShooterConfig
    public static final boolean REVERSE_RIGHT_MOTOR = org.firstinspires.ftc.teamcode.utils.ShooterConfig.MOTOR_2_REVERSED;

    // goBILDA 5000 series, 28 ticks per motor turn
    public static final double TICKS_PER_REV = 28;

    // servo names on the driver hub, change them to match
    // the mover is the thing that slides the wheels for pollen or nectar
    public static final String HOOD_SERVO_NAME = "hoodServo";
    public static final String MOVER_SERVO_1_NAME = "moverServo1";
    public static final String MOVER_SERVO_2_NAME = "moverServo2";

    // slides the transfer wheels in or out to fit the ball
    public static final String TRANSFER_SERVO_NAME = "transferServo";

    // they face each other so one is flipped. if they fight change this
    public static final boolean MOVER_2_REVERSED = true;

    // where a servo goes the first time you move it
    public static final double SERVO_START_POS = 0.5;

    // tiny on purpose, the hood servo can turn 5 times
    public static final double HOOD_STEP = 0.005;
    // how far the mover goes per loop with the stick all the way
    public static final double MOVER_STEP = 0.002;

    // transfer motor power while feeding
    public static final double FEED_POWER = org.firstinspires.ftc.teamcode.utils.Constants.TRANSFER_POWER;

    // transfer servo spot for each ball. NaN = not found yet, it wont move
    // find them in TeleOp_ShooterFeedTest then type them here
    public static final double TRANSFER_POLLEN_POS = Double.NaN;
    public static final double TRANSFER_NECTAR_POS = Double.NaN;
    public static final double TRANSFER_STEP = 0.002;

    // where to park, A to H. distance is robot center to the red audience cell
    public static final String[] SPOT_NAMES = {
            "middle of C2", "C2 and D2 line", "C1 and C2 line", "B1 and B2 line",
            "middle of C1", "middle of B1", "A1 and B1 line", "middle of A1"};
    public static final double[] SPOT_DISTANCES = {19.4, 23.2, 31.4, 39.1, 43.4, 49.2, 55.9, 64.2};

    // how much one d-pad press changes the rpm
    public static final double RPM_STEP = 100;

    // dont go past this. motor tops out around 5800 on a full battery
    public static final double MAX_RPM = 5500;

    // velocity PIDF, same starting numbers as the real shooter
    public static final double P = 1.2;
    public static final double I = 0;
    public static final double D = 0;
    public static final double F = 11.7;
}

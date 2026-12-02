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
    // once you know the right way, set it here
    public static final boolean REVERSE_RIGHT_MOTOR = false;

    // goBILDA 5000 series, 28 ticks per motor turn
    public static final double TICKS_PER_REV = 28;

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

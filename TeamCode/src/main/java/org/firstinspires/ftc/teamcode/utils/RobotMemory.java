package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;

// remembers things between auto and teleop. static = it stays when the opmode changes
public class RobotMemory {
    // where the robot was last. null = we dont know
    // auto saves it here every loop, teleop reads it on INIT
    public static Pose lastPose = null;
    // how many balls were inside
    // goes back to 0 and null if the robot restarts
    public static int lastBalls = 0;
}

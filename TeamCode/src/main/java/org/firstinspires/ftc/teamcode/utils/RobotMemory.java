package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;

// remembers things between auto and teleop. static = it stays when the opmode changes
public class RobotMemory {
    // where the robot was last. null = we dont know
    public static Pose lastPose = null;
    // how many balls were inside
    public static int lastBalls = 0;
}

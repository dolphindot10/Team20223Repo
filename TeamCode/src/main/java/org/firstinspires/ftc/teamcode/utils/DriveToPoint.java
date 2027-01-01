package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;

public class DriveToPoint {
    private double x, y, headingDeg;
    private double closest;
    private int wrongWayLoops;
    private final ElapsedTime timer = new ElapsedTime();

    public void start(Pose pose, double[] point, double headingDeg) {
        x = point[0];
        y = point[1];
        this.headingDeg = headingDeg;
        closest = distance(pose);
        wrongWayLoops = 0;
        timer.reset();
    }

    public double distance(Pose pose) {
        return Math.hypot(x - pose.x(), y - pose.y());
    }

    public boolean failed(Pose pose) {
        closest = Math.min(closest, distance(pose));
        wrongWayLoops = distance(pose) > closest + Constants.AUTO_WRONG_WAY_IN ? wrongWayLoops + 1 : 0;
        return wrongWayLoops > 5 || timer.seconds() > Constants.AUTO_LEG_TIMEOUT_SEC;
    }

    public boolean drive(MecanumDriveSubsystemRobot drivetrain, Pose pose) {
        double far = distance(pose);
        if (far <= Constants.AUTO_ARRIVE_IN) {
            drivetrain.stop();
            return true;
        }

        double dx = x - pose.x();
        double dy = y - pose.y();
        double power = Math.max(Constants.AUTO_DRIVE_MIN, Math.min(Constants.AUTO_DRIVE_MAX, far * Constants.AUTO_DRIVE_KP));
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double forward = power * (dx * cos + dy * sin) / far;
        double strafe = power * (dx * sin - dy * cos) / far;

        double off = headingDeg - Math.toDegrees(pose.heading());
        while (off > 180) off -= 360;
        while (off <= -180) off += 360;
        double turn = -Math.max(-Constants.AUTO_TURN_MAX, Math.min(Constants.AUTO_TURN_MAX, off * Constants.AUTO_TURN_KP));

        drivetrain.drive(forward, strafe, turn, 1.0);
        return false;
    }
}

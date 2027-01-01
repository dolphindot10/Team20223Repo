package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystemRobot;

// drives the robot to one x y spot while it keeps facing the same way. only the autos use it
public class DriveToPoint {
    // where we want to go and which way to face
    private double x, y, headingDeg;
    // the closest we have gotten so far
    private double closest;
    // how many loops in a row we were going the wrong way
    private int wrongWayLoops;
    // a stopwatch
    private final ElapsedTime timer = new ElapsedTime();

    // call once for each new spot. point[0] is x, point[1] is y
    // pose = where we are, point = where to go, headingDeg = which way to face
    public void start(Pose pose, double[] point, double headingDeg) {
        x = point[0];
        y = point[1];
        this.headingDeg = headingDeg;
        // we havent moved yet, so this is the closest so far
        closest = distance(pose);
        wrongWayLoops = 0;
        timer.reset();
    }

    // how far away we still are
    public double distance(Pose pose) {
        // straight line from here to the spot
        return Math.hypot(x - pose.x(), y - pose.y());
    }

    // true = give up. something is wrong
    public boolean failed(Pose pose) {
        // keep the smallest distance
        closest = Math.min(closest, distance(pose));
        // we got farther away instead of closer, so something is backwards
        // example: we got to 20 in away, and now its 31. thats more than 10 farther, so its bad
        wrongWayLoops = distance(pose) > closest + Constants.AUTO_WRONG_WAY_IN ? wrongWayLoops + 1 : 0;
        // wrong way too long, or taking too long
        return wrongWayLoops > 5 || timer.seconds() > Constants.AUTO_LEG_TIMEOUT_SEC;
    }

    // call every loop. gives back true when we are there
    public boolean drive(MecanumDriveSubsystemRobot drivetrain, Pose pose) {
        double far = distance(pose);
        // close enough, stop
        // 1.5 in is close enough, it can never hit it perfectly
        if (far <= Constants.AUTO_ARRIVE_IN) {
            drivetrain.stop();
            return true;
        }

        // how far in x and how far in y
        double dx = x - pose.x();
        double dy = y - pose.y();
        // fast when far, slow when close. never under the min or over the max
        // example: 20 in x 0.04 = 0.8, thats over the max so 0.5. at 5 in its 0.2
        double power = Math.max(Constants.AUTO_DRIVE_MIN, Math.min(Constants.AUTO_DRIVE_MAX, far * Constants.AUTO_DRIVE_KP));
        // the math below turns field directions into robot directions
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        // if the robot faces another way, "toward blue" might be sideways for it
        // / far makes it only a direction, and then power says how fast
        double forward = power * (dx * cos + dy * sin) / far;
        double strafe = power * (dx * sin - dy * cos) / far;

        // how many degrees we are turned away from where we should face
        // 0 = facing the right way
        double off = headingDeg - Math.toDegrees(pose.heading());
        // turn the short way
        // example: 270 to the left is the same as 90 to the right
        while (off > 180) off -= 360;
        while (off <= -180) off += 360;
        // bigger mistake = turn harder, up to the max. + on the wheels is right so flip it
        double turn = -Math.max(-Constants.AUTO_TURN_MAX, Math.min(Constants.AUTO_TURN_MAX, off * Constants.AUTO_TURN_KP));

        // move the robot
        drivetrain.drive(forward, strafe, turn, 1.0);
        // not there yet
        return false;
    }
}

package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;

// drives straight to the shooting spot and faces the hive
// uses only the pinpoint, so it works before pedro is tuned
public class DriveToSpot {

    private double spotX;
    private double spotY;
    private double closest;
    private final ElapsedTime timer = new ElapsedTime();

    // red audience spot, mirrored for blue and for the far side
    public static Pose spot(boolean isRed, boolean far, double[] redAudience) {
        double x = isRed ? redAudience[0] : 144 - redAudience[0];
        double y = far ? 144 - redAudience[1] : redAudience[1];
        return new Pose(x, y);
    }

    // call once before driving
    public void start(Pose pose, Pose spot) {
        spotX = spot.x();
        spotY = spot.y();
        closest = distance(pose);
        timer.reset();
    }

    // true if a straight line from here would go into the hive
    public static boolean hiveInTheWay(Pose from, Pose to) {
        // right next to the hive, get clear of it by hand first
        if (from.x() > Constants.HIVE_KEEP_OUT_MIN_X && from.x() < Constants.HIVE_KEEP_OUT_MAX_X
                && Math.abs(from.y() - 72) < 20) return true;
        boolean beenOutside = false;
        for (int i = 0; i <= 100; i++) {
            double t = i / 100.0;
            double x = from.x() + t * (to.x() - from.x());
            double y = from.y() + t * (to.y() - from.y());
            boolean inside = x > Constants.HIVE_KEEP_OUT_MIN_X && x < Constants.HIVE_KEEP_OUT_MAX_X
                    && y > Constants.HIVE_KEEP_OUT_MIN_Y && y < Constants.HIVE_KEEP_OUT_MAX_Y;
            // leaving is fine, going in isnt
            if (inside && beenOutside) return true;
            if (!inside) beenOutside = true;
        }
        return false;
    }

    public double distance(Pose pose) {
        return Math.hypot(spotX - pose.x(), spotY - pose.y());
    }

    public boolean onSpot(Pose pose) {
        return distance(pose) <= Constants.SPOT_ARRIVE_IN;
    }

    // getting farther away = wheels or pinpoint backwards
    public boolean goingWrongWay(Pose pose) {
        closest = Math.min(closest, distance(pose));
        return distance(pose) > closest + Constants.SPOT_WRONG_WAY_IN;
    }

    public boolean tookTooLong() {
        return timer.seconds() > Constants.SPOT_TIMEOUT_SEC;
    }

    // call every loop. turnDeg is how far to turn to face the hive, + = left
    // true once we're on the spot and facing it
    public boolean drive(MecanumDriveSubsystem drivetrain, Pose pose, double turnDeg) {
        boolean facing = Math.abs(turnDeg) <= Constants.HIVE_AIM_DEG;
        double turn = 0;
        if (!facing) {
            turn = -Math.signum(turnDeg) * clamp(Math.abs(turnDeg) * Constants.AIM_KP,
                    Constants.HIVE_TURN_MIN_POWER, Constants.AIM_MAX_POWER);
        }

        double forward = 0;
        double strafe = 0;
        if (!onSpot(pose)) {
            double dx = spotX - pose.x();
            double dy = spotY - pose.y();
            double power = clamp(distance(pose) * Constants.SPOT_KP,
                    Constants.SPOT_MIN_POWER, Constants.SPOT_MAX_POWER);
            // field direction -> robot forward and right
            double cos = Math.cos(pose.heading());
            double sin = Math.sin(pose.heading());
            forward = power * (dx * cos + dy * sin) / distance(pose);
            strafe = power * (dx * sin - dy * cos) / distance(pose);
        }

        drivetrain.driveRobotCentric(forward, strafe, turn, 1.0);
        return facing && onSpot(pose);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}

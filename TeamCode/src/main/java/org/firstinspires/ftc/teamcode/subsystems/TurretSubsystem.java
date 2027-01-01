package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.Constants;

// one turret. give it an angle and it turns the servo there
// 0 = straight ahead, + = left, - = right
public class TurretSubsystem {
    // this close to the angle counts as there
    private static final double SETTLED_DEG = 2;

    // config name
    private final String name;
    // servo number when it points straight, and when it points 90 left
    private final double straight;
    private final double left90;

    // the servo
    private Servo servo;

    // where we want it
    private double angle = 0;
    // where we think it is. the servo cant tell us, so we guess from time
    private double guess = Double.NaN;
    // when we last ran
    private long lastNs = 0;

    // you give it the name and the 2 numbers
    public TurretSubsystem(String name, double straight, double left90) {
        this.name = name;
        this.straight = straight;
        this.left90 = left90;
    }

    // find the servo. doesnt move it
    public void init(HardwareMap hwMap) {
        servo = hwMap.tryGet(Servo.class, name);
    }

    public boolean isConnected() {
        return servo != null;
    }

    // false until you find the 2 numbers with GateServoTest
    public boolean hasNumbers() {
        return !Double.isNaN(straight) && !Double.isNaN(left90);
    }

    // can it turn that far without going past the limit
    public boolean canReach(double deg) {
        double position = positionFor(deg);
        // inside the limit, and the servo number is from 0 to 1
        return Math.abs(deg) <= Constants.TURRET_LIMIT_DEG && position >= 0 && position <= 1;
    }

    // turns degrees into a servo number
    private double positionFor(double deg) {
        // we know 0 and 90 degrees, so every other angle is on the line between them
        return straight + deg * (left90 - straight) / 90.0;
    }

    // turn to this angle. call every loop
    public void aim(double deg) {
        long now = System.nanoTime();
        // time since the last loop
        double seconds = lastNs == 0 ? 0 : (now - lastNs) / 1e9;
        lastNs = now;

        // no servo or no numbers = do nothing
        if (servo == null || !hasNumbers()) return;

        // only move if it can get there. if not it stays where it was
        if (canReach(deg)) {
            // remember what we asked for
            angle = deg;
            // this is the line that moves it
            servo.setPosition(positionFor(deg));
            // first move ever. we dont know where it is, so guess the farthest spot to be safe
            if (Double.isNaN(guess)) {
                guess = deg > 0 ? -Constants.TURRET_LIMIT_DEG : Constants.TURRET_LIMIT_DEG;
            }
        }

        // hasnt moved yet
        if (Double.isNaN(guess)) return;
        // how far it could have turned in this much time
        double step = Constants.TURRET_DEG_PER_SEC * seconds;
        // move our guess toward the angle, but not faster than the servo
        guess += Math.max(-step, Math.min(step, angle - guess));
    }

    // true when it should be done turning
    public boolean isSettled() {
        return Math.abs(angle - guess) <= SETTLED_DEG;
    }

    // the angle we asked for
    public double getAngle() {
        return angle;
    }

    // stop pushing
    public void off() {
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
    }

    public String getName() {
        return name;
    }
}

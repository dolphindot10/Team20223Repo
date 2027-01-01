package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.Constants;

public class TurretSubsystem {
    private static final double SETTLED_DEG = 2;

    private final String name;
    private final double straight;
    private final double left90;

    private Servo servo;

    private double angle = 0;
    private double guess = Double.NaN;
    private long lastNs = 0;

    public TurretSubsystem(String name, double straight, double left90) {
        this.name = name;
        this.straight = straight;
        this.left90 = left90;
    }

    public void init(HardwareMap hwMap) {
        servo = hwMap.tryGet(Servo.class, name);
    }

    public boolean isConnected() {
        return servo != null;
    }

    public boolean hasNumbers() {
        return !Double.isNaN(straight) && !Double.isNaN(left90);
    }

    public boolean canReach(double deg) {
        double position = positionFor(deg);
        return Math.abs(deg) <= Constants.TURRET_LIMIT_DEG && position >= 0 && position <= 1;
    }

    private double positionFor(double deg) {
        return straight + deg * (left90 - straight) / 90.0;
    }

    public void aim(double deg) {
        long now = System.nanoTime();
        double seconds = lastNs == 0 ? 0 : (now - lastNs) / 1e9;
        lastNs = now;

        if (servo == null || !hasNumbers()) return;

        if (canReach(deg)) {
            angle = deg;
            servo.setPosition(positionFor(deg));
            if (Double.isNaN(guess)) {
                guess = deg > 0 ? -Constants.TURRET_LIMIT_DEG : Constants.TURRET_LIMIT_DEG;
            }
        }

        if (Double.isNaN(guess)) return;
        double step = Constants.TURRET_DEG_PER_SEC * seconds;
        guess += Math.max(-step, Math.min(step, angle - guess));
    }

    public boolean isSettled() {
        return Math.abs(angle - guess) <= SETTLED_DEG;
    }

    public double getAngle() {
        return angle;
    }

    public void off() {
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
    }

    public String getName() {
        return name;
    }
}

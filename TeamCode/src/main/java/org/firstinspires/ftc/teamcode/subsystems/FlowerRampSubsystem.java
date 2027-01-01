package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

public class FlowerRampSubsystem {
    private final GateSubsystem left = new GateSubsystem(Constants.RAMP_LEFT_SERVO_NAME);
    private final GateSubsystem right = new GateSubsystem(Constants.RAMP_RIGHT_SERVO_NAME);

    private double leftUp = Constants.RAMP_LEFT_UP;
    private double leftDown = Constants.RAMP_LEFT_DOWN;
    private double rightUp = Constants.RAMP_RIGHT_UP;
    private double rightDown = Constants.RAMP_RIGHT_DOWN;

    private boolean wantDown = false;
    private double spot = 0;
    private long lastNs = 0;

    public void init(HardwareMap hwMap) {
        left.init(hwMap);
        right.init(hwMap);
    }

    public boolean canMove() {
        return left.isConnected() && right.isConnected() && hasNumbers();
    }

    private boolean hasNumbers() {
        return !Double.isNaN(leftUp) && !Double.isNaN(leftDown)
                && !Double.isNaN(rightUp) && !Double.isNaN(rightDown);
    }

    public void toggle() {
        if (canMove()) wantDown = !wantDown;
    }

    public void update() {
        long now = System.nanoTime();
        double seconds = lastNs == 0 ? 0 : (now - lastNs) / 1e9;
        lastNs = now;

        if (!canMove()) return;

        double step = seconds / Constants.RAMP_MOVE_SEC;
        spot = wantDown ? Math.min(1, spot + step) : Math.max(0, spot - step);

        left.setPosition(leftUp + spot * (leftDown - leftUp));
        right.setPosition(rightUp + spot * (rightDown - rightUp));
    }

    public String status() {
        if (!left.isConnected()) return "NO SERVO " + left.getName();
        if (!right.isConnected()) return "NO SERVO " + right.getName();
        if (!hasNumbers()) return "no numbers yet";
        if (spot == 0) return "up";
        if (spot == 1) return "DOWN";
        return wantDown ? "going down" : "going up";
    }

    public void off() {
        left.off();
        right.off();
    }
}

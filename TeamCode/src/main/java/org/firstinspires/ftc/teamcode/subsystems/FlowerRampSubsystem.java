package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

// the flower ramp. 2 servos lift it together, one on each side
public class FlowerRampSubsystem {
    // GateSubsystem is just one servo, so we can use it here too
    // left and right = looking from the back of the robot toward the intake
    private final GateSubsystem left = new GateSubsystem(Constants.RAMP_LEFT_SERVO_NAME);
    private final GateSubsystem right = new GateSubsystem(Constants.RAMP_RIGHT_SERVO_NAME);

    // the 4 numbers from Constants. each servo has its own up and down
    // the servos face opposite ways, so the numbers go opposite ways too
    private double leftUp = Constants.RAMP_LEFT_UP;
    private double leftDown = Constants.RAMP_LEFT_DOWN;
    private double rightUp = Constants.RAMP_RIGHT_UP;
    private double rightDown = Constants.RAMP_RIGHT_DOWN;

    // where the driver wants it
    private boolean wantDown = false;
    // where it is now. 0 = all the way up, 1 = all the way down
    // starts at 0 because you fold the ramp up before the match
    private double spot = 0;
    // when we last moved it
    private long lastNs = 0;

    // find both servos. doesnt move them
    public void init(HardwareMap hwMap) {
        left.init(hwMap);
        right.init(hwMap);
    }

    // needs both servos and all 4 numbers, or one side would twist the ramp
    public boolean canMove() {
        // all 3 have to be true
        return left.isConnected() && right.isConnected() && hasNumbers();
    }

    // true if none of the numbers are still blank
    private boolean hasNumbers() {
        return !Double.isNaN(leftUp) && !Double.isNaN(leftDown)
                && !Double.isNaN(rightUp) && !Double.isNaN(rightDown);
    }

    // flips between up and down. cross does this
    public void toggle() {
        // ! flips it. true becomes false, false becomes true
        if (canMove()) wantDown = !wantDown;
    }

    // call every loop, moves it a little each time
    public void update() {
        long now = System.nanoTime();
        // how long since the last loop
        // 1e9 = a billion, turns nanoseconds into seconds
        double seconds = lastNs == 0 ? 0 : (now - lastNs) / 1e9;
        lastNs = now;

        // something is missing, dont move
        if (!canMove()) return;

        // how much to move this loop. a full swing takes RAMP_MOVE_SEC
        // example: loop takes 0.02 sec and the swing takes 1 sec, so it moves 2 percent
        double step = seconds / Constants.RAMP_MOVE_SEC;
        // go toward down or up, but never past the end
        // why slowly: jumping there would slam the ramp
        spot = wantDown ? Math.min(1, spot + step) : Math.max(0, spot - step);

        // same spot for both sides, so they always move together
        // spot 0 = the up number, spot 1 = the down number, 0.5 = halfway between
        left.setPosition(leftUp + spot * (leftDown - leftUp));
        right.setPosition(rightUp + spot * (rightDown - rightUp));
    }

    // what the screen says
    public String status() {
        // return leaves the method, so only the first problem shows
        if (!left.isConnected()) return "NO SERVO " + left.getName();
        if (!right.isConnected()) return "NO SERVO " + right.getName();
        if (!hasNumbers()) return "no numbers yet";
        if (spot == 0) return "up";
        if (spot == 1) return "DOWN";
        return wantDown ? "going down" : "going up";
    }

    // both servos stop pushing
    public void off() {
        left.off();
        right.off();
    }
}

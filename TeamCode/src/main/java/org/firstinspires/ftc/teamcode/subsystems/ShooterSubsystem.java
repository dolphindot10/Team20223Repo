package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.LookupTable;

// one whole shooter = flywheel + turret + gate
// we make two of these, one for pollen and one for nectar
public class ShooterSubsystem {
    // the 3 parts
    private final FlywheelSubsystem flywheel;
    private final TurretSubsystem turret;
    private final GateSubsystem gate;

    // gate servo numbers
    private final double gateClosed, gateOpen;
    // distance to rpm table
    private final LookupTable table;
    // fixes the whole table at once
    private final double rpmScale;
    // how far to the side of the hive we can still make it
    private final double maxSideDeg;
    // where this turret sits compared to the middle of the robot
    private final double forwardIn, leftIn;

    // turret to hive in inches
    private double distance = 0;
    // how far the turret has to turn
    private double angle = 0;
    // how far we are to the side of the hive
    private double sideDeg = 0;
    // is the flywheel supposed to be spinning
    private boolean flywheelOn = false;
    // is the gate open
    private boolean open = false;
    // how many loops in a row the speed was good
    private int readyLoops = 0;

    // just saves everything we give it. private, so use pollen() or nectar() below
    private ShooterSubsystem(FlywheelSubsystem flywheel, TurretSubsystem turret, GateSubsystem gate,
                             double gateClosed, double gateOpen, LookupTable table, double rpmScale, double maxSideDeg,
                             double forwardIn, double leftIn) {
        this.flywheel = flywheel;
        this.turret = turret;
        this.gate = gate;
        this.gateClosed = gateClosed;
        this.gateOpen = gateOpen;
        this.table = table;
        this.rpmScale = rpmScale;
        this.maxSideDeg = maxSideDeg;
        this.forwardIn = forwardIn;
        this.leftIn = leftIn;
    }

    // makes the pollen shooter with the pollen numbers
    public static ShooterSubsystem pollen() {
        return new ShooterSubsystem(
                new FlywheelSubsystem(Constants.POLLEN_FLYWHEEL_NAME, Constants.POLLEN_FLYWHEEL_REVERSED),
                new TurretSubsystem(Constants.POLLEN_TURRET_NAME, Constants.POLLEN_TURRET_STRAIGHT, Constants.POLLEN_TURRET_LEFT_90),
                new GateSubsystem(Constants.GATE_1_SERVO_NAME), Constants.GATE_1_CLOSED, Constants.GATE_1_OPEN,
                new LookupTable(Constants.POLLEN_TABLE_IN, Constants.POLLEN_TABLE_RPM), Constants.POLLEN_RPM_SCALE, Constants.POLLEN_MAX_SIDE_DEG,
                Constants.POLLEN_TURRET_FORWARD_IN, Constants.POLLEN_TURRET_LEFT_IN);
    }

    // same thing with the nectar numbers
    public static ShooterSubsystem nectar() {
        return new ShooterSubsystem(
                new FlywheelSubsystem(Constants.NECTAR_FLYWHEEL_NAME, Constants.NECTAR_FLYWHEEL_REVERSED),
                new TurretSubsystem(Constants.NECTAR_TURRET_NAME, Constants.NECTAR_TURRET_STRAIGHT, Constants.NECTAR_TURRET_LEFT_90),
                new GateSubsystem(Constants.GATE_2_SERVO_NAME), Constants.GATE_2_CLOSED, Constants.GATE_2_OPEN,
                new LookupTable(Constants.NECTAR_TABLE_IN, Constants.NECTAR_TABLE_RPM), Constants.NECTAR_RPM_SCALE, Constants.NECTAR_MAX_SIDE_DEG,
                Constants.NECTAR_TURRET_FORWARD_IN, Constants.NECTAR_TURRET_LEFT_IN);
    }

    // find all the hardware
    public void init(HardwareMap hwMap) {
        flywheel.init(hwMap);
        turret.init(hwMap);
        gate.init(hwMap);
    }

    // aims and sets the speed. call every loop
    // pose = where the robot is (x, y, heading). hive = the spot we aim at
    public void update(Pose pose, double[] hive, boolean flywheelOn, double trimRpm, double nudgeDeg) {
        this.flywheelOn = flywheelOn;

        // we dont know where we are, so point straight and act like its 50 in away
        if (pose == null) {
            distance = Constants.NO_PINPOINT_DISTANCE_IN;
            angle = nudgeDeg;
            sideDeg = 0;
        } else {
            // we know where we are, so do the math
            // cos and sin turn "forward of the robot" into x and y on the field
            double cos = Math.cos(pose.heading());
            double sin = Math.sin(pose.heading());
            // where the turret is on the field. its not in the middle of the robot
            double turretX = pose.x() + forwardIn * cos - leftIn * sin;
            double turretY = pose.y() + forwardIn * sin + leftIn * cos;
            // how far the hive is from the turret, in x and in y
            double dx = hive[0] - turretX;
            double dy = hive[1] - turretY;
            // hypot = the long side of a triangle (a squared + b squared)
            distance = Math.hypot(dx, dy);
            // is it the hive cell on the audience half
            boolean audience = hive[1] < Constants.FIELD_SIZE_IN / 2;
            // 0 = right in front of the opening, 90 = all the way to the side
            sideDeg = Math.toDegrees(Math.atan2(Math.abs(dx), audience ? dy : -dy));
            // atan2 gives the direction to the hive. minus heading = how far the turret turns
            // nudge is the small fix from player 2
            angle = wrap(Math.toDegrees(Math.atan2(dy, dx) - pose.heading()) + nudgeDeg);
        }

        // turn the turret
        turret.aim(angle);

        // rpm = table x scale + what player 2 added with the dpad
        if (flywheelOn) {
            double rpm = table.get(distance) * rpmScale + trimRpm;
            // never under 0 or over the max
            flywheel.setRpm(Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, rpm)));
        } else {
            flywheel.stop();
        }

        // is the real speed close to what we want
        boolean good = flywheelOn && Math.abs(flywheel.getRpm() - flywheel.getTargetRpm()) <= Constants.FLYWHEEL_READY_RPM;
        // count good loops in a row. one bad loop starts over
        readyLoops = good ? readyLoops + 1 : 0;
    }

    // keeps an angle from -180 to 180, so it turns the short way
    private static double wrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    // says why it cant shoot. null = no problem
    // it checks from top to bottom and stops at the first problem
    public String aimProblem() {
        if (!flywheel.isConnected()) return "NO MOTOR " + flywheel.getName();
        if (!turret.isConnected()) return "NO SERVO " + turret.getName();
        if (!gate.isConnected()) return "NO SERVO " + gate.getName();
        // numbers still blank in Constants
        if (!turret.hasNumbers()) return "TURRET NUMBERS NOT SET";
        if (Double.isNaN(gateClosed) || Double.isNaN(gateOpen)) return "GATE NUMBERS NOT SET";
        // player 2 has to press triangle
        if (!flywheelOn) return "flywheels off";
        // we only trust distances inside the table
        if (table.tooClose(distance)) return "TOO CLOSE";
        if (!table.inRange(distance)) return "TOO FAR";
        // too far to the side and the ball cant get in the opening
        if (sideDeg > maxSideDeg) return "TOO FAR TO THE SIDE, get in front of the hive";
        // the turret cant turn that far back
        if (!turret.canReach(angle)) return "HIVE IS BEHIND, turn the robot";
        // still turning, wait
        if (!turret.isSettled()) return "turret moving";
        return null;
    }

    // no problem = aimed
    public boolean isAimed() {
        return aimProblem() == null;
    }

    // speed was good for a few loops in a row
    public boolean atSpeed() {
        return readyLoops >= Constants.FLYWHEEL_READY_LOOPS;
    }

    // good enough if weve waited too long (low battery)
    public boolean almostAtSpeed() {
        return flywheelOn && flywheel.getRpm() >= flywheel.getTargetRpm() * Constants.SPEED_CLOSE;
    }

    // let balls into this shooter
    public void openGate() {
        gate.setPosition(gateOpen);
        open = true;
    }

    // block the balls
    public void closeGate() {
        gate.setPosition(gateClosed);
        open = false;
    }

    public boolean isOpen() {
        return open;
    }

    // the line on the screen
    public String status() {
        // show the problem, or READY, or speeding up
        String problem = aimProblem();
        String state = problem != null ? problem : atSpeed() ? "READY" : "speeding up";
        return String.format("%s | %.0f in | rpm %.0f of %.0f | turret %.0f",
                state, distance, flywheel.getRpm(), flywheel.getTargetRpm(), angle);
    }

    // flywheel off, servos stop pushing
    public void stop() {
        flywheel.stop();
        turret.off();
        gate.off();
    }
}

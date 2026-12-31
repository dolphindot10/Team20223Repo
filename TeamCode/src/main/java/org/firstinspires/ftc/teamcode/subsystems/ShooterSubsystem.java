package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.LookupTable;

public class ShooterSubsystem {
    private final FlywheelSubsystem flywheel;
    private final TurretSubsystem turret;
    private final GateSubsystem gate;

    private final double gateClosed, gateOpen;
    private final LookupTable table;
    private final double rpmScale;
    private final double maxSideDeg;
    private final double forwardIn, leftIn;

    private double distance = 0;
    private double angle = 0;
    private double sideDeg = 0;
    private boolean flywheelOn = false;
    private boolean open = false;
    private int readyLoops = 0;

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

    public static ShooterSubsystem pollen() {
        return new ShooterSubsystem(
                new FlywheelSubsystem(Constants.POLLEN_FLYWHEEL_NAME, Constants.POLLEN_FLYWHEEL_REVERSED),
                new TurretSubsystem(Constants.POLLEN_TURRET_NAME, Constants.POLLEN_TURRET_STRAIGHT, Constants.POLLEN_TURRET_LEFT_90),
                new GateSubsystem(Constants.GATE_1_SERVO_NAME), Constants.GATE_1_CLOSED, Constants.GATE_1_OPEN,
                new LookupTable(Constants.POLLEN_TABLE_IN, Constants.POLLEN_TABLE_RPM), Constants.POLLEN_RPM_SCALE, Constants.POLLEN_MAX_SIDE_DEG,
                Constants.POLLEN_TURRET_FORWARD_IN, Constants.POLLEN_TURRET_LEFT_IN);
    }

    public static ShooterSubsystem nectar() {
        return new ShooterSubsystem(
                new FlywheelSubsystem(Constants.NECTAR_FLYWHEEL_NAME, Constants.NECTAR_FLYWHEEL_REVERSED),
                new TurretSubsystem(Constants.NECTAR_TURRET_NAME, Constants.NECTAR_TURRET_STRAIGHT, Constants.NECTAR_TURRET_LEFT_90),
                new GateSubsystem(Constants.GATE_2_SERVO_NAME), Constants.GATE_2_CLOSED, Constants.GATE_2_OPEN,
                new LookupTable(Constants.NECTAR_TABLE_IN, Constants.NECTAR_TABLE_RPM), Constants.NECTAR_RPM_SCALE, Constants.NECTAR_MAX_SIDE_DEG,
                Constants.NECTAR_TURRET_FORWARD_IN, Constants.NECTAR_TURRET_LEFT_IN);
    }

    public void init(HardwareMap hwMap) {
        flywheel.init(hwMap);
        turret.init(hwMap);
        gate.init(hwMap);
    }

    public void update(Pose pose, double[] hive, boolean flywheelOn, double trimRpm, double nudgeDeg) {
        this.flywheelOn = flywheelOn;

        if (pose == null) {
            distance = Constants.NO_PINPOINT_DISTANCE_IN;
            angle = nudgeDeg;
            sideDeg = 0;
        } else {
            double cos = Math.cos(pose.heading());
            double sin = Math.sin(pose.heading());
            double turretX = pose.x() + forwardIn * cos - leftIn * sin;
            double turretY = pose.y() + forwardIn * sin + leftIn * cos;
            double dx = hive[0] - turretX;
            double dy = hive[1] - turretY;
            distance = Math.hypot(dx, dy);
            boolean audience = hive[1] < Constants.FIELD_SIZE_IN / 2;
            sideDeg = Math.toDegrees(Math.atan2(Math.abs(dx), audience ? dy : -dy));
            angle = wrap(Math.toDegrees(Math.atan2(dy, dx) - pose.heading()) + nudgeDeg);
        }

        turret.aim(angle);

        if (flywheelOn) {
            double rpm = table.get(distance) * rpmScale + trimRpm;
            flywheel.setRpm(Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, rpm)));
        } else {
            flywheel.stop();
        }

        boolean good = flywheelOn && Math.abs(flywheel.getRpm() - flywheel.getTargetRpm()) <= Constants.FLYWHEEL_READY_RPM;
        readyLoops = good ? readyLoops + 1 : 0;
    }

    private static double wrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    public String aimProblem() {
        if (!flywheel.isConnected()) return "NO MOTOR " + flywheel.getName();
        if (!turret.isConnected()) return "NO SERVO " + turret.getName();
        if (!gate.isConnected()) return "NO SERVO " + gate.getName();
        if (!turret.hasNumbers()) return "TURRET NUMBERS NOT SET";
        if (Double.isNaN(gateClosed) || Double.isNaN(gateOpen)) return "GATE NUMBERS NOT SET";
        if (!flywheelOn) return "flywheels off";
        if (table.tooClose(distance)) return "TOO CLOSE";
        if (!table.inRange(distance)) return "TOO FAR";
        if (sideDeg > maxSideDeg) return "TOO FAR TO THE SIDE, get in front of the hive";
        if (!turret.canReach(angle)) return "HIVE IS BEHIND, turn the robot";
        if (!turret.isSettled()) return "turret moving";
        return null;
    }

    public boolean isAimed() {
        return aimProblem() == null;
    }

    public boolean atSpeed() {
        return readyLoops >= Constants.FLYWHEEL_READY_LOOPS;
    }

    public boolean almostAtSpeed() {
        return flywheelOn && flywheel.getRpm() >= flywheel.getTargetRpm() * Constants.SPEED_CLOSE;
    }

    public void openGate() {
        gate.setPosition(gateOpen);
        open = true;
    }

    public void closeGate() {
        gate.setPosition(gateClosed);
        open = false;
    }

    public boolean isOpen() {
        return open;
    }

    public String status() {
        String problem = aimProblem();
        String state = problem != null ? problem : atSpeed() ? "READY" : "speeding up";
        return String.format("%s | %.0f in | rpm %.0f of %.0f | turret %.0f",
                state, distance, flywheel.getRpm(), flywheel.getTargetRpm(), angle);
    }

    public void stop() {
        flywheel.stop();
        turret.off();
        gate.off();
    }
}

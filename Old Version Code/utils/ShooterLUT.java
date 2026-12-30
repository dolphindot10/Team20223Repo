package org.firstinspires.ftc.teamcode.utils;

// distance -> flywheel RPM, no hardware so it runs in laptop tests
// distance = flat inches from the shooter exit to the NEAR EDGE of the cell opening
public class ShooterLUT {

    private final ShooterConfig.LutMode mode;
    private final LookupTable table; // null for FORMULA_70

    // what ShooterConfig says right now
    public static ShooterLUT fromConfig() {
        return new ShooterLUT(ShooterConfig.LUT_MODE);
    }

    public ShooterLUT(ShooterConfig.LutMode mode) {
        this.mode = mode;
        // crashes right here if a table is set up wrong, not mid match
        switch (mode) {
            case LEGACY_POLLEN_TABLE:
                table = new LookupTable(Constants.POLLEN_DISTANCES, Constants.POLLEN_RPM);
                break;
            case MEASURED_TABLE:
                table = new LookupTable(ShooterConfig.MEASURED_DISTANCES, ShooterConfig.MEASURED_RPM);
                break;
            default:
                table = null;
        }
    }

    public ShooterConfig.LutMode getMode() {
        return mode;
    }

    // RPM for this near edge distance. outside the range it gives the end value
    public double rpm(double distance) {
        if (mode == ShooterConfig.LutMode.FORMULA_70) return formulaRpm(distance);
        return table.get(tableDistance(distance));
    }

    // false = too close or too far, we dont trust the shot
    public boolean inRange(double distance) {
        if (mode == ShooterConfig.LutMode.FORMULA_70) {
            return distance >= ShooterConfig.FORMULA_MIN_IN && distance <= ShooterConfig.FORMULA_MAX_IN;
        }
        return table.inRange(tableDistance(distance));
    }

    // the old table was filled in against the cell middle, so give it the middle distance back
    private double tableDistance(double distance) {
        if (mode == ShooterConfig.LutMode.LEGACY_POLLEN_TABLE) {
            return distance + ShooterConfig.HIVE_CENTER_TO_NEAR_EDGE_IN;
        }
        return distance;
    }

    // the sim curve. clamps to FORMULA_MIN_IN..FORMULA_MAX_IN, never goes past the ends
    public static double formulaRpm(double distance) {
        double d = Math.max(ShooterConfig.FORMULA_MIN_IN, Math.min(ShooterConfig.FORMULA_MAX_IN, distance));
        return ShooterConfig.FORMULA_A * d * d + ShooterConfig.FORMULA_B * d + ShooterConfig.FORMULA_C;
    }

    // true if actual is within pct % of target. target 0 (wheel off) is never ready
    public static boolean withinTolerance(double actualRpm, double targetRpm, double pct) {
        if (targetRpm <= 0) return false;
        return Math.abs(actualRpm - targetRpm) <= targetRpm * pct / 100.0;
    }

    // wheel RPM -> motor encoder ticks per second
    public static double rpmToTicksPerSec(double rpm) {
        return rpm * ShooterConfig.GEAR_RATIO * ShooterConfig.TICKS_PER_REV / 60.0;
    }

    // motor encoder ticks per second -> wheel RPM
    public static double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / ShooterConfig.TICKS_PER_REV / ShooterConfig.GEAR_RATIO;
    }
}

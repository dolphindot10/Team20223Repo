package org.firstinspires.ftc.teamcode.utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShooterLUTTest {

    private final ShooterLUT formula = new ShooterLUT(ShooterConfig.LutMode.FORMULA_70);
    private final ShooterLUT measured = new ShooterLUT(ShooterConfig.LutMode.MEASURED_TABLE);
    private final ShooterLUT legacy = new ShooterLUT(ShooterConfig.LutMode.LEGACY_POLLEN_TABLE);

    @Test
    public void defaultModeIsFormula70() {
        assertEquals(ShooterConfig.LutMode.FORMULA_70, ShooterLUT.fromConfig().getMode());
    }

    // the three checks from the brief / sample_lut_fixed_70deg.csv "Fitted RPM"
    @Test
    public void formulaValues() {
        assertEquals(1842.4, formula.rpm(24), 0.5);
        assertEquals(2336.2, formula.rpm(60), 0.5);
        assertEquals(2734.9, formula.rpm(90), 0.5);
    }

    @Test
    public void formulaMatchesEveryFittedRpmInTheCsv() {
        double[] d = {24, 30, 36, 42, 48, 54, 60, 66, 72, 78, 84, 90};
        double[] fitted = {1842, 1926, 2009, 2091, 2173, 2255, 2336, 2417, 2497, 2577, 2656, 2735};
        for (int i = 0; i < d.length; i++) {
            assertEquals("at " + d[i] + " in", fitted[i], formula.rpm(d[i]), 0.6);
        }
    }

    @Test
    public void formulaClampsAndNeverExtrapolates() {
        assertEquals(formula.rpm(24), formula.rpm(10), 1e-9);
        assertEquals(formula.rpm(24), formula.rpm(-5), 1e-9);
        assertEquals(formula.rpm(90), formula.rpm(91), 1e-9);
        assertEquals(formula.rpm(90), formula.rpm(200), 1e-9);
    }

    @Test
    public void formulaRange() {
        assertTrue(formula.inRange(24));
        assertTrue(formula.inRange(90));
        assertFalse(formula.inRange(23.9));
        assertFalse(formula.inRange(90.1));
    }

    @Test
    public void measuredTableHitsItsRows() {
        assertEquals(1855, measured.rpm(24), 1e-9);
        assertEquals(2340, measured.rpm(60), 1e-9);
        assertEquals(2730, measured.rpm(90), 1e-9);
    }

    @Test
    public void measuredTableInterpolates() {
        // halfway between 24 -> 1855 and 30 -> 1920
        assertEquals(1887.5, measured.rpm(27), 1e-9);
        // a quarter of the way from 60 -> 2340 to 66 -> 2420
        assertEquals(2360, measured.rpm(61.5), 1e-9);
    }

    @Test
    public void measuredTableClamps() {
        assertEquals(1855, measured.rpm(0), 1e-9);
        assertEquals(2730, measured.rpm(150), 1e-9);
        assertFalse(measured.inRange(23));
        assertFalse(measured.inRange(91));
        assertTrue(measured.inRange(50));
    }

    @Test
    public void measuredSeedStaysCloseToTheFormula() {
        // both come from the same sim run, so they should never be far apart
        for (double d = 24; d <= 90; d += 1) {
            assertEquals("at " + d + " in", formula.rpm(d), measured.rpm(d), 20);
        }
    }

    @Test
    public void legacyTableUsesTheCentreDistance() {
        // old table was keyed on the cell middle: near edge + 7 in
        double nearEdge = 36 - ShooterConfig.HIVE_CENTER_TO_NEAR_EDGE_IN;
        assertEquals(Constants.POLLEN_RPM[0], legacy.rpm(nearEdge), 1e-9);
        assertTrue(legacy.inRange(nearEdge));
        assertFalse(legacy.inRange(nearEdge - 1));
    }

    @Test
    public void tolerance() {
        assertTrue(ShooterLUT.withinTolerance(2000, 2000, 1.5));
        assertTrue(ShooterLUT.withinTolerance(1970, 2000, 1.5));
        assertTrue(ShooterLUT.withinTolerance(2030, 2000, 1.5));
        assertFalse(ShooterLUT.withinTolerance(1969, 2000, 1.5));
        assertFalse(ShooterLUT.withinTolerance(2031, 2000, 1.5));
        assertFalse(ShooterLUT.withinTolerance(0, 0, 1.5));
    }

    @Test
    public void ticksConversion() {
        // 6000 rpm * 28 / 60 = 2800 ticks per sec
        assertEquals(2800, ShooterLUT.rpmToTicksPerSec(6000), 1e-9);
        assertEquals(6000, ShooterLUT.ticksPerSecToRpm(2800), 1e-9);
    }
}

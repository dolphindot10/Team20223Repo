package org.firstinspires.ftc.teamcode.utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.List;

public class ShotCsvLogTest {

    @Rule
    public TemporaryFolder tmp = new TemporaryFolder();

    private ShotCsvLog.Shot shot(boolean scored) {
        ShotCsvLog.Shot s = new ShotCsvLog.Shot();
        s.timeSec = 12.34;
        s.lutMode = "FORMULA_70";
        s.distanceIn = 48.04;
        s.pedroDistance = true;
        s.targetRpm = 2175;
        s.rpmAtRelease = 2170.4;
        s.motor1Rpm = 2168;
        s.motor2Rpm = 2172.6;
        s.minRpm = 2088;
        s.hoodPos = 0.5;
        s.batteryV = 12.81;
        s.scored = scored;
        return s;
    }

    @Test
    public void rowFormat() {
        assertEquals("12.3,FORMULA_70,48.0,pedro,2175,2170,2168,2173,2088,4.00,0.500,12.81,0,1",
                ShotCsvLog.row(shot(true)));
    }

    @Test
    public void unknownNumbersAreBlank() {
        ShotCsvLog.Shot s = shot(false);
        s.minRpm = Double.NaN;
        s.hoodPos = Double.NaN;
        s.batteryV = Double.NaN;
        s.pedroDistance = false;
        s.forced = true;
        assertEquals("12.3,FORMULA_70,48.0,manual,2175,2170,2168,2173,,,,,1,0", ShotCsvLog.row(s));
    }

    @Test
    public void headerOnceThenRowsAppend() throws Exception {
        File f = new File(tmp.getRoot(), "shots.csv");
        ShotCsvLog log = new ShotCsvLog(f);
        assertTrue(log.append(shot(true)));
        assertTrue(log.append(shot(false)));

        // a new opmode run keeps the old rows
        ShotCsvLog again = new ShotCsvLog(f);
        assertTrue(again.append(shot(true)));

        List<String> lines = Files.readAllLines(f.toPath(), StandardCharsets.UTF_8);
        assertEquals(4, lines.size());
        assertEquals(ShotCsvLog.HEADER, lines.get(0));
        assertTrue(lines.get(1).endsWith(",1"));
        assertTrue(lines.get(2).endsWith(",0"));
        assertEquals(1, again.getSavedCount());
        // same number of columns as the header
        assertEquals(ShotCsvLog.HEADER.split(",").length, lines.get(1).split(",", -1).length);
    }
}

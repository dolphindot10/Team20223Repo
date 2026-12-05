package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.utils.Constants;

// color sensor by the transfer, only shows what it sees
public class BallColorSubsystem {

    private NormalizedColorSensor sensor; // null if not in the config
    private String color = "no ball";
    private String lastRead = "no ball";
    private double hue = 0;
    private double distanceCm = 0;
    private final ElapsedTime timer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        sensor = hwMap.tryGet(NormalizedColorSensor.class, Constants.TRANSFER_COLOR_NAME);
    }

    public boolean isConnected() {
        return sensor != null;
    }

    // call every loop. the sensor only has a new reading every 100 ms
    public void update() {
        if (sensor == null || timer.seconds() < 0.11) return;
        timer.reset();

        String read = read();
        // has to say the same thing twice in a row
        if (read.equals(lastRead)) color = read;
        lastRead = read;
    }

    private String read() {
        distanceCm = sensor instanceof DistanceSensor ? ((DistanceSensor) sensor).getDistance(DistanceUnit.CM) : 0;
        if (!(distanceCm <= Constants.BALL_CLOSE_CM)) return "no ball";

        NormalizedRGBA c = sensor.getNormalizedColors();
        hue = hue(c.red, c.green, c.blue);
        if (hue >= Constants.YELLOW_HUE_MIN && hue <= Constants.YELLOW_HUE_MAX) return "YELLOW";
        if (hue >= Constants.BLUE_HUE_MIN && hue <= Constants.BLUE_HUE_MAX) return "BLUE";
        if (hue < Constants.YELLOW_HUE_MIN || hue > Constants.BLUE_HUE_MAX) return "RED";
        return "unknown";
    }

    // 0 = red, 60 = yellow, 120 = green, 240 = blue
    private static double hue(double r, double g, double b) {
        double max = Math.max(r, Math.max(g, b));
        double range = max - Math.min(r, Math.min(g, b));
        if (range == 0) return 0;
        if (max == r) return (60 * (g - b) / range + 360) % 360;
        if (max == g) return 60 * (b - r) / range + 120;
        return 60 * (r - g) / range + 240;
    }

    // YELLOW, RED, BLUE, unknown, or no ball
    public String getColor() {
        return sensor == null ? "color sensor missing" : color;
    }

    public double getHue() {
        return hue;
    }

    public double getDistanceCm() {
        return distanceCm;
    }
}

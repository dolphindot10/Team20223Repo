package org.firstinspires.ftc.teamcode.utils;

public class LookupTable {
    private final double[] distances;
    private final double[] values;

    public LookupTable(double[] distances, double[] values) {
        if (distances.length != values.length) {
            throw new IllegalArgumentException("distances and values need the same number of rows");
        }
        if (distances.length < 2) {
            throw new IllegalArgumentException("need at least 2 rows");
        }
        for (int i = 1; i < distances.length; i++) {
            if (distances[i] <= distances[i - 1]) {
                throw new IllegalArgumentException("distances have to go smallest to biggest");
            }
        }

        this.distances = distances.clone();
        this.values = values.clone();
    }

    public boolean inRange(double distance) {
        return distance >= distances[0] && distance <= distances[distances.length - 1];
    }

    public boolean tooClose(double distance) {
        return distance < distances[0];
    }

    public double get(double distance) {
        if (distance <= distances[0]) return values[0];

        int last = distances.length - 1;
        if (distance >= distances[last]) return values[last];

        int i = 1;
        while (distances[i] < distance) i++;

        double t = (distance - distances[i - 1]) / (distances[i] - distances[i - 1]);

        return values[i - 1] + t * (values[i] - values[i - 1]);
    }
}

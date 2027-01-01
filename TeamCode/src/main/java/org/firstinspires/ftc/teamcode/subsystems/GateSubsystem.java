package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

public class GateSubsystem {
    private final String name;

    private Servo servo;

    private double position = 0.5;

    private boolean on = false;

    public GateSubsystem(String name) {
        this.name = name;
    }

    public void init(HardwareMap hwMap) {
        servo = hwMap.tryGet(Servo.class, name);
    }

    public void setPosition(double p) {
        if (servo == null || Double.isNaN(p)) return;
        position = Math.max(0, Math.min(1, p));
        servo.setPosition(position);
        on = true;
    }

    public void off() {
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
        on = false;
    }

    public double getPosition() {
        return position;
    }

    public boolean isOn() {
        return on;
    }

    public boolean isConnected() {
        return servo != null;
    }

    public String getName() {
        return name;
    }
}

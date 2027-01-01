package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

// one servo. the gates use it, and so do the 2 flower ramp servos
public class GateSubsystem {
    // its name in the config
    // final = set one time and never changes
    private final String name;

    // the servo, null if its not in the config
    // a servo goes to a spot and holds it. a motor just keeps spinning
    private Servo servo;

    // the last spot we sent, 0 to 1
    private double position = 0.5;

    // false = it hasnt been told to move yet
    // a servo with no signal is loose, you can turn it by hand
    private boolean on = false;

    // runs when you make a new one. you give it the config name
    // this is a constructor. it has the same name as the class
    public GateSubsystem(String name) {
        // this.name is the one up top, name is the one you gave it
        this.name = name;
    }

    // find the servo. doesnt move it
    public void init(HardwareMap hwMap) {
        servo = hwMap.tryGet(Servo.class, name);
    }

    // move to a spot
    public void setPosition(double p) {
        // NaN = we dont have a number yet, so dont move
        // || = or. so no servo OR no number = leave
        if (servo == null || Double.isNaN(p)) return;
        // keep it from 0 to 1
        // servos only understand 0 to 1
        position = Math.max(0, Math.min(1, p));
        // this is the line that moves it
        servo.setPosition(position);
        on = true;
    }

    // stop sending a signal, so it stops pushing
    public void off() {
        // instanceof = is it this kind of servo. only that kind can turn its signal off
        // after this its loose, and the next setPosition turns it back on
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
        on = false;
    }

    // the last spot we SENT. it cant feel where it really is
    // this is the number you write down in GateServoTest
    public double getPosition() {
        return position;
    }

    // true once its been told to move
    public boolean isOn() {
        return on;
    }

    // false = not in the config
    public boolean isConnected() {
        return servo != null;
    }

    // gives the config name, so the screen can say which one is missing
    public String getName() {
        return name;
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

// where the robot is, using the pinpoint with pedro's tuned numbers
// teleop only needs position, pedro doesnt drive here
public class LocalizationSubsystem {

    // pinpoint = a little computer that counts the 2 odometry wheels and has a gyro
    private PinpointLocalizer localizer; // null if no pinpoint

    // looks for the pinpoint. if its not there, localizer stays null
    public void init(HardwareMap hwMap) {
        // the name is in pedro/Constants, its "pinpoint"
        String name = Constants.localizerConfig.name.get();
        GoBildaPinpointDriver device = hwMap.tryGet(GoBildaPinpointDriver.class, name);
        // reads 0 when the cable is out
        // leave early, so localizer stays null and isConnected says false
        if (device == null || device.getDeviceVersion() == 0) return;
        // the config has where the 2 odometry wheels are on the robot
        localizer = new PinpointLocalizer(hwMap, Constants.localizerConfig);
    }

    // false = no pinpoint
    public boolean isConnected() {
        return localizer != null;
    }

    // tells it where the robot is. corner reset and L1 + dpad use this
    // Pose = x, y and heading together in one thing
    public void setPose(Pose pose) {
        if (localizer != null) localizer.setPose(pose);
    }

    // call every loop
    // if you forget this the position freezes
    public void update() {
        if (localizer != null) localizer.update();
    }

    // gives x, y and heading. zero if theres no pinpoint
    public Pose pose() {
        // no pinpoint gives 0, 0, 0. check isConnected first so you dont trust that
        return localizer == null ? Pose.zero() : localizer.state().pose();
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

// where the robot is, using the pinpoint with pedro's tuned numbers
// teleop only needs position, pedro doesnt drive here
public class LocalizationSubsystem {

    private PinpointLocalizer localizer; // null if no pinpoint

    public void init(HardwareMap hwMap) {
        String name = Constants.localizerConfig.name.get();
        GoBildaPinpointDriver device = hwMap.tryGet(GoBildaPinpointDriver.class, name);
        // reads 0 when the cable is out
        if (device == null || device.getDeviceVersion() == 0) return;
        localizer = new PinpointLocalizer(hwMap, Constants.localizerConfig);
    }

    public boolean isConnected() {
        return localizer != null;
    }

    // tells it where the robot is. corner reset and L1 + dpad use this
    public void setPose(Pose pose) {
        if (localizer != null) localizer.setPose(pose);
    }

    // call every loop
    public void update() {
        if (localizer != null) localizer.update();
    }

    // gives x, y and heading. zero if theres no pinpoint
    public Pose pose() {
        return localizer == null ? Pose.zero() : localizer.state().pose();
    }
}

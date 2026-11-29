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
        if (hwMap.tryGet(GoBildaPinpointDriver.class, name) == null) return;
        localizer = new PinpointLocalizer(hwMap, Constants.localizerConfig);
    }

    public boolean isConnected() {
        return localizer != null;
    }

    public void setPose(Pose pose) {
        if (localizer != null) localizer.setPose(pose);
    }

    // call every loop
    public void update() {
        if (localizer != null) localizer.update();
    }

    public Pose pose() {
        return localizer == null ? Pose.zero() : localizer.state().pose();
    }
}

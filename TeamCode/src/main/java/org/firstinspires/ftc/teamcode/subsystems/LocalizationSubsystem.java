package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class LocalizationSubsystem {
    private PinpointLocalizer localizer;

    public void init(HardwareMap hwMap) {
        String name = Constants.localizerConfig.name.get();
        GoBildaPinpointDriver device = hwMap.tryGet(GoBildaPinpointDriver.class, name);
        if (device == null || device.getDeviceVersion() == 0) return;
        localizer = new PinpointLocalizer(hwMap, Constants.localizerConfig);
    }

    public boolean isConnected() {
        return localizer != null;
    }

    public void setPose(Pose pose) {
        if (localizer != null) localizer.setPose(pose);
    }

    public void update() {
        if (localizer != null) localizer.update();
    }

    public Pose pose() {
        return localizer == null ? Pose.zero() : localizer.state().pose();
    }
}

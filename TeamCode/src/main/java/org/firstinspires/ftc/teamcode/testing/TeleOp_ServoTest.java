package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.Constants;

// move one servo up and down and see where it is
// controller 1: dpad left/right = pick servo, dpad up/down = 5 deg, Y/A = 25 deg
// X = go to the middle (0.5), B = turn the servo off
// test only so it grabs the servos itself
@TeleOp(name = "TeleOp_ServoTest", group = "Testing")
public class TeleOp_ServoTest extends OpMode {

    // goBILDA dual mode servo in position mode turns about 300 deg from 0 to 1
    static final double SERVO_RANGE_DEG = 300;

    String[] names = {Constants.TRANSFER_SERVO_NAME, Constants.HOOD_SERVO_NAME,
            Constants.MOVER_SERVO_1_NAME, Constants.MOVER_SERVO_2_NAME};
    Servo[] servos = new Servo[names.length];
    double[] pos = new double[names.length];
    boolean[] on = new boolean[names.length];
    int pick = 0;

    // last loop's buttons so one press = one step
    boolean lastUp, lastDown, lastLeft, lastRight, lastY, lastA, lastX, lastB;

    @Override
    public void init() {
        for (int i = 0; i < names.length; i++) {
            servos[i] = hardwareMap.tryGet(Servo.class, names[i]);
            pos[i] = 0.5;
        }
        telemetry.addLine("nothing moves until you press a button");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_right && !lastRight) pick = (pick + 1) % names.length;
        if (gamepad1.dpad_left && !lastLeft) pick = (pick + names.length - 1) % names.length;

        double step = 0;
        if (gamepad1.dpad_up && !lastUp) step = 5 / SERVO_RANGE_DEG;
        if (gamepad1.dpad_down && !lastDown) step = -5 / SERVO_RANGE_DEG;
        if (gamepad1.y && !lastY) step = 25 / SERVO_RANGE_DEG;
        if (gamepad1.a && !lastA) step = -25 / SERVO_RANGE_DEG;
        if (step != 0) move(pos[pick] + step);
        if (gamepad1.x && !lastX) move(0.5);
        if (gamepad1.b && !lastB) off();

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastB = gamepad1.b;

        telemetry.addData("SERVO (dpad L/R)", names[pick]);
        if (servos[pick] == null) {
            telemetry.addLine("NOT IN CONFIG");
        } else if (!on[pick]) {
            telemetry.addLine("OFF. first press JUMPS to about 0.50, hands clear");
        } else {
            telemetry.addData("Position", "%.3f", pos[pick]);
            telemetry.addData("Angle", "%.0f deg (0 to %.0f)", pos[pick] * SERVO_RANGE_DEG, SERVO_RANGE_DEG);
        }
        if (servos[pick] != null) {
            // so you can check its the right plug
            telemetry.addData("Plugged into", "%s, servo port %d",
                    servos[pick].getController().getConnectionInfo(), servos[pick].getPortNumber());
        }
        telemetry.addLine("dpad up/down = 5 deg   Y/A = 25 deg   X = middle   B = off");
        telemetry.addLine("only twitches or spins nonstop = servo is in continuous mode, switch it to position mode");
        for (int i = 0; i < names.length; i++) {
            telemetry.addLine((i == pick ? "> " : "  ") + names[i] + "  "
                    + (servos[i] == null ? "missing" : on[i] ? String.format("%.3f  %.0f deg", pos[i], pos[i] * SERVO_RANGE_DEG) : "off"));
        }
        telemetry.update();
    }

    private void move(double p) {
        if (servos[pick] == null) return;
        pos[pick] = Math.max(0, Math.min(1, p));
        servos[pick].setPosition(pos[pick]);
        on[pick] = true;
    }

    // stops holding, it goes limp
    private void off() {
        if (servos[pick] instanceof PwmControl) ((PwmControl) servos[pick]).setPwmDisable();
        on[pick] = false;
    }
}

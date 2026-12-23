package org.firstinspires.ftc.teamcode.bizarre;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public final class BizarreRobot {
    static final double FORWARD_POD_LEFT_IN = 2.25;
    static final double STRAFE_POD_FORWARD_IN = -5.0;
    static final boolean FORWARD_POD_REVERSED = true;
    static final boolean STRAFE_POD_REVERSED = true;
    static final String POD_TYPE = "goBILDA_4_BAR_POD";
    static final double POD_TICKS_PER_MM = 0.0;
    static final String PINPOINT = "pinpoint";
    static final String FRONT_LEFT = "front_left_motor";
    static final String FRONT_RIGHT = "front_right_motor";
    static final String BACK_LEFT = "back_left_motor";
    static final String BACK_RIGHT = "back_right_motor";
    static final boolean FRONT_LEFT_REVERSED = true;
    static final boolean FRONT_RIGHT_REVERSED = false;
    static final boolean BACK_LEFT_REVERSED = true;
    static final boolean BACK_RIGHT_REVERSED = false;

    static final String FL = FRONT_LEFT, FR = FRONT_RIGHT, BL = BACK_LEFT, BR = BACK_RIGHT;

    private BizarreRobot() {
    }

    static void configurePinpoint(GoBildaPinpointDriver pinpoint) {
        pinpoint.setOffsets(FORWARD_POD_LEFT_IN, STRAFE_POD_FORWARD_IN, DistanceUnit.INCH);
        if (POD_TICKS_PER_MM > 0.0) pinpoint.setEncoderResolution(POD_TICKS_PER_MM, DistanceUnit.MM);
        else pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.valueOf(POD_TYPE));
        pinpoint.setEncoderDirections(direction(FORWARD_POD_REVERSED), direction(STRAFE_POD_REVERSED));
        pinpoint.recalibrateIMU();
        try {
            Thread.sleep(500);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        pinpoint.update();
    }

    private static GoBildaPinpointDriver.EncoderDirection direction(boolean reversed) {
        return reversed ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }

    static DcMotorEx driveMotor(HardwareMap hw, String name) {
        DcMotorEx m = hw.get(DcMotorEx.class, name);
        m.setDirection(motorDirection(name));
        m.setPower(0);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    static void ensureDriveSetup(DcMotorEx m, String name) {
        DcMotorSimple.Direction d = motorDirection(name);
        if (m.getDirection() != d) m.setDirection(d);
        if (m.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (m.getZeroPowerBehavior() != DcMotor.ZeroPowerBehavior.BRAKE) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private static DcMotorSimple.Direction motorDirection(String name) {
        boolean reversed = name.equals(FL) ? FRONT_LEFT_REVERSED : name.equals(FR) ? FRONT_RIGHT_REVERSED
                : name.equals(BL) ? BACK_LEFT_REVERSED : BACK_RIGHT_REVERSED;
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    static boolean otherInput(Gamepad g, boolean ignoreTrigger, double deadband) {
        return Math.abs(g.left_stick_x) > deadband || Math.abs(g.left_stick_y) > deadband
                || Math.abs(g.right_stick_x) > deadband || Math.abs(g.right_stick_y) > deadband
                || g.left_trigger > deadband || (!ignoreTrigger && g.right_trigger > deadband)
                || g.a || g.b || g.x || g.y || g.left_bumper || g.right_bumper || g.dpad_up || g.dpad_down || g.dpad_left
                || g.dpad_right || g.back || g.start || g.guide || g.left_stick_button || g.right_stick_button;
    }
}

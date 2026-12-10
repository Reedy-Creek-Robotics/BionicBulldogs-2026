package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "EncoderTest")
public class EncoderTest extends OpMode {
    // / (2.75 * 2.75)
    private static final double encoderTicksPerDegree = (8192 * 2.75 * 2.75) / 360.0;
    DcMotorEx turretEncoder;

    @Override
    public void init(){
        turretEncoder = hardwareMap.get(DcMotorEx.class, "turretEncoder");
        turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretEncoder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void loop() {
        telemetry.addData("Angle(deg): ", turretEncoder.getCurrentPosition() / encoderTicksPerDegree);
        telemetry.update();
    }
}

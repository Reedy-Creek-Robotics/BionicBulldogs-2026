package org.firstinspires.ftc.teamcode.opmodes.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp
public class ShooterPower extends LinearOpMode {
    DcMotorEx shooterDriveMotor;
    double currentPower = 1;
    double currentVelocity;
    double maxVelocity = 0.0;

    double P = 0.0;
    double I = 0.0;
    double D = 0.0;
    double F = 0.0;

    @Override
    public void runOpMode() {
        shooterDriveMotor = hardwareMap.get(DcMotorEx.class, "shooterDriveMotor");
        shooterDriveMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        shooterDriveMotor.setDirection(DcMotorEx.Direction.REVERSE);
        shooterDriveMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        waitForStart();

        while (opModeIsActive()) {
            shooterDriveMotor.setPower(currentPower);
            if (gamepad1.dpadUpWasPressed()) {
                currentPower = currentPower + 0.05;
            }
            if (gamepad1.dpadDownWasPressed()) {
                currentPower = currentPower - 0.05;
            }

            currentVelocity = shooterDriveMotor.getVelocity();

            if (currentVelocity > maxVelocity) {
                maxVelocity = currentVelocity;
            }

            //values are only correct at full power
            if (maxVelocity > 10) {
                F = 32767 / maxVelocity;
                P = 0.1 * F;
                I = 0.1 * P;
                D = 0;
            }



            telemetry.addData("Current Power:", currentPower);
            telemetry.addData("Current Velocity", currentVelocity);
            telemetry.addData("Maximum Velocity", maxVelocity);
            telemetry.addData("P: ", P);
            telemetry.addData("I: ", I);
            telemetry.addData("D: ", D);
            telemetry.addData("F: ", F);
            telemetry.addLine("PIDF Values are only correct at full power");
            telemetry.update();
        }
    }
}

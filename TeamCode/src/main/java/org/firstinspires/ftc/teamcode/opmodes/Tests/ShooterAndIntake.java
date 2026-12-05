package org.firstinspires.ftc.teamcode.opmodes.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "Shooter And Intake Test")
public class ShooterAndIntake extends OpMode {
    Shooter shooter;

    public void init() {

    }

    public void loop() {
        if (gamepad1.dpadLeftWasPressed()) {

        }
        if (gamepad1.dpadRightWasPressed()) {
            kpAdjust = kpAdjust + 0.02;
        }
        if (gamepad1.xWasPressed()) {
            turret.changeAcceptableAngleError(turret.acceptableAngleError - 0.25);
        }
        if (gamepad1.bWasPressed()) {
            turret.changeAcceptableAngleError(turret.acceptableAngleError + 0.25);
        }
        if (gamepad1.yWasPressed()) {
            turret.changeFullPowerThreshold(turret.fullPowerThreshold + 5);
        }
        if (gamepad1.aWasPressed()) {
            turret.changeFullPowerThreshold(turret.fullPowerThreshold - 5);
        }
    }
}

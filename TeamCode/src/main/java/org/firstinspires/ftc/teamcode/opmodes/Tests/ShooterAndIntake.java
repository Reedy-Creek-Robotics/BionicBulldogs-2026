package org.firstinspires.ftc.teamcode.opmodes.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterGate;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.systems.BallDragging;

@TeleOp(name = "Shooter And Intake Test")
public class ShooterAndIntake extends OpMode {
    Shooter shooter;
    Intake intake;
    Transfer transfer;
    BallDragging ballDragging;
    ShooterGate shooterGate;


    public double incriment = 0.1;
    public double shooterV = 1300;

    public void init() {
        shooter = new Shooter();
        shooter.initialize(hardwareMap);

        intake = new Intake();
        intake.init(hardwareMap);

        transfer = new Transfer();
        transfer.init(hardwareMap);

        ballDragging = new BallDragging();
        ballDragging.init(intake, transfer);

        shooterGate = new ShooterGate();
        shooterGate.init(hardwareMap);
    }

    public void loop() {
        if (gamepad1.dpadUpWasPressed()) {
            shooterV = shooterV + 20;
            shooter.setVel(shooterV);
        }
        if (gamepad1.dpadDownWasPressed()) {
            shooterV = shooterV - 20;
            shooter.setVel(shooterV);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            incriment = incriment - 0.01;
        }
        if (gamepad1.dpadRightWasPressed()) {
            incriment = incriment + 0.01;
        }
        if (gamepad1.crossWasPressed()) {
            shooter.incrimentD(-incriment);
        }
        if (gamepad1.triangleWasPressed()) {
            shooter.incrimentD(incriment);
        }
        if (gamepad1.squareWasPressed()) {
            shooter.incrimentF(-incriment);
        }
        if (gamepad1.circleWasPressed()) {
            shooter.incrimentF(incriment);
        }
        if (gamepad1.leftStickButtonWasPressed()) {
            shooter.incrimentP(-incriment);
        }
        if (gamepad1.rightStickButtonWasPressed()) {
            shooter.incrimentP(incriment);
        }
        if (gamepad1.shareWasPressed()) {
            shooter.incrimentI(-incriment);
        }
        if (gamepad1.optionsWasPressed()) {
            shooter.incrimentI(incriment);
        }
        if (gamepad1.touchpadWasPressed()) {
            shooterGate.open();
        }
        if (gamepad1.leftBumperWasPressed()) {
            intake.ToggleBackward();
            transfer.ToggleModeOut();
        }
        if (gamepad1.rightBumperWasPressed()) {
            intake.ToggleForward();
            transfer.ToggleModeIn();
        }

        shooterGate.updateLoop();

        telemetry.addData("Incriment: ", incriment);
        telemetry.addData("Inake: ", intake.getIntakeState());
        telemetry.addData("Transfer: ", transfer.getState());
        telemetry.addData("Gate: ", shooterGate.getGateState());
        telemetry.addData("Requested Shooter V: ", shooterV);
        telemetry.addData("Actual Shooter V: ", shooter.getMotorVelocity());
        telemetry.addData("P: ", shooter.P);
        telemetry.addData("I: ", shooter.I);
        telemetry.addData("D: ", shooter.D);
        telemetry.addData("F: ", shooter.F);
        telemetry.update();
    }
}

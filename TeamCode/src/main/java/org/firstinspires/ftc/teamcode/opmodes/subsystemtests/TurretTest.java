package org.firstinspires.ftc.teamcode.opmodes.subsystemtests;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@Config
@TeleOp(name = "Turret Test")
public class TurretTest extends OpMode{
    Turret turret;
    Follower follower;
    PoseFactory poseFactory;
    double kpAdjust = 0;
    FtcDashboard dashboard;

    public static volatile int yaLikeJazz = 0;

    @Override
    public void init() {
        dashboard = FtcDashboard.getInstance();

        turret = new Turret();
        turret.init(hardwareMap, Turret.Team.RED);

        poseFactory = PoseFactory.degrees();

        follower = Constants.create(hardwareMap);
        follower.setPose(poseFactory.of(48+6.25, 8, 90));
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
    }

    @Override
    public void loop() {
//        if (gamepad1.dpadLeftWasPressed()) {
//            kpAdjust = kpAdjust - 0.02;
//        }
//        if (gamepad1.dpadRightWasPressed()) {
//            kpAdjust = kpAdjust + 0.02;
//        }
//        if (gamepad1.dpadUpWasPressed()) {
//            turret.setKp(turret.K_p + kpAdjust);
//        }
//        if (gamepad1.dpadDownWasPressed()) {
//            turret.setKp(turret.K_p - kpAdjust);
//        }
//        if (gamepad1.xWasPressed()) {
//            turret.changeAcceptableAngleError(turret.acceptableAngleError - 0.25);
//        }
//        if (gamepad1.bWasPressed()) {
//            turret.changeAcceptableAngleError(turret.acceptableAngleError + 0.25);
//        }
//        if (gamepad1.yWasPressed()) {
//            turret.changeFullPowerThreshold(turret.fullPowerThreshold + 5);
//        }
//        if (gamepad1.aWasPressed()) {
//            turret.changeFullPowerThreshold(turret.fullPowerThreshold - 5);
//        }

        follower.update();
        double[] updateOut = turret.updateTurret(follower.pose());


        telemetry.addData("buzz huzz: ", TurretTest.yaLikeJazz);
        telemetry.addData("Turning Power: ", updateOut[0]);
        telemetry.addData("Error(deg): ", updateOut[1]);
        telemetry.addData("Acceptable Angle Error: ", Turret.acceptableAngleError);
        telemetry.addData("Angle Goal: ", turret.angleGoal);
        telemetry.addData("Encoder Angle(deg): ", turret.getAngle());
        telemetry.addData("Aim Side: ", turret.hiveSide);
        telemetry.addData("K_p: ", Turret.K_p);
        telemetry.addData("K_p Adjust: ", kpAdjust);
        telemetry.addData("Full Power Threshold: ", Turret.fullPowerThreshold);
        telemetry.addData("Min Pow: ", Turret.minPowerThreshold);
        telemetry.update();
    }
}
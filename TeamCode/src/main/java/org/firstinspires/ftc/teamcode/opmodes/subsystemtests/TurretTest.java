package org.firstinspires.ftc.teamcode.opmodes.subsystemtests;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@Configurable
@TeleOp(name = "Turret Test")
public class TurretTest extends OpMode{
    Turret turret;
    Follower follower;
    PoseFactory poseFactory;
    double kpAdjust = 0;
    FtcDashboard dashboard;
    public TelemetryManager panelsTelemetry;


    @Override
    public void init() {
        dashboard = FtcDashboard.getInstance();

        turret = new Turret();
        turret.init(hardwareMap, Turret.Team.RED, telemetry);

        poseFactory = PoseFactory.degrees();

        follower = Constants.create(hardwareMap);
        follower.setPose(poseFactory.of(48+6.25, 8, 90));

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.debug("initialized");
        panelsTelemetry.update(telemetry);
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

        panelsTelemetry.debug("Turning Power: ", updateOut[0]);
        panelsTelemetry.debug("Error(deg): ", updateOut[1]);
        panelsTelemetry.debug("Angle Goal: ", turret.angleGoal);
        panelsTelemetry.debug("Encoder Angle(deg): ", turret.getAngle());
        panelsTelemetry.debug("K_p: ", Turret.K_p);
        panelsTelemetry.addData("Turning Power: ", updateOut[0]);
        panelsTelemetry.addData("Error(deg): ", updateOut[1]);
        panelsTelemetry.addData("Acceptable Angle Error: ", Turret.acceptableAngleError);
        panelsTelemetry.addData("Angle Goal: ", turret.angleGoal);
        panelsTelemetry.addData("Encoder Angle(deg): ", turret.getAngle());
        panelsTelemetry.addData("Aim Side: ", turret.hiveSide);
        panelsTelemetry.addData("K_p: ", Turret.K_p);
        panelsTelemetry.addData("Full Power Threshold: ", Turret.fullPowerThreshold);
        panelsTelemetry.addData("Min Pow: ", Turret.minPowerThreshold);
        panelsTelemetry.update(telemetry);
    }
}
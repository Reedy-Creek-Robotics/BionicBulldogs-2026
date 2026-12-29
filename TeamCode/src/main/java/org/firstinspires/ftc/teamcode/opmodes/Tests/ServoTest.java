package org.firstinspires.ftc.teamcode.opmodes.Tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "ServoTest")
public class ServoTest  extends OpMode{
//    private CRServo turretServoTwo;
//    private CRServo turretServoOne;
    public Turret turret;
    public Follower follower;
    public PoseFactory poseFactory;
    public double aimAngle = 0;
    public double aimIncrement = 5;

    @Override
    public void init() {
//        turretServoTwo = hardwareMap.get(CRServo.class, "turretServoTwo");
//        turretServoTwo.setDirection(CRServo.Direction.REVERSE);
//        turretServoOne = hardwareMap.get(CRServo.class, "turretServoOne");
//        turretServoOne.setDirection(CRServo.Direction.REVERSE);
        poseFactory = PoseFactory.degrees();
        turret = new Turret();
        turret.init(hardwareMap, Turret.Team.RED, telemetry);
        follower = Constants.create(hardwareMap);
        follower.setPose(poseFactory.of(48+6.25, 8, 90));
    }

    @Override
    public void loop(){
        follower.update();

        if (gamepad1.dpadLeftWasPressed()) {
            aimAngle = aimAngle - aimIncrement;
        }
        if (gamepad1.dpadRightWasPressed()) {
            aimAngle = aimAngle + aimIncrement;
        }
        if (gamepad1.dpadUpWasPressed()) {
            aimIncrement = aimIncrement + 1;
        }
        if (gamepad1.dpadDownWasPressed()) {
            aimIncrement = aimIncrement - 1;
        }

        turret.overwriteAngleGoal(aimAngle);
        double[] updateOut = turret.updateTurret(follower.pose());

        telemetry.addData("Turning Power: ", updateOut[0]);
        telemetry.addData("Error(deg): ", updateOut[1]);
        telemetry.addData("Acceptable Error: ", 6.017);
        telemetry.addData("Angle Goal: ", aimAngle);
        telemetry.addData("Encoder Angle(deg): ", turret.getAngle());
        telemetry.addData("Aim Increment: ", aimIncrement);
        telemetry.update();

//        turretServoOne.setPower(0.5);
//        turretServoTwo.setPower(0.5);
    }
}
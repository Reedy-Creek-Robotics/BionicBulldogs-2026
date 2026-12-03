package org.firstinspires.ftc.teamcode.opmodes.subsystemtests;

import static org.firstinspires.ftc.teamcode.subsystems.Turret.fullPowerThreshold;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.FieldPoints;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.concurrent.TimeUnit;

@TeleOp(name = "Turret Test")
public class TurretTest extends LinearOpMode {
    public Turret turret;
    Follower follower;
    PoseFactory poseFactory;
    Pose goalPose;
    double angleGoal = 0;
    public final int goalAdjust = 20;
    private CRServo turretServoOne;
    private CRServo turretServoTwo;
    private ElapsedTime elapsedTime;

    @Override
    public void runOpMode() throws InterruptedException {
        elapsedTime = new ElapsedTime();

        turretServoOne = hardwareMap.get(CRServo.class, "turretServoOne");
//        turretServoTwo = hardwareMap.get(CRServo.class, "turretServoTwo");

        waitForStart();
        elapsedTime.reset();
        turretServoOne.setPower(0.5);

        while( opModeIsActive() ) {
            if( elapsedTime.seconds() > 0.5 ) {
                turretServoOne.setPower(0);
            }
        }
    }
}

package org.firstinspires.ftc.teamcode.opmodes.subsystemtests;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AprilTag;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

@TeleOp(name = "ApriltagMoveingTest")
public class ApriltagMoveingTest extends OpMode {
        AprilTag apriltagSub = new AprilTag();
        AprilTag.Hive hiveState = AprilTag.Hive.None;
        Follower follower;
        PoseFactory poseFactory = PoseFactory.degrees();
        Drivetrain drivetrain;


        @Override
        public void init() {
            drivetrain = new Drivetrain();
            drivetrain.init(hardwareMap);
            //april
            apriltagSub.init(AprilTag.Teams.BLUE, hardwareMap, telemetry);
            follower = Constants.create(hardwareMap);
            follower.setPose(poseFactory.of(7.5,6.1,90));
        }



        @Override
        public void loop() {
            follower.update();
            double leftStickX = -gamepad1.left_stick_x;
            double leftStickY = -gamepad1.left_stick_y;
            double rightStickX = gamepad1.right_stick_x;

            drivetrain.driveFieldRelative(leftStickX, leftStickY, rightStickX);
            telemetry.addData("y",follower.pose().y());
            apriltagSub.hiveGoal(follower.pose().y());
            telemetry.addData("hive" ,apriltagSub.hiveState);
            telemetry.update();
        }
    }

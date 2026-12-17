package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Log;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class Drivetrain {
    public DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
//    public IMU imu;
    public GoBildaPinpointDriver pinpoint;
    public double angleAdjustment;

    public void init(HardwareMap hwMap){
        frontLeftMotor = hwMap.get(DcMotor.class, "front_left_motor");
        backLeftMotor = hwMap.get(DcMotor.class, "back_left_motor");
        frontRightMotor = hwMap.get(DcMotor.class, "front_right_motor");
        backRightMotor = hwMap.get(DcMotor.class, "back_right_motor");

        DcMotor.ZeroPowerBehavior breakBehavior = DcMotor.ZeroPowerBehavior.BRAKE;
        frontLeftMotor.setZeroPowerBehavior(breakBehavior);
        frontLeftMotor.setPower(0.0);
        backLeftMotor.setZeroPowerBehavior(breakBehavior);
        backLeftMotor.setPower(0.0);
        frontRightMotor.setZeroPowerBehavior(breakBehavior);
        frontRightMotor.setPower(0.0);
        backRightMotor.setZeroPowerBehavior(breakBehavior);
        backRightMotor.setPower(0.0);

        angleAdjustment = 90.0;

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

//        imu = hwMap.get(IMU.class, "imu");

//        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot(
//                RevHubOrientationOnRobot.LogoFacingDirection.UP,
//                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
//        );

//        imu.initialize(new IMU.Parameters(RevOrientation));
//        imu.resetYaw();
        pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.resetPosAndIMU();
    }

    public void drive(double forward, double strafe, double rotate ) {
        drive(forward, strafe, rotate, 1);
    }

    public void drive(double forward, double strafe, double rotate, double maxSpeed) {
        double frontLeftPower = forward + strafe + rotate;
        double backLeftPower = forward - strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backRightPower = forward + strafe - rotate;

        double maxPower = 1.0;
        //double maxSpeed = 1.0;

        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        frontLeftMotor.setPower(maxSpeed * (frontLeftPower / maxPower));
        backLeftMotor.setPower(maxSpeed * (backLeftPower / maxPower));
        frontRightMotor.setPower(maxSpeed * (frontRightPower / maxPower));
        backRightMotor.setPower(maxSpeed * (backRightPower / maxPower));
    }

    public void resetPinpoint(){
        pinpoint.resetPosAndIMU();
    }

    public Double getPinpointHeading(){
        pinpoint.update();
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    public void setPinpointHeading(double givenHeading){
        //pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0.0, 0.0, AngleUnit.DEGREES, givenHeading));
        pinpoint.setHeading(givenHeading, AngleUnit.DEGREES);
        Log.d("Thing Happened", "pinpoint heading was set");
    }

    public void driveFieldRelative(double forward, double strafe, double rotate){
        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);
        pinpoint.update();
        double currentHeading = pinpoint.getHeading(AngleUnit.RADIANS); //- angleAdjustment;
//        double currentHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        theta = AngleUnit.normalizeRadians(theta - currentHeading + Math.toRadians(angleAdjustment));

        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);

        drive(newForward, newStrafe, rotate);
    }

    public void setAngleAdjustment(double newAdjust) {
        //angleAdjustment = newAdjust;
    }
}

package org.firstinspires.ftc.teamcode.subsystems;


import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedroPathing.FieldPoints;

public class Turret {
    DcMotorEx turretEncoder;

    public double K_p = 1;
    private static final int acceptableAngleError = 2;
    public static final int fullPowerThreshold = 3000;
    public double angleGoal = 0;
    private static final double encoderTicksPerDegree = (8192 / (2.75 * 2.75)) / 360.0;

    private static final int aimSwapThreshold = 14;
    public HiveSides hiveSide = HiveSides.AUDIENCE;
    private Pose[] aimPoses = new Pose[2];
    private CRServo turretServoOne;
    private CRServo turretServoTwo;

    public enum HiveSides {
        AUDIENCE,
        SCORING
    }

    public enum Team {
        RED,
        BLUE
    }

    public void init(HardwareMap hardwareMap, Team team) {
        turretServoOne = hardwareMap.get(CRServo.class, "turretServoOne");
        turretServoTwo = hardwareMap.get(CRServo.class, "turretServoTwo");
        turretServoOne.setDirection(CRServo.Direction.REVERSE);
        turretServoTwo.setDirection(CRServo.Direction.REVERSE);

        turretEncoder = hardwareMap.get(DcMotorEx.class, "turretEncoder");
        turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretEncoder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        if (team == Team.RED) {
            aimPoses[0] = FieldPoints.HivePositions.redUp;
            aimPoses[1] = FieldPoints.HivePositions.redDown;
        } else {
            aimPoses[0] = FieldPoints.HivePositions.blueDown;
            aimPoses[1] = FieldPoints.HivePositions.blueUp;
        }
    }

    public void updateAimSide(Pose botPose) {
        if (hiveSide == HiveSides.SCORING) {
            if (botPose.y() < (72 - aimSwapThreshold)) {
                hiveSide = HiveSides.AUDIENCE;
            }
        } else {
            if (botPose.y() > (72 + aimSwapThreshold)) {
                hiveSide = HiveSides.SCORING;
            }
        }
    }

    public void moveServos(double power) {
        turretServoOne.setPower(power);
        turretServoTwo.setPower(power);
//        turretEncoder.setPower(power);
    }

    public void setAngleGoalFieldRelative(Pose botPose, Pose aimGoal){
        double fieldAngleToTarget = findAngle(botPose, aimGoal);
        double relativeAngleRad = fieldAngleToTarget - (botPose.heading() - Math.PI);

        // Normalizing to -pi, pi
        relativeAngleRad = Math.atan2(
                Math.sin(relativeAngleRad),
                Math.cos(relativeAngleRad)
        );

        double currentAngleDeg = turretEncoder.getCurrentPosition() / encoderTicksPerDegree;
        double desiredAngleDeg = Math.toDegrees(-relativeAngleRad);
        double deltaDeg = desiredAngleDeg - currentAngleDeg;

        deltaDeg = ((deltaDeg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
//        angleGoal = currentAngleDeg + deltaDeg;

        angleGoal = Math.toDegrees(-relativeAngleRad);
    }

    public void setAngleGoalBotRelative() {
        angleGoal = Math.toDegrees(0);
    }

    public Double findAngle(Pose botPose, Pose aimGoal){
        double botRelativeX = aimGoal.x() - botPose.x();
        double botRelativeY = aimGoal.y() - botPose.y();
        double aimAngle = Math.atan2(botRelativeY, botRelativeX);
        return aimAngle;
    }

    public boolean updateTurret(Pose botPose) {
        boolean retVal = false;
        updateAimSide(botPose);
        setAngleGoalFieldRelative(botPose, aimPoses[hiveSide.ordinal()]);

        // in ticks
        double error = getError();

        if ((acceptableAngleError * encoderTicksPerDegree) < Math.abs(error)) {
            double power = error * K_p;
            double adjustedPower;
            if(Math.abs(power) >= fullPowerThreshold){
                adjustedPower = Math.abs(power) / power;
                retVal = true;
            } else {
                adjustedPower = power / fullPowerThreshold;
                retVal = false;
            }
            moveServos(adjustedPower);
        } else {moveServos(0);}
        return retVal;
    }

/*    if ((acceptableAngleError * encoderTicksPerDegree) < Math.abs(error)) {
        double power = error * K_p;
        double ajustedPwr =
        if(Math.abs(power) > fullPowerThreshold){
            power = Math.abs(power) / power;
        } else {
            power = power / fullPowerThreshold;
        }
        moveServos(power);
    } else {moveServos(0);}
}*/

    public void setKp(double newKp) {
        K_p = newKp;
    }
    public double getError(){
        return (int) Math.round(angleGoal * encoderTicksPerDegree) - turretEncoder.getCurrentPosition();
    }
    public double getEncoderPos() {
        return turretEncoder.getCurrentPosition();
    }
}

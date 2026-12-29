package org.firstinspires.ftc.teamcode.subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.FieldPoints;

@Configurable
public class Turret {
    public DcMotorEx turretEncoder;

    public static double K_p = 1;
    public static double acceptableAngleError = 2;
    public static double fullPowerThreshold = 100;
    public static double minPowerThreshold = 0.12;
    public static double servoZeroPower = -0.15;
    public static double angleFromZeroToForward = 11.6783;
    public double angleGoal = 0;
    public static final double encoderTicksPerDegree = 0 - ((8192.0 * (110.0 / 28.0)) / 360.0);

    public static int aimSwapThreshold = 2;
    public HiveSides hiveSide = HiveSides.AUDIENCE;
    private Pose[] aimPoses = new Pose[2];
    private CRServo turretServoOne;
    private CRServo turretServoTwo;

    private DigitalChannel turretZero;

    public enum HiveSides {
        AUDIENCE,
        SCORING
    }

    public enum Team {
        RED,
        BLUE
    }

    public void init(HardwareMap hardwareMap, Team team, Telemetry telemetry) {
        turretServoOne = hardwareMap.get(CRServo.class, "turretServoOne");
        turretServoTwo = hardwareMap.get(CRServo.class, "turretServoTwo");
        turretServoOne.setDirection(CRServo.Direction.REVERSE);
        turretServoTwo.setDirection(CRServo.Direction.REVERSE);

        turretEncoder = hardwareMap.get(DcMotorEx.class, "turretEncoder");
        if (BlackBoard.blackboardWasSet) {
            turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turretEncoder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } else {
            turretZero = hardwareMap.get(DigitalChannel.class,"turretZero");
            turretZero.setMode(DigitalChannel.Mode.INPUT);
            telemetry.addLine("Turret zeroing");
            telemetry.update();
            findZero();
            telemetry.clear();
            telemetry.addLine("Turret zeroing done");
            telemetry.update();
        }


        if (team == Team.RED) {
            aimPoses[0] = FieldPoints.HivePositions.redUp;
            aimPoses[1] = FieldPoints.HivePositions.redDown;
        } else {
            aimPoses[0] = FieldPoints.HivePositions.blueDown;
            aimPoses[1] = FieldPoints.HivePositions.blueUp;
        }
    }

    public void findZero() {
        moveServos(servoZeroPower);
        while (turretZero.getState()) {}
        moveServos(0.0);
        ElapsedTime elapsedTime = new ElapsedTime();

        while (elapsedTime.milliseconds() < 250) {}

        turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretEncoder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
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
        double relativeAngleRad = fieldAngleToTarget - (botPose.heading());
        // Normalizing to -pi, pi
        relativeAngleRad = Math.atan2(
                Math.sin(relativeAngleRad),
                Math.cos(relativeAngleRad)
        );

        double currentAngleDeg = turretEncoder.getCurrentPosition() / encoderTicksPerDegree;
        double desiredAngleDeg = Math.toDegrees(relativeAngleRad);
        double deltaDeg = desiredAngleDeg - currentAngleDeg;

        deltaDeg = ((deltaDeg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        angleGoal = currentAngleDeg + deltaDeg + angleFromZeroToForward;

        // angleGoal = Math.toDegrees(angleGoal);
    }

    // Takes degrees from -180 to 180
    public void overwriteAngleGoal(double givenAngleGoal) {
        angleGoal = givenAngleGoal + angleFromZeroToForward;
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

    public double[] updateTurret(Pose botPose) {
        updateAimSide(botPose);
        setAngleGoalFieldRelative(botPose, aimPoses[hiveSide.ordinal()]);

        // in ticks
        double error = getError();

        // acceptable angle error in ticks < |error|
        if (acceptableAngleError < Math.abs(error)) {
            // error * adjustment ratio
            double power = error * K_p;
            double adjustedPower;
            // if less than full power threshold
            if(Math.abs(power) >= fullPowerThreshold){
                adjustedPower = Math.abs(power) / power;
            } else {
                adjustedPower = power / fullPowerThreshold;
            }
            if (Math.abs(adjustedPower) < minPowerThreshold) {
                adjustedPower = minPowerThreshold * (Math.abs(power) / power);
            }
            moveServos(adjustedPower);
            return new double[]{adjustedPower, error};
        } else {
            moveServos(0);
            return new double[]{0.0, error};
        }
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
        // (where were going as degrees -> angle were going as ticks per degrees) - current angle as ticks
//        return (int) Math.round(angleGoal - (turretEncoder.getCurrentPosition() / encoderTicksPerDegree));
        return(angleGoal - getAngle());
    }
    public double getEncoderPos() {
        return turretEncoder.getCurrentPosition();
    }

    public double getAngle() {
        return turretEncoder.getCurrentPosition() / encoderTicksPerDegree;
    }

    public void changeAcceptableAngleError(double newError) {
        acceptableAngleError = newError;
    }

    public void changeFullPowerThreshold(double newThresh) {
        fullPowerThreshold = newThresh;
    }
}

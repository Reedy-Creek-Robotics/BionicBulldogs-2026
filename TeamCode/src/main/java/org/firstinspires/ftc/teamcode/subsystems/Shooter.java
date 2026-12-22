package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.RobotLog;

@Configurable
public class Shooter {
    public DcMotorEx shooterDriveMotor;
    public static double P = 400;
    public static double I = 0.1122;
    public static double D = 0;
    public static double F = 11.2216;

    public void initialize(HardwareMap hwMap){
        shooterDriveMotor = hwMap.get(DcMotorEx.class, "shooterDriveMotor");
        shooterDriveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterDriveMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterDriveMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterDriveMotor.setVelocity(0.0);
        PIDFCoefficients velocityPIDF = shooterDriveMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        RobotLog.ii("shooterOrSomething", velocityPIDF.toString());
        shooterDriveMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P,I,D,F));
    }
    public void incrimentP(double add) {
        P = P + add;
    }
    public void incrimentI(double add) {
        I = I + add;
    }
    public void incrimentD(double add) {
        D = D + add;
    }
    public void incrimentF(double add) {
        F = F + add;
    }
    public void setVel(double requestedVel){
        shooterDriveMotor.setVelocity(requestedVel);
    }

    public void setPwr(double requestedPwr) { shooterDriveMotor.setPower(requestedPwr);}

    public double getMotorVelocity(){
        return shooterDriveMotor.getVelocity();
    }

    public PIDFCoefficients getPIDF() {
        return shooterDriveMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }
}

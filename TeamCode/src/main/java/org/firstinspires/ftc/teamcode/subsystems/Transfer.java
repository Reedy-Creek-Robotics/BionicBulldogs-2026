package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {

    public enum TransferStates{
        INTAKE,
        OUTTAKE,
        STOP
    }

    TransferStates currentState;
    public DcMotorEx transferMotor;
    public boolean allowSetIn;
    public void init(HardwareMap hardwareMap){
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setPower(0.0);
        currentState = TransferStates.STOP;
        allowSetIn = true;
    }

    public void setModeIn(){
        transferMotor.setPower(1);
        currentState = TransferStates.INTAKE;
    }

    public void setModeOut(){
        transferMotor.setPower(-1);
        currentState = TransferStates.OUTTAKE;
    }

    public void setModeStop(){
        transferMotor.setPower(0);
        currentState = TransferStates.STOP;
    }

    public TransferStates getState(){
        return currentState;
    }

    public void ToggleModeIn(){
        if (currentState == TransferStates.INTAKE){
            setModeStop();
        }
        else{
            setModeIn();
        }
    }

    public void ToggleModeOut(){
        if (currentState == TransferStates.OUTTAKE){
            setModeStop();
        }
        else{
            setModeOut();
        }
    }

    public void setAllowSetIn(boolean newState) {
        allowSetIn = newState;
    }
}

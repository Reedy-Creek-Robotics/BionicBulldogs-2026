package org.firstinspires.ftc.teamcode.subsystems;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;


public class FlowerRobber {
    public enum RobberStates{
        up,
        down
    }
    RobberStates Robberstate;
    public Servo robberLeft;
    public Servo robberRight;

    public void init(HardwareMap hardwareMap){
        robberLeft = hardwareMap.get(Servo.class, "robberLeft");
        robberRight = hardwareMap.get(Servo.class, "robberRight");
        Robberstate = RobberStates.up;
        robberLeft.setPosition(0.45);
        robberRight.setPosition(0.0);
    }

    public void setUP(){
        robberLeft.setPosition(0.45);
        robberRight.setPosition(0.0);
        Robberstate = RobberStates.up;

    }
    public void setDOWN(){
        robberLeft.setPosition(0.0);
        robberRight.setPosition(0.45);
        Robberstate = RobberStates.down;
    }
    public void toggleState(){
        if (Robberstate == RobberStates.up){
            setDOWN();
        } else{
            setUP();
        }
    }

    public double getLeftServoPosition(){
        return robberLeft.getPosition();
    }

    public double getRightServoPosition(){
        return robberRight.getPosition();
    }

    public RobberStates getState(){
        return Robberstate;
    }
}

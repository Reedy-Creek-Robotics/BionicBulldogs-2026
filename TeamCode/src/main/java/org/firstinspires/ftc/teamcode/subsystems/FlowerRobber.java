package org.firstinspires.ftc.teamcode.subsystems;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
public class FlowerRobber {
    public enum RobberStates{
        up,
        down
    }
    RobberStates Robberstate;
    public Servo robberLeft;
    public Servo robberRight;

    public static double leftUp = 1.0;
    public static double leftDown = 0.595;
    public static double rightUp = 0.0;
    public static double rightDown = 0.405;

    public void init(HardwareMap hardwareMap){
        robberLeft = hardwareMap.get(Servo.class, "robberLeft");
        robberRight = hardwareMap.get(Servo.class, "robberRight");
        Robberstate = RobberStates.up;
        robberLeft.setPosition(leftUp);
        robberRight.setPosition(rightUp);
    }

    public void setUP() {
        robberLeft.setPosition(leftUp);
        robberRight.setPosition(rightUp);
        Robberstate = RobberStates.up;
    }

    public void setDOWN(){
        robberLeft.setPosition(leftDown);
        robberRight.setPosition(rightDown);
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

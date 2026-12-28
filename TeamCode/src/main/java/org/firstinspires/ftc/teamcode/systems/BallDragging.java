package org.firstinspires.ftc.teamcode.systems;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

@Deprecated
public class BallDragging {
    Intake intake;
    Transfer transfer;
    public void init(Intake intakeIn, Transfer transferIn){
        intake = intakeIn;
        transfer = transferIn;
    }

    public void fullIntakeIn(){
        intake.setFORWARD();
        transfer.setModeIn();
    }

    public void fullIntakeOut(){
        intake.setBACKWARD();
        transfer.setModeOut();
    }

    public void fullIntakeStop(){
        intake.setSTOP();
        transfer.setModeStop();
    }

    public void fullIntakeOutToggle() {
        if(intake.getIntakeState() == Intake.IntakeStates.BACKWARD) {
            fullIntakeStop();
        } else {
            fullIntakeOut();
        }
    }

    public void fullIntakeInToggle() {
        if(intake.getIntakeState() == Intake.IntakeStates.FORWARD) {
            fullIntakeStop();
        } else {
            fullIntakeIn();
        }
    }
}
package org.firstinspires.ftc.teamcode.systems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.BeamBrake;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

@Configurable
public class FullIntakeHandler {
    /*
    This class is used to easily handle the intake and transfer in TeliOp while considering the beam break.
     */

    public Intake intake;
    public Transfer transfer;
    // Used to track how long we have been outakeing for.
    public ElapsedTime fullEjectTimeTracker;
    // Decides if the eject time should be checked
    public boolean checkEjectTime;
    // Time that needs to pass for the bot to reset the ball count
    public static double fullEjectTime = 0.25; // (In seconds)
    // Holds if the timer for outtaking has been set so it is not reset every loop
    public boolean timerSet;

    public void init(Intake intakeIn, Transfer transferIn) {
        intake = intakeIn;
        transfer = transferIn;
        fullEjectTimeTracker = new ElapsedTime();
        checkEjectTime = false;
        timerSet = false;
    }

    public void loop(boolean leftBumper, boolean rightBumper, BeamBrake beamBrake) {
        if (beamBrake.ballCount >= 1 && beamBrake.firstBallSet()) {
            if (transfer.allowSetIn) {
                transfer.setAllowSetIn(false);
                transfer.setModeStop();
            }
        } else if (!transfer.allowSetIn) {
            transfer.setAllowSetIn(true);
            if (intake.getIntakeState() == Intake.IntakeStates.FORWARD) {
                transfer.setModeIn();
            } else {
                transfer.setModeStop();
            }
        }

        if (leftBumper) {
            intake.ToggleBackward();
        }
        if (rightBumper) {
            intake.ToggleForward();
        }
        if (intake.getIntakeState() == Intake.IntakeStates.BACKWARD) {
            transfer.setModeOut();
            if (!timerSet) {
                fullEjectTimeTracker.reset();
                checkEjectTime = true;
                timerSet = true;
            }
        } else if (intake.getIntakeState() == Intake.IntakeStates.STOP) {
            transfer.setModeStop();
            checkEjectTime = false;
            timerSet = false;
        } else if (beamBrake.firstBallSet() && !transfer.allowSetIn) {
            transfer.setModeStop();
            checkEjectTime = false;
            timerSet = false;
        } else {
            transfer.setModeIn();
            checkEjectTime = false;
            timerSet = false;
        }

        if (checkEjectTime && (fullEjectTimeTracker.seconds() >= fullEjectTime)) {
            beamBrake.resetBalls();
            checkEjectTime = false;
            timerSet = false;
        }
    }
}

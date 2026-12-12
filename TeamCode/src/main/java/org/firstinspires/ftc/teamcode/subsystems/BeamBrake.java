package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
public class BeamBrake {
    /**
     * *********************************************************************************
     * *   _____       _        _     _                 _                              *
     * *  |  ___|_ __ (_)  ___ | | __(_) _ __    __ _  | |     __ _  ____ __ _  _ __   *
     * *  | |_  | '__|| | / __|| |/ /| || '_ \  / _` | | |    / _` ||_  // _` || '__|  *
     * *  |  _| | |   | || (__ |   < | || | | || (_| | | |___| (_| | / /| (_| || |     *
     * *  |_|__ |_|   |_| \___||_|\_\|_||_| |_| \__, | |_____|\__,_|/___|\__,_||_|     *
     * *  | __ )   ___   __ _  _ __ ___   ___   |___/                                  *
     * *  |  _ \  / _ \ / _` || '_ ` _ \ / __|                                         *
     * *  | |_) ||  __/| (_| || | | | | |\__ \                                         *
     * *  |____/  \___| \__,_||_| |_| |_||___/                                         *
     * *                                                                               *
     * *********************************************************************************
     ################################+ ########################################
     #######+########################  ########################################
     ################################  +#######################################
     ################################-. #######################################
     ###############################.+  #######################################
     ############################### -  #######################################
     #############################+.-...- ..   ################################
     ##########################  -   -+ -.--      ++++##+######################
     #######################   -     #   +-++-       ++########################
     ####################### -            .+-          +#######################
     ######################+    .        -###++     +##.#######################
     ###################+        +#     #-#-######.++++++######################
     ################## -     --+#-+ ######++++++++++++++######################
     ##################      .+++++-.- .--------.---###########################
     ##################+# . .### --...----------.-.-..#########################
     ###################-# +##+.-++####+-------+###++-.########################
     ####################++ .+..-.  .-###+#+###+-.   ....-#####################
     #################### -...........----------........-+#####################
     #################++#####-----..-------------------+###  ##################
     #############+####++---------------------------------++## ################
     ######## +###+++-++++####+---------------------++++---++++## #############
     ####-##++++++++##############+-++--++--++++######++++++-+++++# ###########
     +#++++++##############################################+++++++++# #########
     ###########################################################++++++#.#######
     ###############################################################++++# #####
     ##################################################################++## ###
     */

    public DigitalChannel beamBreak;
    public ElapsedTime elapsedTime;

    // Stores the state the beam break was in on the previous update loop. Used for edge detection
    public boolean lastState;
    // Used to ... count balls (WOW OH MY)
    public int ballCount = 0;
    // Time waited between when the first ball is detected and when the transfer stops
    public static double firstBallWaitTime = 300; // (In ms)

    public void init(HardwareMap hardwareMap) {
        beamBreak = hardwareMap.get(DigitalChannel.class, "beamBreak");
        beamBreak.setMode(DigitalChannel.Mode.INPUT);
        lastState = beamBreak.getState();
        elapsedTime = new ElapsedTime();
    }

    public boolean loop(boolean countDown) {
        // Storing the current state of the beam break
        boolean currentState = beamBreak.getState();

        // If a ball is detected and there was not one detected last update. Does edge detection
        if (!lastState && currentState) {
            // Checking if the bot should de-increment (used for outtake)
            if (countDown) {
                ballCount = ballCount - 1;
            } else {
                ballCount = ballCount + 1;
            }

            // If this detection is of the first ball than reset the timer so the timer can be used for turning off the transfer.
            if (ballCount == 1) {
                elapsedTime.reset();
            }
        }
        // Updating the last state to prep for the next loop
        lastState = currentState;
        // Returning for telemetry.
        return currentState;
    }

    public void resetBalls() {
        ballCount = 0;
    }

    // Checks if the transfer should be turned off and returns the answer
    public boolean firstBallSet() {
        return elapsedTime.milliseconds() >= firstBallWaitTime;
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import android.security.identity.EphemeralPublicKeyNotFoundException;

public class BlackBoard {
    public static double xPos = 0.0;
    public static double yPos = 0.0;
    public static double botHeading = 0.0;

    public static void setPos (double x, double y, double head) {
        xPos = x;
        yPos = y;
        botHeading = head;
    }

}

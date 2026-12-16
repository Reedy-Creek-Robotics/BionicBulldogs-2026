package org.firstinspires.ftc.teamcode.subsystems;

import android.security.identity.EphemeralPublicKeyNotFoundException;

public class BlackBoard {
    public static double xPos = 45.0;
    public static double yPos = 45.0;
    public static double botHeading = 45.0;

    public static void setPos (double x, double y, double head) {
        if (!Double.isNaN(x) && !Double.isNaN(y) && !Double.isNaN(head)) {
            xPos = x;
            yPos = y;
            botHeading = head;
        }
    }

}

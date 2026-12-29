package org.firstinspires.ftc.teamcode.subsystems;

public class BlackBoard {
    public static boolean blackboardWasSet = false;
    public static double xPos = 0.0;
    public static double yPos = 0.0;
    public static double botHeading = 0.0;
    public static double turretAngle = 0.0;

    public static boolean isRed = true;

    public static void setPos (double x, double y, double head) {
        if (!Double.isNaN(x) && !Double.isNaN(y) && !Double.isNaN(head)) {
            if (isRed) {
                xPos = x;
                yPos = y;
                botHeading = head;
            } else {
                xPos = 144 - x;
                yPos = 144 - y;
                botHeading = head + 180;
            }
        }
    }

    public static void setIsRed(boolean color) {
        if(color) {
            isRed = true;
        } else {
            isRed = false;
        }
    }

}

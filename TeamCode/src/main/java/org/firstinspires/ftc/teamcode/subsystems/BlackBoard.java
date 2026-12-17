package org.firstinspires.ftc.teamcode.subsystems;

public class BlackBoard {
    public static double xPos = 45.0;
    public static double yPos = 45.0;
    public static double botHeading = 45.0;

    public static boolean isRed = true;

    public static void setPos (double x, double y, double head) {
        if (!Double.isNaN(x) && !Double.isNaN(y) && !Double.isNaN(head)) {
            xPos = x;
            yPos = y;
            if (isRed) {
                botHeading = head;
            } else {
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

package org.firstinspires.ftc.teamcode.navmodel;

import com.qualcomm.robotcore.hardware.Gamepad;

public final class Buttons {
    public static final int CROSS = 1, CIRCLE = 2, SQUARE = 4, TRIANGLE = 8, L1 = 16, R1 = 32,
            UP = 64, DOWN = 128, LEFT = 256, RIGHT = 512,
            OPTIONS = 1024, SHARE = 2048, L3 = 4096, R3 = 8192, PS = 16384, TOUCHPAD = 32768;

    private int now, prev;
    private boolean primed;

    public void update(Gamepad g) {
        prev = now;
        now = NavHardware.buttonMask(g);
        if (!primed) {
            prev = now;
            primed = true;
        }
    }

    public boolean held(int button) { return (now & button) != 0; }

    public boolean tap(int button) { return (now & button) != 0 && (prev & button) == 0; }

    public int step(int plus, int minus) { return (tap(plus) ? 1 : 0) - (tap(minus) ? 1 : 0); }
}

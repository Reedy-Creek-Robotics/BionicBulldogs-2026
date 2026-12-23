package org.firstinspires.ftc.teamcode.bizarre;

public final class HoldDrive {

    public static final double HOLD_P = 0.499;
    public static final double HOLD_D = 0.0403;
    public static final double HOLD_I = 0.849;
    public static final double HOLD_TURN_P = 1.13;
    public static final double HOLD_TURN_D = 0.0565;
    public static final double HOLD_TURN_I = 1.92;
    public static final double HOLD_SOFT_IN = 1.46;
    public static final double HOLD_MAX = 0.604;

    public static final double BUILD_UP_MAX = 0.3, BUILD_UP_S = 1.5, FORGET_S = 0.3;
    public static final double FAR_IN = 6.0, FAR_RAD = 0.5, PUSHED = 2.0, PUSHED_YAW = 0.2;
    public static final double BACK_IN = 1.0, BACK_RAD = 0.07;
    public static final double REST_IN = 0.12, REST_RAD = 0.03, REST_SPEED = 1.0, REST_YAW = 0.1, REST_POWER = 0.05;
    public static final double SLOW_LOOP_S = 0.04;
    public static final int SWINGS = 6;
    public static final double SWING_S = 0.15, SWING_POWER = 0.08, CALMER = 0.7, CALMEST = 0.2;

    private double firmness = 1.0, calm = 1.0, bx, by, bt, loop = ModelDrive.CONTROL_DT;
    private long last;
    private boolean far, resting;
    private final int[] swings = new int[3];
    private final double[] side = new double[3], since = new double[3];
    private final double[] out = new double[3];

    public void setFirmness(double f) {
        if (Double.isNaN(f)) return;
        firmness = Math.max(0.1, Math.min(2.0, f));
        calm = 1.0;
    }

    public double firmness() { return firmness * calm; }

    public void start() {
        far = false;
        loop = ModelDrive.CONTROL_DT;
        pause();
    }

    public void pause() {
        bx = by = bt = 0.0;
        last = 0;
        resting = false;
    }

    public double[] update(double dx, double dy, double dh, double heading, double vx, double vy, double omega, double maxPower) {
        dh = Math.atan2(Math.sin(dh), Math.cos(dh));
        double d = Math.hypot(dx, dy), turn = Math.abs(dh);
        boolean pushed = dx * vx + dy * vy < -PUSHED * d || dh * omega < -PUSHED_YAW * turn;
        if (far ? d < BACK_IN && turn < BACK_RAD : !pushed && (d > FAR_IN || turn > FAR_RAD)) {
            far = !far;
            pause();
        }
        if (far) return null;
        long now = System.nanoTime();
        double dt = last == 0 ? 0.0 : Math.min((now - last) * 1e-9, 0.1);
        last = now;
        if (dt > 0) loop += 0.1 * (dt - loop);
        double slow = Math.min(1.0, SLOW_LOOP_S / loop), k = firmness * calm * slow * slow, kd = Math.min(k, Math.sqrt(k));
        double wide = resting ? 1.5 : 1.0;    
        boolean still = d < wide * REST_IN && turn < wide * REST_RAD && Math.hypot(vx, vy) < wide * REST_SPEED && Math.abs(omega) < wide * REST_YAW;
        double keep = Math.max(0.0, 1.0 - dt / (still ? FORGET_S : BUILD_UP_S));
        bx *= keep;
        by *= keep;
        bt *= keep;
        resting = still && Math.hypot(bx, by) < REST_POWER && Math.abs(bt) < REST_POWER;
        if (resting) {
            bx = by = bt = 0.0;
            out[0] = out[1] = out[2] = 0.0;
            return out;
        }
        double pull = k * HOLD_P * (d > HOLD_SOFT_IN ? Math.sqrt(HOLD_SOFT_IN / d) : 1.0);
        double fx = pull * dx - kd * HOLD_D * vx + bx, fy = pull * dy - kd * HOLD_D * vy + by;
        double ft = k * HOLD_TURN_P * dh - kd * HOLD_TURN_D * omega + bt;
        double c = Math.cos(heading), s = Math.sin(heading);
        out[0] = fx * c + fy * s;
        out[1] = -fx * s + fy * c;
        out[2] = ft;
        double over = (Math.abs(out[0]) + Math.abs(out[1]) + Math.abs(out[2])) / Math.max(Math.min(HOLD_MAX, maxPower), 1e-6);
        if (over > 1.0) {
            for (int i = 0; i < 3; i++) out[i] /= over;
        } else if (!still) {
            if (dx * vx + dy * vy < REST_SPEED * d) {
                bx += k * HOLD_I * dx * dt;
                by += k * HOLD_I * dy * dt;
                double b = Math.hypot(bx, by);
                if (b > BUILD_UP_MAX) {
                    bx *= BUILD_UP_MAX / b;
                    by *= BUILD_UP_MAX / b;
                }
            }
            if (dh * omega < REST_YAW * turn) bt = Math.max(-BUILD_UP_MAX, Math.min(BUILD_UP_MAX, bt + k * HOLD_TURN_I * dh * dt));
        }
        for (int i = 0; i < 3; i++) if (shakes(i, dt)) calm = Math.max(CALMEST, calm * CALMER);
        return out;
    }

    private boolean shakes(int i, double dt) {
        since[i] += dt;
        if (Math.abs(out[i]) < SWING_POWER || out[i] * side[i] > 0) return false;
        side[i] = out[i];
        swings[i] = since[i] < SWING_S ? swings[i] + 1 : 0;
        since[i] = 0.0;
        if (swings[i] < SWINGS) return false;
        swings[i] = 0;
        return true;
    }
}

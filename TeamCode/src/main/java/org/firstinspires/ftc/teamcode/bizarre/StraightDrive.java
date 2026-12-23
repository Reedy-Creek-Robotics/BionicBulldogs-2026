package org.firstinspires.ftc.teamcode.bizarre;

public final class StraightDrive {
    public static final double CONTROL_DT = 0.02;
    public static final double POS_TOL = 0.5, HEAD_TOL = 0.035, SPEED_TOL = 2.0, YAW_TOL = 0.2;
    public static final int SETTLE_TICKS = 5;
    public static final double V_FULL = 86.8;
    public static final double W_FULL = 9.37;
    public static final double DECEL = 70.0, ALPHA = 12.0;
    public static final double STOP_IN = 0.25, STOP_RAD = 0.015;
    public static final double KV = 0.04, KWV = 0.10;
    public static final double MIN_CMD = 0.1, TURN_MAX = 0.6;
    public static final double RAMP = 0.05, MAX_DCMD = 0.25;
    public static final double DEFAULT_POWER = 0.6;
    public static final double TIMEOUT_S = 8.0;
    public static final int NO_POSE_TICKS = 5;

    private boolean stallWatchdog = true, anchored;
    private ModelDrive.Status status = ModelDrive.Status.IDLE;
    private String why;
    private int settle, ticks, noPose, stallTicks, timeoutTicks = ticksFor(TIMEOUT_S);
    private double tx, ty, th, turn, turned, hLast, length, power;
    private double sx, sy, sh, dist = Double.NaN, headErr = Double.NaN;
    private final double[] cmd = new double[3], out = new double[3];

    public StraightDrive() {
    }

    public boolean start(double x, double y, double heading, double forward, double left, double turnRad, double power) {
        reset();
        why = null;
        if (!(isFinite(x) && isFinite(y) && isFinite(heading) && isFinite(forward) && isFinite(left) && isFinite(turnRad)
                && isFinite(power))) return refuse("not a number");
        this.power = Math.max(0.0, Math.min(1.0, power));
        double c = Math.cos(heading), s = Math.sin(heading);
        tx = x + forward * c - left * s;
        ty = y + forward * s + left * c;
        th = heading + turnRad;
        turn = turnRad;
        turned = 0.0;
        hLast = heading;
        length = Math.hypot(forward, left);
        status = ModelDrive.Status.DRIVING;
        return true;
    }

    public boolean refuse(String reason) {
        why = reason;
        finish(ModelDrive.Status.UNREACHABLE);
        return false;
    }

    public void stop() {
        if (status != ModelDrive.Status.IDLE) status = ModelDrive.Status.STOPPED;
        settle = 0;
        zero();
    }

    public void pause() {
        zero();
        settle = 0;
        anchored = false;
    }

    public void setTimeout(double seconds) { timeoutTicks = ticksFor(seconds); }

    public void setStallWatchdog(boolean on) {
        stallWatchdog = on;
        anchored = false;
    }

    public ModelDrive.Status status() { return status; }

    public boolean busy() { return status == ModelDrive.Status.DRIVING; }

    public boolean atGoal() { return status == ModelDrive.Status.ARRIVED; }

    public String whyRefused() { return why; }

    public double targetX() { return tx; }

    public double targetY() { return ty; }

    public double targetHeading() { return wrap(th); }

    public double distanceToGoal() { return dist; }

    public double headingErrorToGoal() { return headErr; }

    public double turnLeft() { return turn - turned; }

    public double power() { return power; }

    public double elapsedS() { return ticks * CONTROL_DT; }

    public double progress(double x, double y) {
        if (length >= 1.0) return 1.0 - Math.hypot(tx - x, ty - y) / length;
        if (Math.abs(turn) > 1e-6) return 1.0 - Math.abs(turn - turned) / Math.abs(turn);
        return 1.0;
    }

    public double[] update(double x, double y, double heading, double vxField, double vyField, double omega) {
        if (!(isFinite(x) && isFinite(y) && isFinite(heading) && isFinite(vxField) && isFinite(vyField) && isFinite(omega))) {
            pause();
            if (status == ModelDrive.Status.DRIVING && ++noPose >= NO_POSE_TICKS) finish(ModelDrive.Status.NO_POSE);
            return out;
        }
        noPose = 0;
        if (status != ModelDrive.Status.DRIVING) {
            zero();
            return out;
        }
        turned += wrap(heading - hLast);
        hLast = heading;
        double ex = tx - x, ey = ty - y, dh = turn - turned;
        dist = Math.hypot(ex, ey);
        headErr = Math.abs(dh);
        boolean in = dist < POS_TOL && headErr < HEAD_TOL && Math.hypot(vxField, vyField) < SPEED_TOL && Math.abs(omega) < YAW_TOL;
        settle = in ? settle + 1 : 0;
        if (settle >= SETTLE_TICKS) {
            finish(ModelDrive.Status.ARRIVED);
            return out;
        }
        if (timeoutTicks > 0 && ticks >= timeoutTicks) {
            finish(ModelDrive.Status.TIMED_OUT);
            return out;
        }
        ticks++;
        if (stallWatchdog && stalled(x, y, heading)) {
            finish(ModelDrive.Status.STALLED);
            return out;
        }
        double p = power;
        double vt = Math.min(p * V_FULL, Math.sqrt(2.0 * DECEL * Math.max(0.0, dist - STOP_IN)));
        double ux = dist > 1e-9 ? ex / dist : 0.0, uy = dist > 1e-9 ? ey / dist : 0.0;
        double vdx = ux * vt, vdy = uy * vt;
        double fx = vdx / V_FULL + KV * (vdx - vxField), fy = vdy / V_FULL + KV * (vdy - vyField);
        double m = Math.hypot(fx, fy);
        if (m > 1.0) {
            fx /= m;
            fy /= m;
        } else if (dist >= POS_TOL && m > 1e-9 && m < MIN_CMD) {
            fx = fx * MIN_CMD / m;
            fy = fy * MIN_CMD / m;
        }
        double wt = Math.copySign(Math.min(Math.min(p, TURN_MAX) * W_FULL, Math.sqrt(2.0 * ALPHA * Math.max(0.0, headErr - STOP_RAD))), dh);
        double fw = clip(wt / W_FULL + KWV * (wt - omega), 1.0);
        if (headErr >= HEAD_TOL && Math.abs(fw) > 1e-9 && Math.abs(fw) < MIN_CMD) fw = Math.copySign(MIN_CMD, fw);
        double c = Math.cos(heading), s = Math.sin(heading);
        ramp(0, fx * c + fy * s);
        ramp(1, -fx * s + fy * c);
        ramp(2, fw);
        return out;
    }

    private void ramp(int i, double want) {
        double lim = Math.abs(want) > Math.abs(cmd[i]) ? RAMP : MAX_DCMD;
        cmd[i] += clip(want - cmd[i], lim);
        out[i] = cmd[i];
    }

    private boolean stalled(double x, double y, double h) {
        double p = Math.max(Math.abs(out[0]), Math.max(Math.abs(out[1]), Math.abs(out[2])));
        if (!anchored || p < ModelDrive.STALL_POWER || Math.hypot(x - sx, y - sy) > ModelDrive.STALL_MOVE
                || Math.abs(wrap(h - sh)) > ModelDrive.STALL_TURN) {
            sx = x;
            sy = y;
            sh = h;
            anchored = true;
            stallTicks = 0;
            return false;
        }
        return ++stallTicks >= ModelDrive.STALL_TICKS;
    }

    private void reset() {
        settle = ticks = noPose = stallTicks = 0;
        anchored = false;
        dist = headErr = Double.NaN;
        zero();
    }

    private void finish(ModelDrive.Status s) {
        status = s;
        settle = 0;
        anchored = false;
        zero();
    }

    private void zero() { for (int i = 0; i < 3; i++) cmd[i] = out[i] = 0.0; }

    private static int ticksFor(double seconds) {
        return isFinite(seconds) && seconds > 0 ? (int) Math.ceil(seconds / CONTROL_DT - 1e-9) : 0;
    }

    private static boolean isFinite(double v) { return !Double.isNaN(v) && !Double.isInfinite(v); }

    private static double clip(double v, double lim) { return v < -lim ? -lim : (v > lim ? lim : v); }

    private static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
}

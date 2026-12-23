package org.firstinspires.ftc.teamcode.bizarre;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.function.BooleanSupplier;

public class ModelMove {
    public static final long SLOW_LOOP_NS = 100_000_000L;
    public static final int MAX_VIA = ModelDrive.MAX_VIA;
    public static final int MAX_AT = 24;
    public static final int MAX_SEQ = 64;
    public static final double DEFAULT_VIA_RADIUS = 10.0;

    public static final double MIN_VIA_RADIUS = 3.0;
    public static final double HOLD_POS_TOL = 3.0, HOLD_HEAD_TOL = 0.15;
    private static final int VOLTAGE_EVERY = 5;
    private static final String[] NAMES = {BizarreRobot.FL, BizarreRobot.FR, BizarreRobot.BL, BizarreRobot.BR};

    public final ModelDrive drive;
    public final StraightDrive straight;
    public final HoldDrive spot;
    public final GoBildaPinpointDriver pinpoint;
    private final OpMode opMode;
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final VoltageSensor voltage;
    private final double[] wheels = new double[4];
    private BooleanSupplier enable;
    private String refused;
    private long nextTickNs, lastTickNs;
    private int tick, slowLoops;
    private boolean powered, poseOk;
    private double x, y, h, vx, vy, w, vbat = 12.0;
    private final double[] qx = new double[MAX_VIA], qy = new double[MAX_VIA], qr = new double[MAX_VIA], qh = new double[MAX_VIA];
    private int queued;
    private String queueError, viaError;
    private final double[] qaf = new double[MAX_AT], af = new double[MAX_AT];
    private final Runnable[] qar = new Runnable[MAX_AT], ar = new Runnable[MAX_AT];
    private final boolean[] aran = new boolean[MAX_AT];
    private int queuedActs, acts;
    private double pathLen = Double.NaN, progress = Double.NaN;
    private final double[] lx = new double[MAX_VIA + 1], ly = new double[MAX_VIA + 1], lr = new double[MAX_VIA];
    private final double[] lh = new double[MAX_VIA + 1];
    private int legs;
    private boolean holding, held;
    private long holdEndNs;
    private double hx, hy, hh;
    private int holdReturns;
    private boolean pushedOff;
    private double loopMs = Double.NaN, worstLoopMs;
    private boolean straightMove;
    private final Runnable[] seqRun = new Runnable[MAX_SEQ];
    private final BooleanSupplier[] seqWait = new BooleanSupplier[MAX_SEQ];
    private final long[] seqMs = new long[MAX_SEQ];
    private int seqHead, seqTail;
    private boolean seqWaiting;
    private long seqWaitEnd;

    public ModelMove(OpMode opMode, double startX, double startY, double startHeadingDeg) {
        this.opMode = opMode;
        HardwareMap hw = opMode.hardwareMap;
        motors[0] = BizarreRobot.driveMotor(hw, BizarreRobot.FL);
        motors[1] = BizarreRobot.driveMotor(hw, BizarreRobot.FR);
        motors[2] = BizarreRobot.driveMotor(hw, BizarreRobot.BL);
        motors[3] = BizarreRobot.driveMotor(hw, BizarreRobot.BR);
        VoltageSensor v = null;
        for (VoltageSensor s : hw.voltageSensor) { v = s; break; }
        voltage = v;
        if (voltage != null && voltage.getVoltage() > 5.0) vbat = voltage.getVoltage();
        pinpoint = hw.get(GoBildaPinpointDriver.class, BizarreRobot.PINPOINT);
        BizarreRobot.configurePinpoint(pinpoint);
        drive = new ModelDrive(startX > ModelDrive.LINE_X);
        straight = new StraightDrive();
        spot = new HoldDrive();
        setPose(startX, startY, startHeadingDeg);
    }

    public boolean driveTo(double x, double y, double headingDeg) { return driveTo(x, y, headingDeg, null); }

    public boolean driveTo(double x, double y, double headingDeg, Runnable eachLoop) {
        linear();
        return goTo(x, y, headingDeg) && waitForMove(eachLoop);
    }

    public boolean driveTo(double x, double y) { return driveTo(x, y, null); }

    public boolean driveTo(double x, double y, Runnable eachLoop) {
        linear();
        return goTo(x, y) && waitForMove(eachLoop);
    }

    public boolean forward(double inches) { return driveBy(inches, 0.0, 0.0); }

    public boolean strafe(double inchesLeft) { return driveBy(0.0, inchesLeft, 0.0); }

    public boolean turn(double degrees) { return driveBy(0.0, 0.0, degrees); }

    public boolean driveBy(double forward, double left, double turnDeg) {
        return driveBy(forward, left, turnDeg, StraightDrive.DEFAULT_POWER, null);
    }

    public boolean driveBy(double forward, double left, double turnDeg, double power) {
        return driveBy(forward, left, turnDeg, power, null);
    }

    public boolean driveBy(double forward, double left, double turnDeg, double power, Runnable eachLoop) {
        linear();
        return goBy(forward, left, turnDeg, power) && waitForMove(eachLoop);
    }

    public boolean goBy(double forward, double left, double turnDeg) {
        return goBy(forward, left, turnDeg, StraightDrive.DEFAULT_POWER);
    }

    public boolean goBy(double forward, double left, double turnDeg, double power) {
        holding = false;
        boolean was = isBusy();
        String err = queueError;
        queued = 0;
        queueError = viaError = null;
        legs = 0;
        dropActions();
        acts = err == null ? queuedActs : 0;
        for (int i = 0; i < acts; i++) {
            af[i] = qaf[i];
            ar[i] = qar[i];
            aran[i] = false;
        }
        queuedActs = 0;
        if (drive.busy()) drive.stop();
        straightMove = true;
        readPose();
        if (err == null && !poseOk) err = "no pose: Pinpoint not ready";
        if (err == null && !Double.isFinite(power)) err = "not a number";
        boolean ok = err == null
                ? straight.start(x, y, h, forward, left, Math.toRadians(turnDeg), Math.min(power, drive.maxPower()))
                : straight.refuse(err);
        return started(was, ok, ok ? null : straight.whyRefused());
    }

    public boolean waitUntil(BooleanSupplier done, long timeoutMs) { return waitUntil(done, timeoutMs, null); }

    public boolean waitUntil(BooleanSupplier done, long timeoutMs, Runnable eachLoop) {
        LinearOpMode op = linear();
        long end = System.nanoTime() + Math.max(0L, timeoutMs) * 1_000_000L;
        while (op.opModeIsActive() && !done.getAsBoolean() && System.nanoTime() - end < 0) {
            update();
            if (eachLoop != null) eachLoop.run();
            op.idle();
        }
        return done.getAsBoolean();
    }

    public ModelMove then(Runnable action) {
        if (seqTail >= MAX_SEQ) action.run();
        else {
            seqRun[seqTail] = action;
            seqWait[seqTail++] = null;
        }
        return this;
    }

    public ModelMove thenWait(BooleanSupplier done, long timeoutMs) {
        if (seqTail < MAX_SEQ) {
            seqRun[seqTail] = null;
            seqMs[seqTail] = Math.max(0L, timeoutMs);
            seqWait[seqTail++] = done;
        }
        return this;
    }

    public boolean sequenceBusy() { return seqHead < seqTail; }

    public void clearSequence() {
        for (int i = 0; i < MAX_SEQ; i++) {
            seqRun[i] = null;
            seqWait[i] = null;
        }
        seqHead = seqTail = 0;
        seqWaiting = false;
    }

    public ModelMove via(double x, double y) { return via(x, y, DEFAULT_VIA_RADIUS); }

    public ModelMove via(double x, double y, double radius) { return via(x, y, radius, Double.NaN); }

    public ModelMove via(double x, double y, double radius, double headingDeg) {
        if (viaError != null) return this;
        if (queued >= MAX_VIA) viaError = "more than " + MAX_VIA + " intermediate points";
        else if (!(Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(radius)))
            viaError = "intermediate point " + (queued + 1) + ": not a number";
        else {
            qx[queued] = x;
            qy[queued] = y;
            qh[queued] = Double.isNaN(headingDeg) ? Double.NaN : Math.toRadians(headingDeg);
            qr[queued++] = Math.max(MIN_VIA_RADIUS, radius);
        }
        return this;
    }

    public ModelMove at(double fraction, Runnable action) {
        if (queueError != null) return this;
        if (queuedActs >= MAX_AT) queueError = "more than " + MAX_AT + " actions";
        else if (action == null || !Double.isFinite(fraction)) queueError = "action " + (queuedActs + 1) + ": none, or not a number";
        else {
            qaf[queuedActs] = Math.max(0.0, Math.min(1.0, fraction));
            qar[queuedActs++] = action;
        }
        return this;
    }

    public boolean sleepAndHold(long ms, Runnable eachLoop) {
        linear();
        hold(ms);
        runToEnd(eachLoop);
        return held;
    }

    public boolean sleepAndHold(long ms) { return sleepAndHold(ms, null); }

    public void hold(long ms) {
        legs = 0;
        queued = 0;
        queueError = viaError = null;
        dropActions();
        queuedActs = 0;
        if (drive.busy()) drive.stop();
        if (straight.busy()) straight.stop();
        readPose();
        ModelDrive.Status s = status();
        double gx = straightMove ? straight.targetX() : drive.goalX(), gy = straightMove ? straight.targetY() : drive.goalY();
        double gh = straightMove ? straight.targetHeading() : drive.goalHeading();
        straightMove = false;
        if (!poseOk) hx = hy = hh = Double.NaN;
        else if (s != ModelDrive.Status.IDLE && s != ModelDrive.Status.UNREACHABLE && !Double.isNaN(gh) && !off(gx, gy, gh)) {
            hx = gx;
            hy = gy;
            hh = gh;
        } else {
            hx = x;
            hy = y;
            hh = h;
        }
        holding = true;
        spot.start();
        held = false;
        holdReturns = 0;
        pushedOff = false;
        worstLoopMs = 0;
        holdEndNs = System.nanoTime() + Math.max(0L, ms) * 1_000_000L;
        refused = null;
        nextTickNs = 0;
        lastTickNs = 0;
        for (int i = 0; i < 4; i++) BizarreRobot.ensureDriveSetup(motors[i], NAMES[i]);
        powered = true;
        brake();
    }

    public boolean goTo(double x, double y, double headingDeg) { return begin(x, y, Math.toRadians(headingDeg), false); }

    public boolean goTo(double x, double y) { return begin(x, y, Double.NaN, true); }

    private boolean begin(double x, double y, double heading, boolean keep) {
        holding = false;
        boolean was = isBusy();
        if (straight.busy()) straight.stop();
        straightMove = false;
        int n = queued;
        String err = queueError != null ? queueError : viaError;
        queued = 0;
        queueError = viaError = null;
        legs = 0;
        dropActions();
        acts = err == null ? queuedActs : 0;
        for (int i = 0; i < acts; i++) {
            af[i] = qaf[i];
            ar[i] = qar[i];
            aran[i] = false;
        }
        queuedActs = 0;
        pathLen = Double.NaN;
        lx[0] = x;
        ly[0] = y;
        if (err != null) {
            drive.goTo(Double.NaN, Double.NaN, Double.NaN);
            return started(was, false, err);
        }
        if (n == 0) {
            boolean ok = keep ? drive.goTo(x, y) : drive.goTo(x, y, heading);
            return started(was, ok, ok ? null : keep ? "not a number" : drive.unreachableReason(x, y, heading));
        }
        if (keep) {
            readPose();
            if (!poseOk) {
                drive.goTo(Double.NaN, Double.NaN, Double.NaN);
                return started(was, false, "no pose: cannot set the intermediate headings");
            }
            heading = h;
        }
        for (int i = 0; i <= n; i++) {
            double px = i < n ? qx[i] : x, py = i < n ? qy[i] : y;
            double ph = i < n && !Double.isNaN(qh[i]) ? qh[i] : heading;
            String why = drive.unreachableReason(px, py, ph);
            if (why != null) {
                drive.goTo(px, py, ph);
                return started(was, false, i < n ? "intermediate point " + (i + 1) + ": " + why : why);
            }
        }
        for (int i = 0; i < n; i++) {
            lx[i] = qx[i];
            ly[i] = qy[i];
            lr[i] = qr[i];
            lh[i] = Double.isNaN(qh[i]) ? heading : qh[i];
        }
        lx[n] = x;
        ly[n] = y;
        lh[n] = heading;
        boolean ok = drive.goTo(lx, ly, lh, lr, n);
        legs = ok ? n : 0;
        return started(was, ok, ok ? null : "the route was refused");
    }

    private boolean started(boolean wasBusy, boolean ok, String reason) {
        refused = reason;
        if (!ok) dropActions();
        if (!wasBusy) {
            nextTickNs = 0;
            lastTickNs = 0;
            worstLoopMs = 0;
            if (ok) for (int i = 0; i < 4; i++) BizarreRobot.ensureDriveSetup(motors[i], NAMES[i]);
        }
        if (!ok) brake();
        return ok;
    }

    public boolean update() {
        long now = System.nanoTime();
        if (seqHead < seqTail) runSequence(now);
        if (nextTickNs != 0 && now < nextTickNs) return running();
        boolean slow = lastTickNs != 0 && now - lastTickNs > SLOW_LOOP_NS;
        long dt = ModelDrive.CONTROL_DT_NS;
        nextTickNs = (nextTickNs == 0 || now - nextTickNs >= dt) ? now + dt : nextTickNs + dt;
        if (lastTickNs != 0) {
            double ms = (now - lastTickNs) / 1e6;
            loopMs = Double.isNaN(loopMs) ? ms : loopMs + 0.05 * (ms - loopMs);
            worstLoopMs = Math.max(worstLoopMs, ms);
        }
        lastTickNs = now;
        readPose();
        if (voltage != null && ++tick % VOLTAGE_EVERY == 0) {
            double v = voltage.getVoltage();
            if (v > 5.0) vbat = v;
        }
        if (holding) {
            if (now - holdEndNs >= 0) {
                holding = false;
                held = poseOk && !Double.isNaN(hx) && !off(hx, hy, hh);
                drive.endHold();
                brake();
                return false;
            }
            if (!drive.busy()) {
                if (!poseOk || Double.isNaN(hx)) {
                    brake();
                    return true;
                }
                if (!drive.hold(hx, hy, hh)) {
                    hx = hy = hh = Double.NaN;
                    brake();
                    return true;
                }
            }
        }
        if (straight.busy()) return updateStraight(slow);
        if (!drive.busy()) {
            brake();
            return false;
        }
        if (slow) slowLoops++;
        if (slow || (enable != null && !enable.getAsBoolean())) {
            drive.pause();
            spot.pause();
            brake();
            return true;
        }
        double[] c = drive.update(poseOk ? x : Double.NaN, y, h, vx, vy, w);
        if (drive.status() == ModelDrive.Status.UNREACHABLE) {
            refused = drive.unreachableReason(drive.goalX(), drive.goalY(), drive.goalHeading());
            dropActions();
        } else if (drive.status() == ModelDrive.Status.NO_POSE) {
            dropActions();
        }
        if (acts > 0 && poseOk) runActions(measureProgress());
        if (holding) {
            boolean out = drive.distanceToGoal() > ModelDrive.DONE_GUARD_POS || drive.headingErrorToGoal() > ModelDrive.DONE_GUARD_HEAD;
            if (out && !pushedOff) holdReturns++;
            pushedOff = out;
            double[] push = null;
            if (poseOk) push = spot.update(hx - x, hy - y, hh - h, h, vx, vy, w, drive.maxPower());
            else spot.pause();
            if (push != null) {
                ModelDrive.wheelPowers(push, wheels);
                for (int i = 0; i < 4; i++) motors[i].setPower(wheels[i]);
                powered = true;
                return true;
            }
        }
        if (!drive.busy()) {
            brake();
            runActions(Double.POSITIVE_INFINITY);
            return holding;
        }
        drive.pathWheelPowers(c, wheels);
        for (int i = 0; i < 4; i++) motors[i].setPower(wheels[i]);
        powered = true;
        return true;
    }

    private boolean updateStraight(boolean slow) {
        if (slow) slowLoops++;
        if (slow || (enable != null && !enable.getAsBoolean())) {
            straight.pause();
            brake();
            return true;
        }
        if (acts > 0 && poseOk) runActions(progress = straight.progress(x, y));
        double nan = Double.NaN;
        double[] c = poseOk ? straight.update(x, y, h, vx, vy, w) : straight.update(nan, nan, nan, nan, nan, nan);
        if (!straight.busy()) {
            brake();
            if (straight.status() == ModelDrive.Status.NO_POSE) dropActions();
            else runActions(Double.POSITIVE_INFINITY);
            return false;
        }
        ModelDrive.wheelPowers(c, wheels);
        for (int i = 0; i < 4; i++) motors[i].setPower(wheels[i]);
        powered = true;
        return true;
    }

    public boolean waitForMove(Runnable eachLoop) {
        runToEnd(eachLoop);
        return atGoal();
    }

    private void runToEnd(Runnable eachLoop) {
        LinearOpMode op = linear();
        while (running()) {
            if (!op.opModeIsActive()) {
                stop();
                break;
            }
            update();
            if (eachLoop != null) eachLoop.run();
            long waitMs = (nextTickNs - System.nanoTime()) / 1_000_000L;
            if (waitMs > 0) op.sleep(waitMs); else op.idle();
        }
    }

    public void stop() {
        holding = false;
        drive.stop();
        straight.stop();
        legs = 0;
        dropActions();
        powered = true;
        brake();
    }

    public void setEnable(BooleanSupplier enable) { this.enable = enable; }

    public void setTimeout(double seconds) {
        drive.setTimeout(seconds);
        straight.setTimeout(seconds);
    }

    public void setMaxPower(double power) { drive.setMaxPower(power); }

    public void setHoldFirmness(double firmness) { spot.setFirmness(firmness); }

    public void setBlueAlliance(boolean blue) {
        drive.setBlueAlliance(blue);
        if (straight.busy()) straight.stop();
        holding = false;
        legs = 0;
        brake();
    }

    public void setPose(double x, double y, double headingDeg) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, headingDeg));
        readPose();
    }

    public boolean isBusy() { return drive.busy() || straight.busy(); }

    public boolean isStraightMove() { return straightMove; }

    public boolean isHolding() { return holding; }

    public int holdReturns() { return holdReturns; }

    public boolean atGoal() { return straightMove ? straight.atGoal() : drive.atGoal(); }

    public ModelDrive.Status status() { return straightMove ? straight.status() : drive.status(); }

    public int viaCount() { return legs; }

    public int viaPassed() { return legs > 0 ? drive.viaPassed() : 0; }

    public String whyRefused() { return refused; }

    public double x() { return x; }

    public double y() { return y; }

    public double headingDeg() { return Math.toDegrees(h); }

    public boolean poseOk() { return poseOk; }

    public double batteryVolts() { return vbat; }

    public int slowLoops() { return slowLoops; }

    public double loopMs() { return loopMs; }

    public double worstLoopMs() { return worstLoopMs; }

    public double progress() { return progress; }

    public void addTelemetry() {
        Telemetry t = opMode.telemetry;
        if (straightMove) {
            addStraightTelemetry(t);
            return;
        }
        ModelDrive.Status s = drive.status();
        if (holding) t.addData("Hold", Double.isNaN(hx) ? "no pose: braking" : String.format("(%.1f, %.1f) %.0f deg  %.1f s left, %d returns, firmness %.2f",
                hx, hy, Math.toDegrees(hh), Math.max(0L, holdEndNs - System.nanoTime()) / 1e9, holdReturns, spot.firmness()));
        String how = s != ModelDrive.Status.ARRIVED || !ModelDrive.DONE_OUTPUT ? ""
                : drive.doneByModel() ? "  (model said done)" : "  (settled)";
        t.addData("Move", s == ModelDrive.Status.UNREACHABLE && refused != null ? "UNREACHABLE: " + refused
                : String.format("%s  %.1f s%s", s, drive.elapsedS(), how));
        int leg = viaPassed();
        if (s == ModelDrive.Status.IDLE) t.addData("Goal", "none");
        else t.addData(leg < legs ? "Via" : "Goal", "(%.1f, %.1f) %.0f deg%s", drive.goalX(), drive.goalY(),
                Math.toDegrees(drive.goalHeading()), legs > 0 ? String.format("  (point %d of %d)", leg + 1, legs + 1) : "");
        t.addData("Pose", "(%.1f, %.1f) %.0f deg%s", x, y, Math.toDegrees(h), poseOk ? "" : "  PINPOINT NOT READY");
        t.addData("To go", "%.1f in, %.1f deg", drive.distanceToGoal(), Math.toDegrees(drive.headingErrorToGoal()));
        t.addData("Control loop", "%.0f ms, worst %.0f (want %.0f)", loopMs, worstLoopMs, 1000 * ModelDrive.CONTROL_DT);
        t.addData("Alliance / battery / slow loops", "%s / %.2f V / %d", drive.isBlue() ? "BLUE" : "RED", vbat, slowLoops);
    }

    private void addStraightTelemetry(Telemetry t) {
        ModelDrive.Status s = straight.status();
        t.addData("Straight", s == ModelDrive.Status.UNREACHABLE && refused != null ? "UNREACHABLE: " + refused
                : String.format("%s  %.1f s  power %.2f", s, straight.elapsedS(), straight.power()));
        if (s != ModelDrive.Status.UNREACHABLE)
            t.addData("Target", "(%.1f, %.1f) %.0f deg", straight.targetX(), straight.targetY(), Math.toDegrees(straight.targetHeading()));
        t.addData("Pose", "(%.1f, %.1f) %.0f deg%s", x, y, Math.toDegrees(h), poseOk ? "" : "  PINPOINT NOT READY");
        t.addData("To go", "%.1f in, %.1f deg", straight.distanceToGoal(), Math.toDegrees(straight.turnLeft()));
        t.addData("Alliance / battery / slow loops", "%s / %.2f V / %d", drive.isBlue() ? "BLUE" : "RED", vbat, slowLoops);
    }

    private double measureProgress() {
        int leg = viaPassed();
        double rest = Math.hypot(lx[leg] - x, ly[leg] - y);
        for (int i = leg; i < legs; i++) rest += Math.hypot(lx[i + 1] - lx[i], ly[i + 1] - ly[i]);
        if (Double.isNaN(pathLen)) pathLen = rest;
        progress = pathLen > 1e-6 ? 1.0 - rest / pathLen : 1.0;
        return progress;
    }

    private void runSequence(long now) {
        while (seqHead < seqTail) {
            int i = seqHead;
            if (seqWait[i] == null) {
                Runnable r = seqRun[i];
                seqRun[i] = null;
                seqHead++;
                r.run();
                continue;
            }
            if (!seqWaiting) {
                seqWaiting = true;
                seqWaitEnd = now + seqMs[i] * 1_000_000L;
            }
            if (!seqWait[i].getAsBoolean() && now - seqWaitEnd < 0) break;
            seqWait[i] = null;
            seqWaiting = false;
            seqHead++;
        }
        if (seqHead >= seqTail) seqHead = seqTail = 0;
    }

    private void runActions(double p) {
        for (int i = 0; i < acts; i++) {
            if (!aran[i] && af[i] <= p) {
                aran[i] = true;
                ar[i].run();
            }
        }
    }

    private void dropActions() {
        for (int i = 0; i < acts; i++) ar[i] = null;
        acts = 0;
        progress = Double.NaN;
    }

    private boolean running() { return holding || isBusy(); }

    private boolean off(double px, double py, double ph) {
        if (!poseOk) return false;
        return Math.hypot(x - px, y - py) > HOLD_POS_TOL || Math.abs(Math.atan2(Math.sin(h - ph), Math.cos(h - ph))) > HOLD_HEAD_TOL;
    }

    private void readPose() {
        pinpoint.update();
        x = pinpoint.getPosX(DistanceUnit.INCH);
        y = pinpoint.getPosY(DistanceUnit.INCH);
        h = pinpoint.getHeading(AngleUnit.RADIANS);
        vx = pinpoint.getVelX(DistanceUnit.INCH);
        vy = pinpoint.getVelY(DistanceUnit.INCH);
        w = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        poseOk = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h)
                && Double.isFinite(vx) && Double.isFinite(vy) && Double.isFinite(w);
    }

    private void brake() {
        if (!powered) return;
        for (DcMotorEx m : motors) m.setPower(0);
        powered = false;
    }

    private LinearOpMode linear() {
        if (!(opMode instanceof LinearOpMode))
            throw new IllegalStateException("driveTo blocks: use it in a LinearOpMode, or goTo + update() in an OpMode loop");
        return (LinearOpMode) opMode;
    }
}

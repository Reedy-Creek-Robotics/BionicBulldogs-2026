package org.firstinspires.ftc.teamcode.navmodel;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;

public class NavHardware {
    public static final String FL = "front_left_motor", FR = "front_right_motor",
            BL = "back_left_motor", BR = "back_right_motor";
    public static final double GATE_OPEN = 0.0, GATE_CLOSED = 0.3;
    public static final double FORWARD_POD_LEFT_IN = PinpointOffsets.FORWARD_POD_LEFT_IN;
    public static final double STRAFE_POD_FORWARD_IN = PinpointOffsets.STRAFE_POD_FORWARD_IN;
    public static final double NOMINAL_V = 12.0;
    public static final int VOLTAGE_EVERY = 5, CURRENT_EVERY = 10;
    static final long WRITE_MIN_NS = 400_000L;
    static final int MAX_SAMPLES = 32;

    public static final String[] START_NAMES = {
            "Back wall centre, facing +Y", "Field centre, facing +Y", "Field centre, facing +X",
            "Back-left (24, 24), facing +Y", "Back-right (120, 24), facing +Y"};
    public static final double[][] START_POSES = {
            {72.0, 10.25, Math.PI / 2}, {72.0, 72.0, Math.PI / 2}, {72.0, 72.0, 0.0},
            {24.0, 24.0, Math.PI / 2}, {120.0, 24.0, Math.PI / 2}};

    public static final class Snapshot {
        public long nanos;
        public long bulkNanos;
        public double encMs = Double.NaN, ppMs = Double.NaN, ppReadMs = Double.NaN;
        public final double[] cmdMs = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        public double ppStatus = Double.NaN, ppLoopUs = Double.NaN;
        public int samples;
        public final int[] sampleCh = new int[MAX_SAMPLES];
        public final long[] sampleNanos = new long[MAX_SAMPLES];
        public final double[] sampleV = new double[MAX_SAMPLES];
        public int samplesDropped;

        void addSample(int ch, long t, double v) {
            if (samples >= MAX_SAMPLES) { samplesDropped++; return; }
            sampleCh[samples] = ch;
            sampleNanos[samples] = t;
            sampleV[samples++] = v;
        }
        public final double[] enc = new double[4], vel = new double[4];
        public double ppX = Double.NaN, ppY = Double.NaN, ppH = Double.NaN;
        public double ppVx = Double.NaN, ppVy = Double.NaN, ppVh = Double.NaN;
        public double ppEncX = Double.NaN, ppEncY = Double.NaN;
        public boolean ppReady;
        public double vbat = Double.NaN;
        public double intakeCurrent = Double.NaN;
        public double panPos = Double.NaN;
        public boolean llNew;
        public double llLatencyMs = Double.NaN, llStalenessMs = Double.NaN;
        public double[] llPy;
    }

    public final Snapshot s = new Snapshot();
    public final double[] cmdWheel = new double[4];
    public double cmdIntake = Double.NaN, cmdGate = Double.NaN, cmdPan = Double.NaN, cmdShooter = Double.NaN;

    public DcMotorEx fl, fr, bl, br;
    public DcMotorEx intake, shooter;
    public Servo gate;
    public Limelight3A limelight;
    public GoBildaPinpointDriver pinpoint;
    double forwardPodLeftReadbackIn = Double.NaN, strafePodForwardReadbackIn = Double.NaN, yawScalar = Double.NaN;
    int pinpointVersion = -1;
    public final List<String> inventory = new ArrayList<>();
    SensorSweep sweep;
    public VoltageSensor voltage;
    public final List<String> missing = new ArrayList<>();

    private final DcMotorEx[] drive = new DcMotorEx[4];
    private final List<LynxModule> hubs = new ArrayList<>();
    private final List<CRServo> crServos = new ArrayList<>();
    private boolean voltageComp;
    private boolean brakeMode = true;
    private int loopCount;
    private int intakeEvery = CURRENT_EVERY;
    private double lastLlStamp = Double.NaN;
    private long lastLlNanos = -1;

    public void init(HardwareMap hw, double startX, double startY, double startH) {
        init(hw, startX, startY, startH, false);
    }

    public void init(HardwareMap hw, double startX, double startY, double startH, boolean fullSweep) {
        for (LynxModule m : hw.getAll(LynxModule.class)) {
            m.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            hubs.add(m);
        }
        fl = driveMotor(hw, FL);
        fr = driveMotor(hw, FR);
        bl = driveMotor(hw, BL);
        br = driveMotor(hw, BR);
        drive[0] = fl; drive[1] = fr; drive[2] = bl; drive[3] = br;
        brakeMode = true;

        intake = hw.tryGet(DcMotorEx.class, "intakeMotor");
        if (intake != null) {
            intake.setDirection(DcMotorSimple.Direction.REVERSE);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            intake.setPower(0);
            cmdIntake = 0;
        } else missing.add("intakeMotor");

        gate = hw.tryGet(Servo.class, "GateServo");
        if (gate != null) {
            gate.setPosition(GATE_CLOSED);
            cmdGate = GATE_CLOSED;
        } else missing.add("GateServo");

        shooter = hw.tryGet(DcMotorEx.class, "shooterDriveMotor");
        if (shooter != null) {
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooter.setPower(0);
            cmdShooter = 0;
        } else missing.add("shooterDriveMotor");

        crServos.addAll(hw.getAll(CRServo.class));

        for (VoltageSensor v : hw.voltageSensor) { voltage = v; break; }
        if (voltage == null) missing.add("voltage sensor");
        else s.vbat = voltage.getVoltage();

        limelight = hw.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) limelight.start(); else missing.add("limelight");

        pinpoint = hw.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        if (pinpoint != null) {
            configurePinpoint(pinpoint);
            forwardPodLeftReadbackIn = pinpoint.getXOffset(DistanceUnit.INCH);
            strafePodForwardReadbackIn = pinpoint.getYOffset(DistanceUnit.INCH);
            yawScalar = pinpoint.getYawScalar();
            pinpointVersion = pinpoint.getDeviceVersion();
            setPose(startX, startY, startH);
        } else missing.add("pinpoint");
        listDevices(hw);
        if (fullSweep) sweep = SensorSweep.discover(hw, this);
        readSensors();
    }

    private void listDevices(HardwareMap hw) {
        for (HardwareDevice d : hw) {
            String info;
            try {
                info = d.getDeviceName() + "\" conn=\"" + d.getConnectionInfo();
            } catch (RuntimeException e) {
                info = "?";
            }
            inventory.add("DEVICE names=\"" + String.join(",", hw.getNamesOf(d)) + "\" class=" + d.getClass().getSimpleName()
                    + " device=\"" + info + "\"");
        }
        for (LynxModule m : hubs) {
            inventory.add("HUB address=" + m.getModuleAddress() + " parent=" + m.isParent() + " firmware=\""
                    + m.getNullableFirmwareVersionString() + "\"");
        }
    }

    public String[] channels() { return sweep == null ? new String[0] : sweep.channels(); }

    public void watchIntakeCurrent(boolean on) {
        intakeEvery = on ? 1 : CURRENT_EVERY;
        if (sweep != null) sweep.watchIntake(on);
    }

    public static void configurePinpoint(GoBildaPinpointDriver pinpoint) {
        pinpoint.setOffsets(FORWARD_POD_LEFT_IN, STRAFE_POD_FORWARD_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.recalibrateIMU();
        try {
            Thread.sleep(500);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        pinpoint.update();
    }

    public static DcMotorEx driveMotor(HardwareMap hw, String name) {
        DcMotorEx m = hw.get(DcMotorEx.class, name);
        m.setDirection(driveDirection(name));
        m.setPower(0);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    public static void ensureDriveSetup(DcMotorEx m, String name) {
        DcMotorSimple.Direction d = driveDirection(name);
        if (m.getDirection() != d) m.setDirection(d);
        if (m.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (m.getZeroPowerBehavior() != DcMotor.ZeroPowerBehavior.BRAKE) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private static DcMotorSimple.Direction driveDirection(String name) {
        return name.equals(FL) || name.equals(BL) ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    public void setPose(double x, double y, double h) {
        if (pinpoint == null) return;
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, h));
        pinpoint.update();
    }

    public void readSensors() {
        for (int i = 0; i < hubs.size(); i++) hubs.get(i).clearBulkCache();
        loopCount++;
        long t0 = System.nanoTime();
        s.nanos = t0;
        s.samples = 0;
        s.cmdMs[0] = s.cmdMs[1] = s.cmdMs[2] = s.cmdMs[3] = Double.NaN;
        for (int i = 0; i < 4; i++) {
            s.enc[i] = drive[i].getCurrentPosition();   
            s.vel[i] = drive[i].getVelocity();
        }
        long t1 = System.nanoTime();
        s.bulkNanos = t0 + (t1 - t0) / 2;
        s.encMs = (s.bulkNanos - t0) * 1e-6;
        if (pinpoint != null) {
            long p0 = System.nanoTime();
            pinpoint.update();
            long p1 = System.nanoTime();
            s.ppMs = (p0 + (p1 - p0) / 2 - t0) * 1e-6;
            s.ppReadMs = (p1 - p0) * 1e-6;
            s.ppStatus = pinpoint.getDeviceStatus().ordinal();
            s.ppLoopUs = pinpoint.getLoopTime();
            s.ppX = pinpoint.getPosX(DistanceUnit.INCH);
            s.ppY = pinpoint.getPosY(DistanceUnit.INCH);
            s.ppH = pinpoint.getHeading(AngleUnit.RADIANS);
            s.ppVx = pinpoint.getVelX(DistanceUnit.INCH);
            s.ppVy = pinpoint.getVelY(DistanceUnit.INCH);
            s.ppVh = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            s.ppReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                    && Double.isFinite(s.ppX) && Double.isFinite(s.ppY) && Double.isFinite(s.ppH)
                    && Double.isFinite(s.ppVx) && Double.isFinite(s.ppVy) && Double.isFinite(s.ppVh);
            s.ppEncX = pinpoint.getEncoderX();
            s.ppEncY = pinpoint.getEncoderY();
        }
        s.intakeCurrent = Double.NaN;
        if (sweep != null) {
            sweep.step(this);
        } else {
            if (voltage != null && loopCount % VOLTAGE_EVERY == 0) s.vbat = voltage.getVoltage();
            if (intake != null && loopCount % intakeEvery == 0) s.intakeCurrent = intake.getCurrent(CurrentUnit.AMPS);
        }
        pollLimelight();
    }

    private void pollLimelight() {
        s.llNew = false;
        s.llPy = null;
        s.llLatencyMs = Double.NaN;
        s.llStalenessMs = Double.NaN;
        if (limelight == null) return;
        LLResult r = limelight.getLatestResult();
        if (r == null) return;
        double stamp = r.getTimestamp();
        long nanos = r.getControlHubTimeStampNanos();
        if (stamp == lastLlStamp && nanos == lastLlNanos) return;
        lastLlStamp = stamp;
        lastLlNanos = nanos;
        s.llNew = true;
        s.llLatencyMs = r.getCaptureLatency() + r.getTargetingLatency() + r.getParseLatency();
        s.llStalenessMs = r.getStaleness();
        if (sweep != null) sweep.limelight(s, System.nanoTime(), r.getTx(), r.getTy(), r.getTa(), r.isValid());
        try {
            JSONArray a = new JSONObject(r.toString()).optJSONArray("PythonOut");
            if (a != null) {
                double[] py = new double[a.length()];
                for (int i = 0; i < py.length; i++) py[i] = a.optDouble(i, Double.NaN);
                s.llPy = py;
            }
        } catch (Exception e) {
            s.llPy = null;
        }
    }

    public void setVoltageCompensation(boolean on) { voltageComp = on; }

    public void setDrive(double vx, double vy, double omega) {
        if (voltageComp && s.vbat > 5.0) {
            double k = NOMINAL_V / s.vbat;
            vx *= k; vy *= k; omega *= k;
        }
        double pfl = vx - vy - omega, pfr = vx + vy + omega, pbl = vx + vy - omega, pbr = vx - vy + omega;
        double m = Math.max(1.0, Math.max(Math.max(Math.abs(pfl), Math.abs(pfr)), Math.max(Math.abs(pbl), Math.abs(pbr))));
        cmdWheel[0] = pfl / m; cmdWheel[1] = pfr / m; cmdWheel[2] = pbl / m; cmdWheel[3] = pbr / m;
        writeWheels();
    }

    public void setWheelPowers(double fl, double fr, double bl, double br) {
        cmdWheel[0] = fl; cmdWheel[1] = fr; cmdWheel[2] = bl; cmdWheel[3] = br;
        writeWheels();
    }

    private void writeWheels() {
        for (int i = 0; i < 4; i++) {
            long a = System.nanoTime();
            drive[i].setPower(cmdWheel[i]);
            long b = System.nanoTime();
            if (b - a >= WRITE_MIN_NS) s.cmdMs[i] = (a + (b - a) / 2 - s.nanos) * 1e-6;
        }
    }


    public boolean driveSticks(Gamepad g, double scale, double deadband, double viewH) {
        double up = -g.left_stick_y, right = g.left_stick_x, w = -g.right_stick_x;
        if (Math.hypot(up, right) < deadband) { up = 0; right = 0; }
        if (Math.abs(w) < deadband) w = 0;
        boolean moving = up != 0 || right != 0 || w != 0;
        if (!moving) {
            setDrive(0, 0, 0);
            return false;
        }
        double fx = up * Math.cos(viewH) + right * Math.sin(viewH), fy = up * Math.sin(viewH) - right * Math.cos(viewH);
        double h = fieldHeading() ? s.ppH : viewH;
        double c = Math.cos(h), sn = Math.sin(h);
        setDrive((fx * c + fy * sn) * scale, (-fx * sn + fy * c) * scale, w * scale);
        return true;
    }

    public boolean fieldHeading() { return !Double.isNaN(s.ppH); }

    public boolean atRest() {
        return Math.abs(s.ppVx) < 1.0 && Math.abs(s.ppVy) < 1.0 && Math.abs(s.ppVh) < 0.1;
    }

    public void setZeroPowerBehavior(boolean brake) {
        if (brake == brakeMode) return;
        brakeMode = brake;
        DcMotor.ZeroPowerBehavior b = brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        for (DcMotorEx m : drive) m.setZeroPowerBehavior(b);
    }

    public boolean isBrake() { return brakeMode; }

    public void setIntake(double p) {
        if (intake == null || p == cmdIntake) return;
        intake.setPower(p);
        cmdIntake = p;
    }

    public void setGate(boolean open) {
        if (gate == null) return;
        double pos = open ? GATE_OPEN : GATE_CLOSED;
        if (pos == cmdGate) return;
        gate.setPosition(pos);
        cmdGate = pos;
    }

    public void setShooterVelocity(double tps) {
        if (shooter == null || tps == cmdShooter) return;
        if (tps == 0) shooter.setPower(0); else shooter.setVelocity(tps);
        cmdShooter = tps;
    }

    public void stopAll() {
        setDrive(0, 0, 0);
        setZeroPowerBehavior(true);
        setIntake(0);
        setShooterVelocity(0);
        setGate(false);
        for (int i = 0; i < crServos.size(); i++) crServos.get(i).setPower(0);
    }

    public void shutdown() {
        stopAll();
        if (limelight != null) limelight.stop();
    }

    public static int buttonMask(Gamepad g) {
        if (g == null) return 0;
        int m = 0;
        if (g.cross) m |= 1;
        if (g.circle) m |= 2;
        if (g.square) m |= 4;
        if (g.triangle) m |= 8;
        if (g.left_bumper) m |= 16;
        if (g.right_bumper) m |= 32;
        if (g.dpad_up) m |= 64;
        if (g.dpad_down) m |= 128;
        if (g.dpad_left) m |= 256;
        if (g.dpad_right) m |= 512;
        if (g.options) m |= 1024;
        if (g.share) m |= 2048;
        if (g.left_stick_button) m |= 4096;
        if (g.right_stick_button) m |= 8192;
        if (g.ps) m |= 16384;
        if (g.touchpad) m |= 32768;
        return m;
    }

    public static boolean anyInput(Gamepad g, boolean ignoreCross, double deadband) {
        if (g == null) return false;
        if (Math.abs(g.left_stick_x) > deadband || Math.abs(g.left_stick_y) > deadband
                || Math.abs(g.right_stick_x) > deadband || Math.abs(g.right_stick_y) > deadband
                || g.left_trigger > deadband || g.right_trigger > deadband) return true;
        int m = buttonMask(g);
        if (ignoreCross) m &= ~Buttons.CROSS;
        return m != 0;
    }
}
package org.firstinspires.ftc.teamcode.navmodel;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.TempUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

final class SensorSweep {
    static final int MAX_ERRORS = 3;

    interface Read {
        void read(double[] out);
    }

    static final class Probe {
        final int first, n;
        final Read read;
        int errors;

        Probe(int first, int n, Read read) {
            this.first = first;
            this.n = n;
            this.read = read;
        }

        boolean dead() { return errors >= MAX_ERRORS; }
    }

    private final List<String> names = new ArrayList<>();
    private final List<Probe> cached = new ArrayList<>(), priority = new ArrayList<>(), normal = new ArrayList<>(),
            rare = new ArrayList<>(), always = new ArrayList<>();
    private final double[] buf = new double[8];
    private double[] last;
    private Probe vbat, intakeCurrent;
    private int limelight = -1;
    private int slot, pi, ni, ri, bg, deadCount;
    private String lastDead;

    String[] channels() { return names.toArray(new String[0]); }
    int deadProbes() { return deadCount; }
    String lastDead() { return lastDead; }

    void watchIntake(boolean on) {
        always.clear();
        if (on && intakeCurrent != null) always.add(intakeCurrent);
    }

    static SensorSweep discover(HardwareMap map, final NavHardware hw) {
        SensorSweep sw = new SensorSweep();
        if (hw.voltage != null) sw.vbat = sw.add(null, o -> o[0] = hw.voltage.getVoltage(), "vbat");
        DcMotorEx[] drive = {hw.fl, hw.fr, hw.bl, hw.br};
        String[] driveNames = {NavHardware.FL, NavHardware.FR, NavHardware.BL, NavHardware.BR};
        for (int i = 0; i < 4; i++) {
            final DcMotorEx m = drive[i];
            if (sw.vbat != null) sw.priority.add(sw.vbat);
            sw.add(sw.priority, o -> o[0] = m.getCurrent(CurrentUnit.AMPS), "current." + driveNames[i]);
        }
        for (final DcMotorEx m : map.getAll(DcMotorEx.class)) {
            if (m == hw.fl || m == hw.fr || m == hw.bl || m == hw.br) continue;
            String n = name(map, m, "motor" + sw.names.size());
            Probe c = sw.add(sw.normal, o -> o[0] = m.getCurrent(CurrentUnit.AMPS), "current." + n);
            if (m == hw.intake) sw.intakeCurrent = c;
            sw.add(sw.cached, o -> { o[0] = m.getCurrentPosition(); o[1] = m.getVelocity(); }, "pos." + n, "vel." + n);
        }
        for (final LynxModule h : map.getAll(LynxModule.class)) {
            String n = "hub." + name(map, h, "addr" + h.getModuleAddress());
            sw.add(sw.normal, o -> o[0] = h.getCurrent(CurrentUnit.AMPS), n + ".current");
            sw.add(sw.rare, o -> o[0] = h.getInputVoltage(VoltageUnit.VOLTS), n + ".voltage");
            sw.add(sw.rare, o -> o[0] = h.getAuxiliaryVoltage(VoltageUnit.VOLTS), n + ".aux_v");
            sw.add(sw.rare, o -> o[0] = h.getTemperature(TempUnit.CELSIUS), n + ".temp_c");
            sw.add(sw.rare, o -> o[0] = h.getGpioBusCurrent(CurrentUnit.AMPS), n + ".gpio_a");
            sw.add(sw.rare, o -> o[0] = h.getI2cBusCurrent(CurrentUnit.AMPS), n + ".i2c_a");
        }
        for (final IMU imu : map.getAll(IMU.class)) {
            String n = "imu." + name(map, imu, "imu");
            sw.add(sw.normal, o -> {
                YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
                o[0] = a.getYaw(AngleUnit.RADIANS);
                o[1] = a.getPitch(AngleUnit.RADIANS);
                o[2] = a.getRoll(AngleUnit.RADIANS);
            }, n + ".yaw", n + ".pitch", n + ".roll");
            sw.add(sw.normal, o -> {
                AngularVelocity v = imu.getRobotAngularVelocity(AngleUnit.RADIANS);
                o[0] = v.xRotationRate;
                o[1] = v.yRotationRate;
                o[2] = v.zRotationRate;
            }, n + ".wx", n + ".wy", n + ".wz");
        }
        for (final AnalogInput a : map.getAll(AnalogInput.class))
            sw.add(sw.cached, o -> o[0] = a.getVoltage(), "analog." + name(map, a, "analog" + sw.names.size()));
        for (final DigitalChannel d : map.getAll(DigitalChannel.class)) {
            try {
                if (d.getMode() != DigitalChannel.Mode.INPUT) continue;
            } catch (RuntimeException e) {
                continue;
            }
            sw.add(sw.cached, o -> o[0] = d.getState() ? 1 : 0, "digital." + name(map, d, "digital" + sw.names.size()));
        }
        for (final TouchSensor t : map.getAll(TouchSensor.class))
            sw.add(sw.cached, o -> o[0] = t.isPressed() ? 1 : 0, "touch." + name(map, t, "touch" + sw.names.size()));
        for (final DistanceSensor d : map.getAll(DistanceSensor.class))
            sw.add(sw.rare, o -> o[0] = d.getDistance(DistanceUnit.INCH), "distance." + name(map, d, "distance" + sw.names.size()));
        for (final NormalizedColorSensor c : map.getAll(NormalizedColorSensor.class)) {
            String n = "color." + name(map, c, "color" + sw.names.size());
            sw.add(sw.rare, o -> {
                NormalizedRGBA v = c.getNormalizedColors();
                o[0] = v.red;
                o[1] = v.green;
                o[2] = v.blue;
                o[3] = v.alpha;
            }, n + ".r", n + ".g", n + ".b", n + ".a");
        }
        if (hw.limelight != null) {
            sw.limelight = sw.names.size();
            sw.names.add("ll.tx");
            sw.names.add("ll.ty");
            sw.names.add("ll.ta");
            sw.names.add("ll.valid");
        }
        sw.last = new double[sw.names.size()];
        java.util.Arrays.fill(sw.last, Double.NaN);
        return sw;
    }

    private Probe add(List<Probe> tier, Read read, String... channelNames) {
        Probe p = new Probe(names.size(), channelNames.length, read);
        for (String n : channelNames) names.add(n);
        if (tier != null) tier.add(p);
        return p;
    }

    private static String name(HardwareMap map, HardwareDevice d, String fallback) {
        Set<String> all = map.getNamesOf(d);
        String n = all.isEmpty() ? fallback : all.iterator().next();
        return n.replaceAll("[^A-Za-z0-9_-]", "_");
    }

    void step(NavHardware hw) {
        NavHardware.Snapshot s = hw.s;
        for (int i = 0; i < cached.size(); i++) run(cached.get(i), s, 0, s.bulkNanos, true);
        boolean intakeAlways = false;
        for (int i = 0; i < always.size(); i++) {
            timed(always.get(i), s);
            intakeAlways |= always.get(i) == intakeCurrent;
        }
        Probe p = next(hw.cmdIntake != 0 && !Double.isNaN(hw.cmdIntake) && !intakeAlways);
        if (p != null) timed(p, s);
    }

    void limelight(NavHardware.Snapshot s, long nanos, double tx, double ty, double ta, boolean valid) {
        if (limelight < 0) return;
        s.addSample(limelight, nanos, tx);
        s.addSample(limelight + 1, nanos, ty);
        s.addSample(limelight + 2, nanos, ta);
        s.addSample(limelight + 3, nanos, valid ? 1 : 0);
    }

    private void timed(Probe p, NavHardware.Snapshot s) {
        long a = System.nanoTime();
        run(p, s, a, 0, false);
    }

    private void run(Probe p, NavHardware.Snapshot s, long a, long stamp, boolean changedOnly) {
        if (p.dead()) return;
        try {
            p.read.read(buf);
        } catch (RuntimeException e) {
            if (++p.errors >= MAX_ERRORS) {
                deadCount++;
                lastDead = names.get(p.first);
            }
            return;
        }
        p.errors = 0;
        long t = changedOnly ? stamp : a + (System.nanoTime() - a) / 2;
        for (int k = 0; k < p.n; k++) {
            double v = buf[k];
            int ch = p.first + k;
            if (changedOnly && (v == last[ch] || (Double.isNaN(v) && Double.isNaN(last[ch])))) continue;
            last[ch] = v;
            s.addSample(ch, t, v);
        }
        if (p == vbat) s.vbat = buf[0];
        else if (p == intakeCurrent) s.intakeCurrent = buf[0];
    }

    private Probe next(boolean intakeOn) {
        boolean background = !normal.isEmpty() || !rare.isEmpty();
        if (slot++ % 4 == 3 && background) {
            if (intakeOn && intakeCurrent != null && !intakeCurrent.dead() && bg++ % 2 == 0) return intakeCurrent;
            for (int tries = normal.size() + rare.size(); tries > 0; tries--) {
                Probe p;
                if (ni < normal.size()) {
                    p = normal.get(ni++);
                } else {
                    ni = 0;
                    if (rare.isEmpty()) continue;
                    p = rare.get(ri++ % rare.size());
                }
                if (!p.dead()) return p;
            }
        }
        for (int tries = priority.size(); tries > 0; tries--) {
            Probe p = priority.get(pi++ % priority.size());
            if (!p.dead()) return p;
        }
        return null;
    }
}

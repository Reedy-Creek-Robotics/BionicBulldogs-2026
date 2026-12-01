package org.firstinspires.ftc.teamcode.opmodes.subsystemtests;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AprilTag;
import org.firstinspires.ftc.vision.VisionPortal;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;

// Simple opmode for driving and reading from both limelight and april tag vision camera
//Thumbsticks to drive and balls that are detected and hive states are in the telemetry text

@TeleOp(name = "BallHiveDrive", group = "Tests")
public class BallHiveDrive extends OpMode {
    static final String LIMELIGHT_NAME = "limelight";

    static final Pose START_POSE = new Pose(7.5, 6.1, Math.toRadians(90));
    static final double CAMERA_AHEAD_IN = 3.75, CAMERA_RIGHT_IN = 0.0;
    static final double EXPOSURE_MS = 10.0;

    static final int HEADER = 12, STRIDE = 6, MAX_BALLS = 20, MAX_SHOWN = 8;
    static final String[] COLOURS = {"yellow POLLEN", "red NECTAR", "blue NECTAR"};
    static final long OLD_RESULT_MS = 500;

    private Follower follower;
    private Limelight3A limelight;
    private AprilTag hive;
    private AprilTag.Teams alliance = AprilTag.Teams.BLUE;
    private Telemetry.Item hiveLine, ballsLine;
    private double motionSeq;

    @Override
    public void init() {
        telemetry.clearAll();
        hiveLine = telemetry.addData("Hive", "--").setRetained(true);
        ballsLine = telemetry.addData("Balls", "--").setRetained(true);

        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
        follower.update();

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(60);
        limelight.start();
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) {
            alliance = AprilTag.Teams.BLUE;
        } else if (gamepad1.b) {
            alliance = AprilTag.Teams.RED;
        }
        hiveLine.setValue("%s alliance (X blue, B red); webcam starts on Play", alliance);
        follower.update();
        readBalls();
        telemetry.update();
    }

    @Override
    public void start() {
        hive = new AprilTag();
        hive.init(alliance, hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        if (gamepad1.optionsWasPressed()) {
            follower.setHeading(START_POSE.heading());
        }
        drive();
        follower.update();
        sendMotion();
        readHive();
        readBalls();
        Pose pose = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f in, heading %.0f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.manual(0, 0, 0);
        follower.drivetrain.stop(true);
        limelight.stop();
        if (hive != null) {
            hive.visionPortal.close();
        }
    }

    private void drive() {
        double h = follower.pose().heading() - START_POSE.heading() + Math.PI / 2;
        double right = gamepad1.left_stick_x, ahead = -gamepad1.left_stick_y;
        follower.manual(right * Math.cos(h) + ahead * Math.sin(h),
                -right * Math.sin(h) + ahead * Math.cos(h), -gamepad1.right_stick_x);
    }

    private void readHive() {
        if (hive.visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            hiveLine.setValue("webcam starting (%s)", hive.visionPortal.getCameraState());
            return;
        }
        hive.hiveGoal(follower.pose().y());
        hiveLine.setValue(hive.hiveState == AprilTag.Hive.Up ? "UP (%s)"
                : hive.hiveState == AprilTag.Hive.Down ? "DOWN or not in view (%s)" : "-- (%s)", alliance);
    }

    private void readBalls() {
        LLStatus status = limelight.getStatus();
        if (status != null) {
            telemetry.addData("Limelight", "pipeline %d, %d fps, %.0f C",
                    status.getPipelineIndex(), (int) status.getFps(), status.getTemp());
        }
        LLResult result = limelight.getLatestResult();
        double[] py = result == null ? null : pythonOutput(result);
        if (py == null || py.length < HEADER) {
            ballsLine.setValue("no ball list from the Limelight (check config name \"%s\" and pipeline)",
                    LIMELIGHT_NAME);
            return;
        }
        int n = Math.min(Math.min(Math.max(0, (int) py[9]), (py.length - HEADER) / STRIDE), MAX_BALLS);
        List<double[]> balls = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            int o = HEADER + STRIDE * i;
            balls.add(new double[]{py[o], py[o + 3], py[o + 5]});
        }
        balls.sort((a, b) -> Double.compare(a[0], b[0]));

        long age = result.getStaleness();
        String old = age > OLD_RESULT_MS ? String.format(" (result %d ms old)", age) : "";
        ballsLine.setValue(n == 0 ? "none in view" + old : n + " in view, nearest first" + old);
        for (int i = 0; i < Math.min(n, MAX_SHOWN); i++) {
            double[] b = balls.get(i);
            int id = (int) b[2];
            telemetry.addData("  " + (id >= 0 && id < COLOURS.length ? COLOURS[id] : "colour " + id),
                    "%.0f in, %.0f deg %s", b[0], Math.abs(b[1]), b[1] >= 0 ? "right" : "left");
        }
        if (n > MAX_SHOWN) {
            telemetry.addLine(String.format("  ...and %d farther", n - MAX_SHOWN));
        }
    }

    private double[] pythonOutput(LLResult result) {
        try {
            JSONArray out = new JSONObject(result.toString()).optJSONArray("PythonOut");
            if (out == null) {
                return null;
            }
            double[] values = new double[out.length()];
            for (int i = 0; i < values.length; i++) {
                values[i] = out.getDouble(i);
            }
            return values;
        } catch (JSONException e) {
            return null;
        }
    }

    private void sendMotion() {
        Velocity v = follower.velocity();
        double heading = follower.pose().heading();
        double yawRight = -Math.toDegrees(v.omega);
        double forward = (v.vx * Math.cos(heading) + v.vy * Math.sin(heading)) * 25.4;
        double right = (v.vx * Math.sin(heading) - v.vy * Math.cos(heading)) * 25.4;
        double omega = Math.toRadians(yawRight);
        motionSeq += 1;
        limelight.updatePythonInputs(yawRight, forward - omega * CAMERA_RIGHT_IN * 25.4,
                right + omega * CAMERA_AHEAD_IN * 25.4, 0.0, EXPOSURE_MS, 0.0, 0.0, motionSeq);
    }
}

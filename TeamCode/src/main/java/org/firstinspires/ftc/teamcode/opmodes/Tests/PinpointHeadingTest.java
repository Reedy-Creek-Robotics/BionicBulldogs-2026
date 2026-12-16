package org.firstinspires.ftc.teamcode.opmodes.Tests;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.BeamBrake;
import org.firstinspires.ftc.teamcode.subsystems.BlackBoard;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRobber;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterGate;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.systems.BallDragging;
import org.firstinspires.ftc.teamcode.systems.FullIntakeHandler;

@TeleOp(name = "PinpointHeadingTest")
public class PinpointHeadingTest extends OpMode {
    public Drivetrain drivetrain;

    Intake intake;
    public Shooter shooter;
    //Used to be positive, but cables were backwards. The correct direction is negative velo
    public static double velocityGoal = -1150;
    public ShooterGate shooterGate;
    public FlowerRobber flowerRobber;
    public boolean flowerStart;
    public Transfer transfer;
    public BallDragging ballDragging;
    public FullIntakeHandler fullIntakeHandler;
    public BeamBrake beamBrake;
    public TelemetryManager panelsTelemetry;

    public void init() {
        //drivetrain init
        drivetrain = new Drivetrain();
        drivetrain.init(hardwareMap);

        //intake init
        intake = new Intake();
        intake.init(hardwareMap);

        //shooter init
        shooter = new Shooter();
        shooter.initialize(hardwareMap);

        // Gate init
        shooterGate = new ShooterGate();
        shooterGate.init(hardwareMap);

        flowerRobber = new FlowerRobber();

        transfer = new Transfer();
        transfer.init(hardwareMap);

        ballDragging = new BallDragging();
        ballDragging.init(intake, transfer);

        fullIntakeHandler = new FullIntakeHandler();
        fullIntakeHandler.init(intake, transfer);

        beamBrake = new BeamBrake();
        beamBrake.init(hardwareMap);

        flowerStart = true;

        drivetrain.setPinpointHeading(BlackBoard.botHeading);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.debug("initialized");
        panelsTelemetry.update(telemetry);
    }

    public void loop() {
        if (gamepad1.circleWasPressed()) {
            drivetrain.setPinpointHeading(90.0);
        }
        if (gamepad1.triangleWasPressed()) {
            drivetrain.setAngleAdjustment(BlackBoard.botHeading);
            drivetrain.setPinpointHeading(BlackBoard.botHeading);
        }

        telemetry.addData("Heading: ", drivetrain.getPinpointHeading());
        telemetry.addData("Blackboard: ", BlackBoard.botHeading);
        telemetry.update();
    }
}

package org.firstinspires.ftc.teamcode.opmodes.TeliOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.navmodel.ModelMove;
import org.firstinspires.ftc.teamcode.subsystems.BeamBrake;
import org.firstinspires.ftc.teamcode.subsystems.BlackBoard;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRobber;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterGate;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.systems.BallDragging;
import org.firstinspires.ftc.teamcode.systems.FullIntakeHandler;

@Configurable
@TeleOp(name = "Integrated Op With Turret")
public class IntegratedOpModeWTurret extends OpMode {
    Drivetrain drivetrain;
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
    public Turret turret;
    public ModelMove follower;
    public Pose startPose;
    public PoseFactory poseFactory;
    public TelemetryManager panelsTelemetry;
    public double xPosition;
    public double yPosition;

    public double heading;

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

        turret = new Turret();
        turret.init(hardwareMap, Turret.Team.RED, telemetry);

        flowerStart = true;

        poseFactory = PoseFactory.degrees();

//        follower = Constants.create(hardwareMap);
//        follower = new ModelMove(this, 48 + (12.25 / 2), 15.5 / 2, 90);
//        startPose = poseFactory.of(48 + (12.25 / 2), 15.5 / 2, 90);

        if (BlackBoard.xPos != 0.0) {
            xPosition = BlackBoard.xPos;
            yPosition = BlackBoard.yPos;
            heading = BlackBoard.botHeading;
        } else {
            xPosition = 48 + (12.25 / 2);
            yPosition = 15.5 / 2;
            heading = 90.0;
        }
        follower = new ModelMove(this, xPosition, yPosition, heading);

        drivetrain.setAngleAdjustment(follower.headingDeg());

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.debug("initialized");
        panelsTelemetry.debug("Blackboard x", xPosition);
        panelsTelemetry.debug("Blackboard y", yPosition);
        panelsTelemetry.debug("Blackboard heading", heading);
        panelsTelemetry.update(telemetry);

    }

    @Override
    public void init_loop() {
        // Loops continuously after INIT until PLAY is pressed
        telemetry.addData("Turret angle", turret.turretEncoder.getCurrentPosition() / turret.encoderTicksPerDegree);
    }

    @Override
    public void loop() {
        if(flowerStart){
            flowerRobber.init(hardwareMap);
            flowerStart = false;

            drivetrain.setAngleAdjustment(heading);
            drivetrain.setPinpointHeading(heading);
        }
        //drivetrain
        double leftStickX = -gamepad1.left_stick_x;
        double leftStickY = -gamepad1.left_stick_y;
        double rightStickX = gamepad1.right_stick_x;

        leftStickX = (leftStickX * leftStickX) * Math.signum(leftStickX);
        leftStickY = (leftStickY * leftStickY) * Math.signum(leftStickY);
        rightStickX = (rightStickX * rightStickX) * Math.signum(rightStickX);

        drivetrain.driveFieldRelative(leftStickX, leftStickY, rightStickX);

        //take out once we are done PIDF tuning
        shooter.shooterDriveMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(shooter.P,shooter.I,shooter.D,shooter.F));


        //intake
//        if(gamepad1.rightBumperWasPressed()){
//            //Uncomment the line bellow and comment everything else in the if statement to lock transfer to the intake
////            ballDragging.fullIntakeInToggle();
//            intake.ToggleForward();
//            if (transfer.getState() != Transfer.TransferStates.INTAKE) {
//                transfer.setModeStop();
//            }
//        }
//        if(gamepad1.leftBumperWasPressed() ){
//            ballDragging.fullIntakeOutToggle();
//        }
        if (shooterGate.getGateState() != ShooterGate.GateStates.inactive) {
            beamBrake.resetBalls();
        }
        beamBrake.loop(intake.getIntakeState() == Intake.IntakeStates.BACKWARD);
        fullIntakeHandler.loop(gamepad1.leftBumperWasPressed(), gamepad1.rightBumperWasPressed(), beamBrake);

        //shooter
        if(gamepad1.dpadUpWasPressed()) {
            velocityGoal = velocityGoal + 25;
            shooter.setVel(velocityGoal);
        }

        if(gamepad1.dpadDownWasPressed()){
            velocityGoal = velocityGoal - 25;
            shooter.setVel(velocityGoal);
        }

        //shooter on/off
        if (gamepad1.squareWasPressed()){
            shooter.setVel(velocityGoal);
        }
        if(gamepad1.triangleWasPressed()){
            shooter.setVel(0);
        }

        // Gate
        if(gamepad1.crossWasPressed()){
            ballDragging.fullIntakeIn();
            shooterGate.open();
        }
        shooterGate.updateLoop();

        if(gamepad1.optionsWasPressed()){
            drivetrain.resetPinpoint();
        }

        if (gamepad1.shareWasPressed()) {
            turret.findZero();
        }

        if(gamepad1.circleWasPressed()){
            flowerRobber.toggleState();
        }

        follower.update();
        double[] turretState = turret.updateTurret(poseFactory.of(follower.x(), follower.y(), follower.headingDeg()));

        ShooterGate.GateStates gateState = shooterGate.getGateState();

        // Telemetry
        panelsTelemetry.debug("Gate State: " , gateState);
        panelsTelemetry.debug("Intake State: ", intake.getIntakeState());
        panelsTelemetry.debug("Requested Shooter Vel: ", velocityGoal);
        panelsTelemetry.debug("Actual Shooter Vel: ", shooter.getMotorVelocity());
        panelsTelemetry.debug("Heading: ", drivetrain.getPinpointHeading());
        panelsTelemetry.debug("Flower Intake: ", flowerRobber.getState());
        panelsTelemetry.debug("Shooter P: ", Shooter.P);
        panelsTelemetry.debug("Shooter I: ", Shooter.I);
        panelsTelemetry.debug("Shooter D: ", Shooter.D);
        panelsTelemetry.debug("Shooter F: ", Shooter.F);
        PIDFCoefficients PIDF = shooter.getPIDF();
        telemetry.addData("Velocity PIDF", "P:%.3f I:%.3f D:%.3f F:%.3f",
                PIDF.p, PIDF.i, PIDF.d, PIDF.f);
        panelsTelemetry.debug("Beam State: ", beamBrake.lastState);
        panelsTelemetry.debug("Ball Count: ", beamBrake.ballCount);
        panelsTelemetry.debug("Follower x: ", follower.x());
        panelsTelemetry.debug("Follower y: ", follower.y());
        panelsTelemetry.debug("Aim Side: ", turret.hiveSide);
        panelsTelemetry.addData("Turret Power", turretState[0]);
        panelsTelemetry.addData("Turret Error", turretState[1]);
        panelsTelemetry.addData("Turret Angle Goal", turret.angleGoal);
        panelsTelemetry.addData("Shooter Error", velocityGoal - shooter.getMotorVelocity());
        panelsTelemetry.addData("Requested V", velocityGoal);
        panelsTelemetry.addData("Actual", shooter.getMotorVelocity());
        panelsTelemetry.update(telemetry);
    }
}

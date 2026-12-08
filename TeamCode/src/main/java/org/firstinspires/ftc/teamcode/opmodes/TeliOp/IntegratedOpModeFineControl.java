package org.firstinspires.ftc.teamcode.opmodes.TeliOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRobber;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterGate;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.systems.BallDragging;

@Configurable
@TeleOp(name = "IntegratedOpModeFineControl")
public class IntegratedOpModeFineControl extends OpMode {
    Drivetrain drivetrain;
    Intake intake;
    public Shooter shooter;
//Used to be positive, but cables were backwards. The correct direction is negative velo
    public static double velocityGoal = -1200;
    public ShooterGate shooterGate;
    public FlowerRobber flowerRobber;
    public boolean flowerStart;
    public Transfer transfer;
    public BallDragging ballDragging;

    public TelemetryManager panelsTelemetry;
    //public DcMotor turretMotor;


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

        flowerStart = true;

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.debug("initialized");
        panelsTelemetry.update(telemetry);

    }

    public void loop() {
        if(flowerStart){
            flowerRobber.init(hardwareMap);
            flowerStart = false;
        }
        //drivetrain
        double leftStickX = -gamepad1.left_stick_x;
        double leftStickY = -gamepad1.left_stick_y;
        double rightStickX = gamepad1.right_stick_x;

        leftStickX = (leftStickX * leftStickX) * Math.signum(leftStickX);
        leftStickY = (leftStickY * leftStickY) * Math.signum(leftStickY);
        rightStickX = (rightStickX * rightStickX) * Math.signum(rightStickX);

        drivetrain.driveFieldRelative(leftStickX, leftStickY, rightStickX);

        //intake
        if(gamepad1.rightBumperWasPressed()){
            //Uncomment the line bellow and comment everything else in the if statement to lock transfer to the intake
//            ballDragging.fullIntakeInToggle();
            intake.ToggleForward();
            if (transfer.getState() != Transfer.TransferStates.INTAKE) {
                transfer.setModeStop();
            }
        }
        if(gamepad1.leftBumperWasPressed() ){
            ballDragging.fullIntakeOutToggle();
        }

        //shooter
        if(gamepad1.dpadUpWasPressed()) {
            velocityGoal = velocityGoal + 50;
            shooter.setVel(velocityGoal);
        }

        if(gamepad1.dpadDownWasPressed()){
            velocityGoal = velocityGoal - 50;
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
        shooterGate.updateLoop(transfer);

        if(gamepad1.optionsWasPressed()){
            drivetrain.resetPinpoint();
        }

        if(gamepad1.circleWasPressed()){
            flowerRobber.toggleState();
        }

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
        panelsTelemetry.addData("Error", velocityGoal - shooter.getMotorVelocity());
        panelsTelemetry.addData("Requested V", velocityGoal);
        panelsTelemetry.addData("Actual", shooter.getMotorVelocity());
        panelsTelemetry.update(telemetry);
    }
}

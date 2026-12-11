package org.firstinspires.ftc.teamcode.opmodes.Tests;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.BeamBrake;

@TeleOp(name = "Beam Break Test")
public class BeamBreakTest extends OpMode {
    public TelemetryManager panelsTelemetry;
    public BeamBrake beamBrake;

    @Override
    public void init() {
        beamBrake = new BeamBrake();
        beamBrake.init(hardwareMap);
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.update(telemetry);
    }
    @Override
    public void loop() {
        boolean beamState = beamBrake.loop(false);
        panelsTelemetry.addData("Beam State", beamState ? 1 : 0);
        panelsTelemetry.debug("Beam State: ", beamState);
        panelsTelemetry.debug("Ball Count: ", beamBrake.ballCount);
        panelsTelemetry.update(telemetry);
    }
}

package org.firstinspires.ftc.teamcode.commands;

import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.teamcode.Configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.lib.Command;

// Nudges the tuning speed once per press. Requires no subsystem, so it never interrupts a running flywheel.
public class ChangeTestVelocity extends Command {

    private final DoubleSupplier changeRpm;

    public ChangeTestVelocity(DoubleSupplier changeRpm) {
        this.changeRpm = changeRpm;
    }

    @Override
    public void initialize() {
        ShooterConfig.TEST_RPM = Math.max(0, ShooterConfig.TEST_RPM + changeRpm.getAsDouble());
    }
}

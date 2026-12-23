package org.firstinspires.ftc.teamcode.commands;

import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.teamcode.lib.Command;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

// Holds the flywheel at a target RPM until interrupted or cancelled; the PID loop is in periodic().
public class SetShooterVelocity extends Command {

    private final ShooterSubsystem shooter;
    private final DoubleSupplier rpm;

    public SetShooterVelocity(ShooterSubsystem shooter, DoubleSupplier rpm) {
        this.shooter = shooter;
        this.rpm = rpm;
        addRequirements(shooter);
    }

    @Override
    public void execute() {
        shooter.setTargetRpm(rpm.getAsDouble());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

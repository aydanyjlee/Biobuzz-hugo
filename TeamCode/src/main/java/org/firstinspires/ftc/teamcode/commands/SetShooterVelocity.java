package org.firstinspires.ftc.teamcode.commands;

import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.teamcode.lib.Command;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

// Holds the flywheel at a target velocity until interrupted or cancelled; the PID loop is in periodic().
public class SetShooterVelocity extends Command {

    private final ShooterSubsystem shooter;
    private final DoubleSupplier velocity;

    public SetShooterVelocity(ShooterSubsystem shooter, DoubleSupplier velocity) {
        this.shooter = shooter;
        this.velocity = velocity;
        addRequirements(shooter);
    }

    @Override
    public void execute() {
        shooter.setTargetVelocity(velocity.getAsDouble());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

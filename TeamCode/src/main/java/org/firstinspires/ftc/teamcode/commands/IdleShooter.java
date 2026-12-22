package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.lib.Command;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

// Default command: keeps the flywheel turning at low power so it spins up faster.
public class IdleShooter extends Command {

    private final ShooterSubsystem shooter;

    public IdleShooter(ShooterSubsystem shooter) {
        this.shooter = shooter;
        addRequirements(shooter);
    }

    @Override
    public void execute() {
        shooter.idle();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

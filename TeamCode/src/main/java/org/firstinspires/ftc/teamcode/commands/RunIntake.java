package org.firstinspires.ftc.teamcode.commands;

import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.teamcode.lib.Command;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

// Runs the intake roller and indexer while held; bind with whenActive and whenInactive on the same instance.
public class RunIntake extends Command {

    private final IntakeSubsystem intake;
    private final DoubleSupplier intakePower;
    private final DoubleSupplier indexPower;

    public RunIntake(IntakeSubsystem intake, DoubleSupplier intakePower, DoubleSupplier indexPower) {
        this.intake = intake;
        this.intakePower = intakePower;
        this.indexPower = indexPower;
        addRequirements(intake);
    }

    @Override
    public void execute() {
        intake.setPowers(intakePower.getAsDouble(), indexPower.getAsDouble());
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
    }
}

package org.firstinspires.ftc.teamcode.commands;

import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.teamcode.lib.Command;
import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem;

// Moves the flower servos and finishes immediately (no position feedback to wait on).
public class SetFlowerPosition extends Command {

    private final FlowerSubsystem flower;
    private final DoubleSupplier position;

    // Reads the position from Configs at press-time, so it reflects live Dashboard edits.
    public SetFlowerPosition(FlowerSubsystem flower, DoubleSupplier position) {
        this.flower = flower;
        this.position = position;
        addRequirements(flower);
    }

    @Override
    public void initialize() {
        flower.setPosition(position.getAsDouble());
    }
}

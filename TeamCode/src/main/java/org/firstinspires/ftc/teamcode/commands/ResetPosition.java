package org.firstinspires.ftc.teamcode.commands;

import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.teamcode.lib.Command;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;

// Sets the robot's field position to a known spot, such as a corner it is squared up in. Takes red values.
public class ResetPosition extends Command {

    private final PinpointSubsystem pinpoint;
    private final String name;
    private final DoubleSupplier xCm;
    private final DoubleSupplier yCm;
    private final DoubleSupplier headingDegrees;

    public ResetPosition(PinpointSubsystem pinpoint, String name,
                         DoubleSupplier xCm, DoubleSupplier yCm, DoubleSupplier headingDegrees) {
        this.pinpoint = pinpoint;
        this.name = name;
        this.xCm = xCm;
        this.yCm = yCm;
        this.headingDegrees = headingDegrees;
        addRequirements(pinpoint);
    }

    @Override
    public void initialize() {
        pinpoint.resetPosition(name, xCm.getAsDouble(), yCm.getAsDouble(), headingDegrees.getAsDouble());
    }
}

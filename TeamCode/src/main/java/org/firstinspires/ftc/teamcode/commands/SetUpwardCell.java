package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.lib.Command;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;

// Tells the robot which CELL of our HIVE is facing up, since the Pinpoint can't see a tip.
public class SetUpwardCell extends Command {

    private final PinpointSubsystem pinpoint;
    private final boolean farCellUp;

    public SetUpwardCell(PinpointSubsystem pinpoint, boolean farCellUp) {
        this.pinpoint = pinpoint;
        this.farCellUp = farCellUp;
        addRequirements(pinpoint);
    }

    @Override
    public void initialize() {
        pinpoint.setFarCellUp(farCellUp);
    }
}

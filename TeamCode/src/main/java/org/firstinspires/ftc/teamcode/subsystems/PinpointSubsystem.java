package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Configs.PinpointConfig;
import org.firstinspires.ftc.teamcode.lib.Subsystem;

// Tracks the robot's position with a goBILDA Pinpoint, relative to where it was when init was pressed:
// +X forward, +Y left, heading counterclockwise-positive.
public class PinpointSubsystem extends Subsystem {

    private final GoBildaPinpointDriver pinpoint;

    // The robot must be still during init: the reset recalibrates the gyro for about 0.25 s.
    public PinpointSubsystem(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PinpointConfig.DEVICE_NAME);
        pinpoint.setOffsets(PinpointConfig.X_POD_OFFSET_MM, PinpointConfig.Y_POD_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(PinpointConfig.POD_TYPE);
        pinpoint.setEncoderDirections(PinpointConfig.X_POD_DIRECTION, PinpointConfig.Y_POD_DIRECTION);
        pinpoint.resetPosAndIMU();
    }

    public double getXInches() {
        return pinpoint.getPosX(DistanceUnit.INCH);
    }

    public double getYInches() {
        return pinpoint.getPosY(DistanceUnit.INCH);
    }

    public double getHeadingDegrees() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    // Adds the position lines; the OpMode still calls telemetry.update().
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("x (in)", "%.1f", getXInches());
        telemetry.addData("y (in)", "%.1f", getYInches());
        telemetry.addData("heading (deg)", "%.1f", getHeadingDegrees());
        telemetry.addData("pinpoint status", pinpoint.getDeviceStatus());
    }

    // The getters return the values from the last update().
    @Override
    public void periodic() {
        pinpoint.update();
    }
}

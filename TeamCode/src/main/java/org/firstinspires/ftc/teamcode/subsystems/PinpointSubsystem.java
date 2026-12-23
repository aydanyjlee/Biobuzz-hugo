package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Configs.FieldConfig;
import org.firstinspires.ftc.teamcode.Configs.PinpointConfig;
import org.firstinspires.ftc.teamcode.lib.Subsystem;

// Tracks the robot's field position with a goBILDA Pinpoint, starting from the FieldConfig start
// position, and its distance to the CELL we shoot at. Axes are described in FieldConfig.
public class PinpointSubsystem extends Subsystem {

    private final GoBildaPinpointDriver pinpoint;
    private final ElapsedTime sinceGoodHeading = new ElapsedTime();

    private double headingDegrees;
    private boolean hasHeading;
    private boolean lastReadingGood;

    private final ElapsedTime sinceGoodPosition = new ElapsedTime();
    private double xCm;
    private double yCm;
    private boolean hasPosition;
    private boolean positionLost;
    private boolean farCellUp = FieldConfig.FAR_CELL_UP_AT_START;

    // The robot must be still during init: the reset recalibrates the gyro for about 0.25 s.
    public PinpointSubsystem(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PinpointConfig.DEVICE_NAME);
        pinpoint.setOffsets(PinpointConfig.X_POD_OFFSET_CM, PinpointConfig.Y_POD_OFFSET_CM, DistanceUnit.CM);
        pinpoint.setEncoderResolution(PinpointConfig.POD_TYPE);
        pinpoint.setEncoderDirections(PinpointConfig.X_POD_DIRECTION, PinpointConfig.Y_POD_DIRECTION);
        pinpoint.resetPosAndIMU();
    }

    public double getXCm() {
        return xCm;
    }

    public double getYCm() {
        return yCm;
    }

    public void setFarCellUp(boolean farCellUp) {
        this.farCellUp = farCellUp;
    }

    // Floor distance from the robot's center to our upward CELL, or NaN if the position is unknown.
    public double getDistanceToCellCm() {
        if (!hasPosition || positionLost) {
            return Double.NaN;
        }
        double cellXCm = farCellUp ? FieldConfig.CELL_X_CM : -FieldConfig.CELL_X_CM;
        return Math.hypot(cellXCm - xCm, FieldConfig.HIVE_Y_CM - yCm);
    }

    // Heading since init. Last good value; an unplugged Pinpoint reads as 0, so bad readings are never returned.
    public double getHeadingDegrees() {
        return headingDegrees;
    }

    // Rides out brief bad readings. A slow loop alone never counts as a lost Pinpoint.
    public boolean isHeadingReady() {
        return hasHeading
                && (lastReadingGood || sinceGoodHeading.seconds() < PinpointConfig.HEADING_TIMEOUT_SECONDS);
    }

    // Adds the position lines; the OpMode still calls telemetry.update().
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("x (cm)", "%.1f", getXCm());
        telemetry.addData("y (cm)", "%.1f", getYCm());
        telemetry.addData("heading (deg)", "%.1f",
                AngleUnit.normalizeDegrees(getHeadingDegrees() + FieldConfig.START_HEADING_DEGREES));
        telemetry.addData("distance to CELL (cm)", "%.1f", getDistanceToCellCm());
        telemetry.addData("upward CELL", farCellUp ? "far" : "audience");
        telemetry.addData("pinpoint status", pinpoint.getDeviceStatus());
    }

    @Override
    public void periodic() {
        pinpoint.update();
        lastReadingGood = statusAllowsHeading();
        if (lastReadingGood) {
            headingDegrees = pinpoint.getHeading(AngleUnit.DEGREES);
            hasHeading = true;
            sinceGoodHeading.reset();
        }
        updatePosition();
    }

    private void updatePosition() {
        boolean good = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        if (good && !positionLost) {
            double sinceStartXCm = pinpoint.getPosX(DistanceUnit.CM);
            double sinceStartYCm = pinpoint.getPosY(DistanceUnit.CM);
            double cos = Math.cos(Math.toRadians(FieldConfig.START_HEADING_DEGREES));
            double sin = Math.sin(Math.toRadians(FieldConfig.START_HEADING_DEGREES));
            xCm = FieldConfig.START_X_CM + sinceStartXCm * cos - sinceStartYCm * sin;
            yCm = FieldConfig.START_Y_CM + sinceStartXCm * sin + sinceStartYCm * cos;
            hasPosition = true;
            sinceGoodPosition.reset();
        } else if (hasPosition && sinceGoodPosition.seconds() > PinpointConfig.POSITION_TIMEOUT_SECONDS) {
            // Movement was missed, or the Pinpoint restarted from 0.
            positionLost = true;
        }
    }

    // Pod faults only affect x/y; heading comes from the Pinpoint's gyro.
    private boolean statusAllowsHeading() {
        switch (pinpoint.getDeviceStatus()) {
            case READY:
            case FAULT_X_POD_NOT_DETECTED:
            case FAULT_Y_POD_NOT_DETECTED:
            case FAULT_NO_PODS_DETECTED:
                return true;
            default:
                return false;
        }
    }
}

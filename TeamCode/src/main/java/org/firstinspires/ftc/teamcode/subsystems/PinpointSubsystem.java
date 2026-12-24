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
// position or the last corner reset, and its distance to the CELL we shoot at. Axes are in FieldConfig,
// whose red values are turned 180 degrees about the field center for blue.
public class PinpointSubsystem extends Subsystem {

    private final GoBildaPinpointDriver pinpoint;
    private final boolean blueAlliance;
    private final ElapsedTime sinceGoodHeading = new ElapsedTime();

    private double headingDegrees;
    private boolean hasHeading;
    private boolean lastReadingGood;

    private final ElapsedTime sinceGoodPosition = new ElapsedTime();
    private double xCm;
    private double yCm;
    private boolean hasPosition;
    private boolean positionLost;
    private boolean lastPositionGood;
    private double rawXCm;
    private double rawYCm;

    // Field position = this offset + the Pinpoint's own x/y turned by rotationDegrees.
    private double offsetXCm;
    private double offsetYCm;
    private double rotationDegrees;
    private String lastReset = "none";

    private boolean farCellUp;

    // The robot must be still during init: the reset recalibrates the gyro for about 0.25 s.
    public PinpointSubsystem(HardwareMap hardwareMap, boolean blueAlliance) {
        this.blueAlliance = blueAlliance;
        offsetXCm = forAlliance(FieldConfig.START_X_CM);
        offsetYCm = forAlliance(FieldConfig.START_Y_CM);
        rotationDegrees = headingForAlliance(FieldConfig.START_HEADING_DEGREES);
        // Matches start with the red HIVE's audience CELL up and the blue HIVE's far CELL up.
        farCellUp = blueAlliance;

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PinpointConfig.DEVICE_NAME);
        sendSettings();
        pinpoint.resetPosAndIMU();
    }

    private void sendSettings() {
        pinpoint.setOffsets(PinpointConfig.X_POD_OFFSET_CM, PinpointConfig.Y_POD_OFFSET_CM, DistanceUnit.CM);
        pinpoint.setEncoderResolution(PinpointConfig.POD_TYPE);
        pinpoint.setEncoderDirections(PinpointConfig.X_POD_DIRECTION, PinpointConfig.Y_POD_DIRECTION);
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

    // Tells the robot where it really is, given the red position. The Pinpoint's own values are left alone,
    // so driving isn't affected.
    public void resetPosition(String name, double redXCm, double redYCm, double redHeadingDegrees) {
        if (!lastPositionGood) {
            lastReset = name + " FAILED, press again";
            return;
        }
        if (positionLost) {
            // It may have lost power, which wipes its settings.
            sendSettings();
        }
        rotationDegrees = headingForAlliance(redHeadingDegrees) - headingDegrees;
        xCm = forAlliance(redXCm);
        yCm = forAlliance(redYCm);
        offsetXCm = xCm - rotatedXCm();
        offsetYCm = yCm - rotatedYCm();
        hasPosition = true;
        positionLost = false;
        sinceGoodPosition.reset();
        lastReset = name;
    }

    // Floor distance from the robot's center to our upward CELL, or NaN if the position is unknown.
    public double getDistanceToCellCm() {
        if (!hasPosition || positionLost) {
            return Double.NaN;
        }
        double cellXCm = farCellUp ? FieldConfig.CELL_X_CM : -FieldConfig.CELL_X_CM;
        return Math.hypot(cellXCm - xCm, forAlliance(FieldConfig.HIVE_Y_CM) - yCm);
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
        telemetry.addData("alliance", blueAlliance ? "BLUE" : "RED");
        telemetry.addData("x (cm)", "%.1f", getXCm());
        telemetry.addData("y (cm)", "%.1f", getYCm());
        telemetry.addData("heading (deg)", "%.1f",
                AngleUnit.normalizeDegrees(getHeadingDegrees() + rotationDegrees));
        telemetry.addData("position", hasPosition && !positionLost ? "ok" : "LOST, reset in a corner");
        telemetry.addData("last corner reset", lastReset);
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
        lastPositionGood = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        if (lastPositionGood) {
            rawXCm = pinpoint.getPosX(DistanceUnit.CM);
            rawYCm = pinpoint.getPosY(DistanceUnit.CM);
        }
        if (lastPositionGood && !positionLost) {
            xCm = offsetXCm + rotatedXCm();
            yCm = offsetYCm + rotatedYCm();
            hasPosition = true;
            sinceGoodPosition.reset();
        } else if (hasPosition && sinceGoodPosition.seconds() > PinpointConfig.POSITION_TIMEOUT_SECONDS) {
            // Movement was missed, or the Pinpoint restarted from 0.
            positionLost = true;
        }
    }

    private double forAlliance(double redCm) {
        return blueAlliance ? -redCm : redCm;
    }

    private double headingForAlliance(double redDegrees) {
        return blueAlliance ? redDegrees + 180 : redDegrees;
    }

    private double rotatedXCm() {
        double radians = Math.toRadians(rotationDegrees);
        return rawXCm * Math.cos(radians) - rawYCm * Math.sin(radians);
    }

    private double rotatedYCm() {
        double radians = Math.toRadians(rotationDegrees);
        return rawXCm * Math.sin(radians) + rawYCm * Math.cos(radians);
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

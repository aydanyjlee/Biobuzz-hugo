package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Configs.DrivetrainConfig;
import org.firstinspires.ftc.teamcode.lib.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.Subsystem;

// Mecanum drivetrain with field-centric control from the Pinpoint's heading. The hub's built-in IMU
// is the backup, and is only read while the Pinpoint has no good heading.
public class DrivetrainSubsystem extends Subsystem {

    private final MecanumDrive mecanumDrive;
    private final IMU imu;
    private final DoubleSupplier pinpointHeadingDegrees;
    private final BooleanSupplier pinpointReady;

    // Pinpoint heading that counts as "forward". Kept here so resets don't disturb its x/y tracking.
    private double pinpointForwardDegrees;
    private boolean usingPinpoint = true;
    private double headingDegrees;

    public DrivetrainSubsystem(HardwareMap hardwareMap, DoubleSupplier pinpointHeadingDegrees, BooleanSupplier pinpointReady) {
        this.pinpointHeadingDegrees = pinpointHeadingDegrees;
        this.pinpointReady = pinpointReady;

        DcMotor frontLeft = hardwareMap.get(DcMotor.class, DrivetrainConfig.FRONT_LEFT_NAME);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, DrivetrainConfig.FRONT_RIGHT_NAME);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, DrivetrainConfig.BACK_LEFT_NAME);
        DcMotor backRight = hardwareMap.get(DcMotor.class, DrivetrainConfig.BACK_RIGHT_NAME);

        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        mecanumDrive = new MecanumDrive(frontLeft, frontRight, backLeft, backRight);

        imu = hardwareMap.get(IMU.class, DrivetrainConfig.IMU_NAME);
        imu.initialize(
                new IMU.Parameters(
                        new RevHubOrientationOnRobot(
                                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                                RevHubOrientationOnRobot.UsbFacingDirection.UP
                        )
                )
        );
        // The Pinpoint also zeroes at init, so both headings start from the same "forward".
        imu.resetYaw();
    }

    // Rotates here rather than in MecanumDrive because the strafe correction must be applied after
    // rotation, along the robot's own strafe axis; hence the 0 heading passed below.
    public void driveFieldCentric(double forward, double strafe, double turn) {
        updateHeading();
        double cos = Math.cos(Math.toRadians(-headingDegrees));
        double sin = Math.sin(Math.toRadians(-headingDegrees));
        double robotStrafe = (strafe * cos - forward * sin) * DrivetrainConfig.STRAFE_MULTIPLIER;
        double robotForward = strafe * sin + forward * cos;

        mecanumDrive.driveFieldCentric(robotStrafe, robotForward, turn, 0);
    }

    // Stops the drivetrain.
    public void stop() {
        mecanumDrive.stop();
    }

    // Makes the current direction "forward" for driving, on both heading sources.
    public void resetImu() {
        imu.resetYaw();
        usingPinpoint = pinpointReady.getAsBoolean();
        if (usingPinpoint) {
            pinpointForwardDegrees = pinpointHeadingDegrees.getAsDouble();
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("drive heading (deg)", "%.1f", AngleUnit.normalizeDegrees(headingDegrees));
        telemetry.addData("heading source", usingPinpoint ? "pinpoint" : "HUB IMU (backup)");
    }

    private void updateHeading() {
        if (!pinpointReady.getAsBoolean()) {
            usingPinpoint = false;
            headingDegrees = hubHeadingDegrees();
            return;
        }
        if (!usingPinpoint) {
            // The Pinpoint may have restarted from 0, so line it up with the hub before trusting it again.
            pinpointForwardDegrees = pinpointHeadingDegrees.getAsDouble() - hubHeadingDegrees();
            usingPinpoint = true;
        }
        headingDegrees = pinpointHeadingDegrees.getAsDouble() - pinpointForwardDegrees;
    }

    private double hubHeadingDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Configs.DrivetrainConfig;
import org.firstinspires.ftc.teamcode.lib.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.Subsystem;

// Mecanum drivetrain with field-centric control via the hub's built-in IMU.
public class DrivetrainSubsystem extends Subsystem {

    private final MecanumDrive mecanumDrive;
    private final IMU imu;

    public DrivetrainSubsystem(HardwareMap hardwareMap) {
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
    }

    // Rotates here rather than in MecanumDrive because the strafe correction must be applied after
    // rotation, along the robot's own strafe axis; hence the 0 heading passed below.
    public void driveFieldCentric(double forward, double strafe, double turn) {
        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double cos = Math.cos(-heading);
        double sin = Math.sin(-heading);
        double robotStrafe = (strafe * cos - forward * sin) * DrivetrainConfig.STRAFE_MULTIPLIER;
        double robotForward = strafe * sin + forward * cos;

        mecanumDrive.driveFieldCentric(robotStrafe, robotForward, turn, 0);
    }

    // Stops the drivetrain.
    public void stop() {
        mecanumDrive.stop();
    }

    // Resets the IMU's heading.
    public void resetImu() {
        imu.resetYaw();
    }
}

package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;

// Single source of truth for match-day tuning: hardware names and all tunable constants.
@Config
public final class Configs {

    private Configs() {}

    @Config
    public static class ShooterConfig {
        public static final String LEFT_MOTOR_NAME = "shooterL";
        public static final String RIGHT_MOTOR_NAME = "shooterR";

        // Hub PIDF gains from the OnBot Java version (82.5 / 0 / 0.05 / 13.191) divided by 32767,
        // since the hub's output is a 16-bit integer and ours is motor power in [-1, 1].
        public static double kP = 0.00252;
        public static double kI = 0.0;
        public static double kD = 0.0000015;
        public static double kF = 0.0004026;

        public static double SHOOT_VELOCITY = 1337.5;
        public static double IDLE_POWER = 0.25;
        public static double VELOCITY_TOLERANCE = 40;
    }

    // Positive roller power pulls in; negative index power feeds the shooter.
    @Config
    public static class IntakeConfig {
        public static final String INTAKE_MOTOR_NAME = "intake";
        public static final String INDEX_MOTOR_NAME = "index";

        public static double INTAKE_ROLLER_POWER = 0.9;
        public static double INTAKE_INDEX_POWER = 0.25;

        public static double FEED_ROLLER_POWER = 0.8;
        public static double FEED_INDEX_POWER = -0.8;

        public static double EJECT_ROLLER_POWER = -0.8;
        public static double EJECT_INDEX_POWER = 0.815;
    }

    // Left servo positions; the right servo mirrors them (1 - position).
    @Config
    public static class FlowerConfig {
        public static final String LEFT_SERVO_NAME = "flowerL";
        public static final String RIGHT_SERVO_NAME = "flowerR";

        public static double LOW_POSITION = 0.0;
        public static double MID_POSITION = 0.33;
        public static double HIGH_POSITION = 0.67;
    }

    @Config
    public static class DrivetrainConfig {
        public static final String FRONT_LEFT_NAME = "FL";
        public static final String FRONT_RIGHT_NAME = "FR";
        public static final String BACK_LEFT_NAME = "BL";
        public static final String BACK_RIGHT_NAME = "BR";
        public static final String IMU_NAME = "imu";

        // Counteracts imperfect strafing.
        public static double STRAFE_MULTIPLIER = 1.1;
    }

    // Sent to the Pinpoint once at init, so re-init the OpMode after changing these.
    @Config
    public static class PinpointConfig {
        public static final String DEVICE_NAME = "pinpoint";

        // TODO: measure on the robot, from its center to each pod.
        // X (forward) pod: left of center is positive. Y (strafe) pod: ahead of center is positive.
        public static double X_POD_OFFSET_MM = 0.0;
        public static double Y_POD_OFFSET_MM = 0.0;

        // TODO: confirm. X must increase driving forward, Y must increase strafing left.
        public static GoBildaOdometryPods POD_TYPE = GoBildaOdometryPods.goBILDA_4_BAR_POD;
        public static EncoderDirection X_POD_DIRECTION = EncoderDirection.FORWARD;
        public static EncoderDirection Y_POD_DIRECTION = EncoderDirection.FORWARD;
    }
}

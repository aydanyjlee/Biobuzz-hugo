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

        // Bare goBILDA Yellow Jacket motor (6000 RPM, no gearbox), so all speeds are motor RPM.
        public static double TICKS_PER_REV = 28;

        // Power per RPM of error. Same response as the OnBot Java hub gains (82.5 / 0 / 0.05 / 13.191).
        public static double kP = 0.001176;
        public static double kI = 0.0;
        public static double kD = 0.0000007;
        public static double kF = 0.00018788;

        // Speed by distance, closest first. Paste both lines from the "Code" tab of the shot sheet.
        public static double[] SHOT_DISTANCES_CM = {};
        public static double[] SHOT_RPMS = {};

        // Turn on once the table above and every FieldConfig TODO are filled in and checked.
        public static boolean USE_DISTANCE_TABLE = false;

        // Used when the table is off or empty, or the distance is unknown.
        public static double SHOOT_RPM = 2866;

        // Shooter Tuning only: starting speed and how much each D-pad press changes it.
        public static double TEST_RPM = 2866;
        public static double TEST_COARSE_STEP_RPM = 100;
        public static double TEST_FINE_STEP_RPM = 20;

        public static double IDLE_POWER = 0.25;
        public static double RPM_TOLERANCE = 86;

        // If one encoder reads 0 while the other is above this, its cable is treated as unplugged.
        public static double ENCODER_FAULT_RPM = 300;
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
        public static double X_POD_OFFSET_CM = 0.0;
        public static double Y_POD_OFFSET_CM = 0.0;

        public static GoBildaOdometryPods POD_TYPE = GoBildaOdometryPods.goBILDA_4_BAR_POD;

        // TODO: confirm. X must increase driving forward, Y must increase strafing left.
        public static EncoderDirection X_POD_DIRECTION = EncoderDirection.FORWARD;
        public static EncoderDirection Y_POD_DIRECTION = EncoderDirection.FORWARD;

        // How long without a good reading before driving falls back to the hub IMU.
        public static double HEADING_TIMEOUT_SECONDS = 0.1;

        // Longer than this without a good reading and x/y can't be trusted again until a corner reset or init.
        public static double POSITION_TIMEOUT_SECONDS = 0.5;
    }

    // Field positions seen from the audience: (0, 0) is the field center, +X is away from the
    // audience, +Y is left, and heading 0 faces away from the audience (counterclockwise-positive).
    // Enter RED values only. Blue TeleOp turns them 180 degrees, because the field is symmetric that way.
    @Config
    public static class FieldConfig {
        // TODO: where the robot's center is, and which way it faces, when init is pressed. Read at init only.
        public static double START_X_CM = 0.0;
        public static double START_Y_CM = 0.0;
        public static double START_HEADING_DEGREES = 0.0;

        // Corner resets: the robot's center when pushed flush into the corner, facing away from the audience.
        // TODO: replace 156 (a guess: 179 cm from field center to wall, minus half of an 18 in robot).
        public static double LOADING_CORNER_X_CM = 156.0;
        public static double LOADING_CORNER_Y_CM = 156.0;
        public static double LOADING_CORNER_HEADING_DEGREES = 0.0;

        public static double GARDEN_CORNER_X_CM = -156.0;
        public static double GARDEN_CORNER_Y_CM = 156.0;
        public static double GARDEN_CORNER_HEADING_DEGREES = 0.0;

        // TODO: measure from the field center to the center of the red HIVE's upward CELL. Both are positive.
        public static double CELL_X_CM = 0.0;
        public static double HIVE_Y_CM = 0.0;
    }
}

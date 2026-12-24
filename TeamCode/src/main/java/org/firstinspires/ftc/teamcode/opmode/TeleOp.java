package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Configs.FieldConfig;
import org.firstinspires.ftc.teamcode.Configs.FlowerConfig;
import org.firstinspires.ftc.teamcode.Configs.IntakeConfig;
import org.firstinspires.ftc.teamcode.commands.DriveFieldCentric;
import org.firstinspires.ftc.teamcode.commands.IdleShooter;
import org.firstinspires.ftc.teamcode.commands.ResetImu;
import org.firstinspires.ftc.teamcode.commands.ResetPosition;
import org.firstinspires.ftc.teamcode.commands.RunIntake;
import org.firstinspires.ftc.teamcode.commands.SetFlowerPosition;
import org.firstinspires.ftc.teamcode.commands.SetShooterVelocity;
import org.firstinspires.ftc.teamcode.commands.SetUpwardCell;
import org.firstinspires.ftc.teamcode.lib.CommandScheduler;
import org.firstinspires.ftc.teamcode.lib.GamepadButton;
import org.firstinspires.ftc.teamcode.lib.Trigger;
import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

// Shared by RedTeleOp and BlueTeleOp: wires subsystems and bindings once, then the scheduler drives every loop.
public abstract class TeleOp extends LinearOpMode {

    private final boolean blueAlliance;

    protected TeleOp(boolean blueAlliance) {
        this.blueAlliance = blueAlliance;
    }

    @Override
    public void runOpMode() {
        CommandScheduler.getInstance().reset();

        PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap, blueAlliance);
        DrivetrainSubsystem drivetrain = new DrivetrainSubsystem(hardwareMap,
                pinpoint::getHeadingDegrees, pinpoint::isHeadingReady);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        FlowerSubsystem flower = new FlowerSubsystem(hardwareMap);

        CommandScheduler.getInstance().setDefaultCommand(drivetrain,
                new DriveFieldCentric(drivetrain,
                        () -> -gamepad1.left_stick_y,
                        () -> gamepad1.left_stick_x,
                        () -> -gamepad1.right_stick_x));
        CommandScheduler.getInstance().setDefaultCommand(shooter, new IdleShooter(shooter));

        // START is Options on a PlayStation controller.
        new GamepadButton(gamepad1, GamepadButton.Button.START)
                .whenActive(new ResetImu(drivetrain));

        // Hold to run. Priority if several are held: left trigger, right trigger, left bumper.
        RunIntake intakeIn = new RunIntake(intake,
                () -> IntakeConfig.INTAKE_ROLLER_POWER, () -> IntakeConfig.INTAKE_INDEX_POWER);
        RunIntake feedShooter = new RunIntake(intake,
                () -> IntakeConfig.FEED_ROLLER_POWER, () -> IntakeConfig.FEED_INDEX_POWER);
        RunIntake eject = new RunIntake(intake,
                () -> IntakeConfig.EJECT_ROLLER_POWER, () -> IntakeConfig.EJECT_INDEX_POWER);
        new Trigger(() -> gamepad1.left_trigger > 0.1)
                .whenActive(intakeIn)
                .whenInactive(intakeIn);
        new Trigger(() -> gamepad1.right_trigger > 0.1 && gamepad1.left_trigger <= 0.1)
                .whenActive(feedShooter)
                .whenInactive(feedShooter);
        new Trigger(() -> gamepad1.left_bumper && gamepad1.left_trigger <= 0.1 && gamepad1.right_trigger <= 0.1)
                .whenActive(eject)
                .whenInactive(eject);

        SetShooterVelocity spinUp = new SetShooterVelocity(shooter,
                () -> shooter.rpmForDistance(pinpoint.getDistanceToCellCm()));
        new GamepadButton(gamepad1, GamepadButton.Button.RIGHT_BUMPER)
                .whenActive(spinUp)
                .whenInactive(spinUp);

        // Press whenever our HIVE tips: up if the far CELL is now facing up, down for the audience side.
        new GamepadButton(gamepad1, GamepadButton.Button.DPAD_UP)
                .whenActive(new SetUpwardCell(pinpoint, true));
        new GamepadButton(gamepad1, GamepadButton.Button.DPAD_DOWN)
                .whenActive(new SetUpwardCell(pinpoint, false));

        // Operator: press only while the driver holds the robot still and flush in that corner.
        new GamepadButton(gamepad2, GamepadButton.Button.DPAD_UP)
                .whenActive(new ResetPosition(pinpoint, "LOADING corner",
                        () -> FieldConfig.LOADING_CORNER_X_CM,
                        () -> FieldConfig.LOADING_CORNER_Y_CM,
                        () -> FieldConfig.LOADING_CORNER_HEADING_DEGREES));
        new GamepadButton(gamepad2, GamepadButton.Button.DPAD_DOWN)
                .whenActive(new ResetPosition(pinpoint, "GARDEN corner",
                        () -> FieldConfig.GARDEN_CORNER_X_CM,
                        () -> FieldConfig.GARDEN_CORNER_Y_CM,
                        () -> FieldConfig.GARDEN_CORNER_HEADING_DEGREES));

        // Square (X) and triangle (Y) are locked out while spinning up; cross (A) always works.
        new Trigger(() -> gamepad1.x && !gamepad1.right_bumper)
                .whenActive(new SetFlowerPosition(flower, () -> FlowerConfig.LOW_POSITION));
        new Trigger(() -> gamepad1.y && !gamepad1.right_bumper)
                .whenActive(new SetFlowerPosition(flower, () -> FlowerConfig.HIGH_POSITION));
        new GamepadButton(gamepad1, GamepadButton.Button.A)
                .whenActive(new SetFlowerPosition(flower, () -> FlowerConfig.MID_POSITION));

        waitForStart();

        while (opModeIsActive()) {
            CommandScheduler.getInstance().run();
            pinpoint.addTelemetry(telemetry);
            drivetrain.addTelemetry(telemetry);
            shooter.addTelemetry(telemetry);
            telemetry.update();
        }
    }
}

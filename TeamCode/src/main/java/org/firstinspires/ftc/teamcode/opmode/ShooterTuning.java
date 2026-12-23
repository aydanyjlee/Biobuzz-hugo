package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Configs.IntakeConfig;
import org.firstinspires.ftc.teamcode.Configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.commands.ChangeTestVelocity;
import org.firstinspires.ftc.teamcode.commands.RunIntake;
import org.firstinspires.ftc.teamcode.commands.SetShooterVelocity;
import org.firstinspires.ftc.teamcode.commands.StopShooter;
import org.firstinspires.ftc.teamcode.lib.CommandScheduler;
import org.firstinspires.ftc.teamcode.lib.GamepadButton;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

// Match-day tuning harness: A (cross) spins the flywheel up, B (circle) stops it, right bumper feeds.
// D-pad up/down changes the speed coarsely, right/left finely; log the result in the shot sheet.
// Edit ShooterConfig.kP/kI/kD/kF live from FTC Dashboard while watching the velocity graph there.
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Shooter Tuning", group = "tuning")
public class ShooterTuning extends LinearOpMode {

    @Override
    public void runOpMode() {
        CommandScheduler.getInstance().reset();

        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        new GamepadButton(gamepad1, GamepadButton.Button.A)
                .whenActive(new SetShooterVelocity(shooter, () -> ShooterConfig.TEST_RPM));
        new GamepadButton(gamepad1, GamepadButton.Button.B)
                .whenActive(new StopShooter(shooter));

        new GamepadButton(gamepad1, GamepadButton.Button.DPAD_UP)
                .whenActive(new ChangeTestVelocity(() -> ShooterConfig.TEST_COARSE_STEP_RPM));
        new GamepadButton(gamepad1, GamepadButton.Button.DPAD_DOWN)
                .whenActive(new ChangeTestVelocity(() -> -ShooterConfig.TEST_COARSE_STEP_RPM));
        new GamepadButton(gamepad1, GamepadButton.Button.DPAD_RIGHT)
                .whenActive(new ChangeTestVelocity(() -> ShooterConfig.TEST_FINE_STEP_RPM));
        new GamepadButton(gamepad1, GamepadButton.Button.DPAD_LEFT)
                .whenActive(new ChangeTestVelocity(() -> -ShooterConfig.TEST_FINE_STEP_RPM));

        RunIntake feedShooter = new RunIntake(intake,
                () -> IntakeConfig.FEED_ROLLER_POWER, () -> IntakeConfig.FEED_INDEX_POWER);
        new GamepadButton(gamepad1, GamepadButton.Button.RIGHT_BUMPER)
                .whenActive(feedShooter)
                .whenInactive(feedShooter);

        waitForStart();

        while (opModeIsActive()) {
            CommandScheduler.getInstance().run();
            telemetry.addData("test speed (RPM)", "%.0f", ShooterConfig.TEST_RPM);
            shooter.addTelemetry(telemetry);
            telemetry.addData("right encoder (RPM)", "%.0f", shooter.getRightRpm());
            telemetry.addData("left encoder (RPM)", "%.0f", shooter.getLeftRpm());
            telemetry.update();
        }
    }
}

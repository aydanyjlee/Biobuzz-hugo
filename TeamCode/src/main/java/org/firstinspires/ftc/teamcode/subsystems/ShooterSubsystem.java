package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.lib.Subsystem;

// Flywheel shooter with a self-rolled velocity PIDF loop (the hub's built-in velocity PIDF is not
// used here). Both motors share one set of gains but keep independent PID state.
public class ShooterSubsystem extends Subsystem {

    private final DcMotorEx rightShooter;
    private final DcMotorEx leftShooter;
    private final ElapsedTime timer = new ElapsedTime();
    private final FtcDashboard dashboard = FtcDashboard.getInstance();

    private double targetVelocity;
    private double openLoopPower;
    private boolean running;
    private double rightIntegral, rightLastError;
    private double leftIntegral, leftLastError;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        rightShooter = hardwareMap.get(DcMotorEx.class, ShooterConfig.RIGHT_MOTOR_NAME);
        leftShooter = hardwareMap.get(DcMotorEx.class, ShooterConfig.LEFT_MOTOR_NAME);

        rightShooter.setDirection(DcMotor.Direction.REVERSE);
        leftShooter.setDirection(DcMotor.Direction.FORWARD);

        // RUN_WITHOUT_ENCODER so setPower() is raw power; getVelocity() still works. RUN_USING_ENCODER
        // would stack the hub's own velocity PID underneath ours.
        rightShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        timer.reset();
    }

    public void setTargetVelocity(double ticksPerSecond) {
        targetVelocity = ticksPerSecond;
        running = true;
    }

    // Open-loop low power between shots.
    public void idle() {
        setOpenLoop(ShooterConfig.IDLE_POWER);
    }

    public void stopShooter() {
        setOpenLoop(0);
    }

    private void setOpenLoop(double power) {
        running = false;
        targetVelocity = 0;
        openLoopPower = power;
    }

    public boolean atSetpoint() {
        return Math.abs(targetVelocity - rightShooter.getVelocity()) < ShooterConfig.VELOCITY_TOLERANCE
                && Math.abs(targetVelocity - leftShooter.getVelocity()) < ShooterConfig.VELOCITY_TOLERANCE;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getRightVelocity() {
        return rightShooter.getVelocity();
    }

    public double getLeftVelocity() {
        return leftShooter.getVelocity();
    }

    @Override
    public void periodic() {
        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0) {
            dt = 1e-3;
        }

        double rightVelocity = rightShooter.getVelocity();
        double leftVelocity = leftShooter.getVelocity();
        double rightOutput = openLoopPower;
        double leftOutput = openLoopPower;

        if (running) {
            rightOutput = computePid(targetVelocity - rightVelocity, dt, true);
            leftOutput = computePid(targetVelocity - leftVelocity, dt, false);
        } else {
            rightIntegral = 0;
            rightLastError = 0;
            leftIntegral = 0;
            leftLastError = 0;
        }

        rightShooter.setPower(clamp(rightOutput, -1.0, 1.0));
        leftShooter.setPower(clamp(leftOutput, -1.0, 1.0));

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("shooter/target", targetVelocity);
        packet.put("shooter/rightCurrent", rightVelocity);
        packet.put("shooter/leftCurrent", leftVelocity);
        packet.put("shooter/rightError", targetVelocity - rightVelocity);
        packet.put("shooter/leftError", targetVelocity - leftVelocity);
        packet.put("shooter/rightOutput", rightOutput);
        packet.put("shooter/leftOutput", leftOutput);
        dashboard.sendTelemetryPacket(packet);
    }

    // Shared PIDF math for one motor; right/left keep separate integral and derivative state.
    private double computePid(double error, double dt, boolean isRight) {
        double integral = isRight ? rightIntegral + error * dt : leftIntegral + error * dt;
        double lastError = isRight ? rightLastError : leftLastError;
        double derivative = (error - lastError) / dt;

        if (isRight) {
            rightIntegral = integral;
            rightLastError = error;
        } else {
            leftIntegral = integral;
            leftLastError = error;
        }

        return ShooterConfig.kP * error + ShooterConfig.kI * integral + ShooterConfig.kD * derivative
                + ShooterConfig.kF * targetVelocity;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}

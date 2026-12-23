package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.lib.Subsystem;

// One flywheel driven by two motors, with a self-rolled velocity PIDF loop (the hub's built-in
// velocity PIDF is not used here). Both motors always get the same power so they never fight.
public class ShooterSubsystem extends Subsystem {

    private final DcMotorEx rightShooter;
    private final DcMotorEx leftShooter;
    private final ElapsedTime timer = new ElapsedTime();
    private final FtcDashboard dashboard = FtcDashboard.getInstance();

    private double targetRpm;
    private double rightRpm;
    private double leftRpm;
    private double flywheelRpm;
    private double openLoopPower;
    private boolean running;
    private double integral;
    private double lastError;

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

    public void setTargetRpm(double rpm) {
        targetRpm = rpm;
        running = true;
    }

    // Interpolates linearly between the two nearest table entries. Past either end it holds the end
    // speed, because extending the line would be guessing.
    public double rpmForDistance(double distanceCm) {
        double[] distances = ShooterConfig.SHOT_DISTANCES_CM;
        double[] rpms = ShooterConfig.SHOT_RPMS;
        if (!ShooterConfig.USE_DISTANCE_TABLE || Double.isNaN(distanceCm)
                || distances.length == 0 || distances.length != rpms.length) {
            return ShooterConfig.SHOOT_RPM;
        }
        if (distanceCm <= distances[0]) {
            return rpms[0];
        }
        for (int i = 1; i < distances.length; i++) {
            if (distanceCm <= distances[i]) {
                double fraction = (distanceCm - distances[i - 1]) / (distances[i] - distances[i - 1]);
                return rpms[i - 1] + fraction * (rpms[i] - rpms[i - 1]);
            }
        }
        return rpms[rpms.length - 1];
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
        targetRpm = 0;
        openLoopPower = power;
    }

    public boolean atSetpoint() {
        return Math.abs(targetRpm - flywheelRpm) < ShooterConfig.RPM_TOLERANCE;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getFlywheelRpm() {
        return flywheelRpm;
    }

    public double getRightRpm() {
        return rightRpm;
    }

    public double getLeftRpm() {
        return leftRpm;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("shooter target (RPM)", "%.0f", targetRpm);
        telemetry.addData("shooter actual (RPM)", "%.0f", flywheelRpm);
        telemetry.addData("shooter at speed", running && atSetpoint());
        if (encoderUnplugged(rightRpm, leftRpm) || encoderUnplugged(leftRpm, rightRpm)) {
            telemetry.addData("SHOOTER ENCODER", "check the %s motor's encoder cable",
                    encoderUnplugged(rightRpm, leftRpm) ? "right" : "left");
        }
    }

    @Override
    public void periodic() {
        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0) {
            dt = 1e-3;
        }

        rightRpm = toRpm(rightShooter.getVelocity());
        leftRpm = toRpm(leftShooter.getVelocity());
        flywheelRpm = combineRpm();

        double output = openLoopPower;
        if (running) {
            output = computePid(targetRpm - flywheelRpm, dt);
        } else {
            integral = 0;
            lastError = 0;
        }

        double power = clamp(output, -1.0, 1.0);
        rightShooter.setPower(power);
        leftShooter.setPower(power);

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("shooter/targetRpm", targetRpm);
        packet.put("shooter/flywheelRpm", flywheelRpm);
        packet.put("shooter/rightRpm", rightRpm);
        packet.put("shooter/leftRpm", leftRpm);
        packet.put("shooter/errorRpm", targetRpm - flywheelRpm);
        packet.put("shooter/output", output);
        dashboard.sendTelemetryPacket(packet);
    }

    // Both encoders measure the same wheel, so average them unless one is unplugged.
    private double combineRpm() {
        if (encoderUnplugged(rightRpm, leftRpm)) {
            return leftRpm;
        }
        if (encoderUnplugged(leftRpm, rightRpm)) {
            return rightRpm;
        }
        return (rightRpm + leftRpm) / 2;
    }

    private static boolean encoderUnplugged(double rpm, double otherRpm) {
        return Math.abs(rpm) < 1 && Math.abs(otherRpm) > ShooterConfig.ENCODER_FAULT_RPM;
    }

    private static double toRpm(double ticksPerSecond) {
        return ticksPerSecond / ShooterConfig.TICKS_PER_REV * 60;
    }

    private double computePid(double error, double dt) {
        integral += error * dt;
        double derivative = (error - lastError) / dt;
        lastError = error;
        return ShooterConfig.kP * error + ShooterConfig.kI * integral + ShooterConfig.kD * derivative
                + ShooterConfig.kF * targetRpm;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}

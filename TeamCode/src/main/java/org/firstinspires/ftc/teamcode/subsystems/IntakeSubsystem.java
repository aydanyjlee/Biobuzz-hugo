package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Configs.IntakeConfig;
import org.firstinspires.ftc.teamcode.lib.Subsystem;

// Open-loop intake roller and indexer. Separate from the shooter so both can run at once.
public class IntakeSubsystem extends Subsystem {

    private final DcMotor intakeMotor;
    private final DcMotor indexMotor;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, IntakeConfig.INTAKE_MOTOR_NAME);
        indexMotor = hardwareMap.get(DcMotor.class, IntakeConfig.INDEX_MOTOR_NAME);
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        indexMotor.setDirection(DcMotor.Direction.FORWARD);
    }

    public void setPowers(double intakePower, double indexPower) {
        intakeMotor.setPower(intakePower);
        indexMotor.setPower(indexPower);
    }

    public void stop() {
        setPowers(0, 0);
    }
}

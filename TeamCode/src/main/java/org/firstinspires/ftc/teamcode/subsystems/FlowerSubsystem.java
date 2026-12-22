package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Configs.FlowerConfig;
import org.firstinspires.ftc.teamcode.lib.Subsystem;

// Mirrored pair of flower servos. They don't move until the first command.
public class FlowerSubsystem extends Subsystem {

    private final Servo flowerLeft;
    private final Servo flowerRight;

    public FlowerSubsystem(HardwareMap hardwareMap) {
        flowerLeft = hardwareMap.get(Servo.class, FlowerConfig.LEFT_SERVO_NAME);
        flowerRight = hardwareMap.get(Servo.class, FlowerConfig.RIGHT_SERVO_NAME);
    }

    public void setPosition(double leftPosition) {
        flowerLeft.setPosition(leftPosition);
        flowerRight.setPosition(1.0 - leftPosition);
    }
}

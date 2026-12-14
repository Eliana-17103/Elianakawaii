package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.DEFENSE;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.*;

/**
 * Defense arm toggle (FieldC). Not commanded until the first toggle, as in FieldC.
 */
public final class DefenseArm {
    private final Servo servo;
    private boolean up;

    public DefenseArm(HardwareMap hw) {
        servo = hw.get(Servo.class, DEFENSE);
    }

    public void toggle() {
        up = !up;
        servo.setPosition(IntakeSystem.clamp01((up ? DEFENSE_UP_DEG : DEFENSE_DOWN_DEG) / DEFENSE_RANGE_DEG));
    }

    public String status() {
        return up ? "UP" : "DOWN";
    }
}

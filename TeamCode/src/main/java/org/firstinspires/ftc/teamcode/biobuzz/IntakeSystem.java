package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.*;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.*;

/**
 * Intake motor, the two CR intake servos (right reversed) and the flower servo that gates them (FieldC).
 */
public final class IntakeSystem {
    private final DcMotor motor;
    private final CRServo left, right;
    private final Servo flower;
    private boolean flowerUp = FLOWER_START_UP;
    private double power;
    private String note = "";

    public IntakeSystem(HardwareMap hw) {
        motor = hw.get(DcMotor.class, INTAKE);
        left = hw.get(CRServo.class, LEFT_INTAKE_SERVO);
        right = hw.get(CRServo.class, RIGHT_INTAKE_SERVO);
        right.setDirection(DcMotorSimple.Direction.REVERSE);
        flower = hw.get(Servo.class, FLOWER);
    }

    /**
     * NEGATIVE = pull balls in (measured 2026-12-04). Servos run (opposite sign, as in FieldC) only while the flower is up.
     */
    public void setPower(double p) {
        power = p;
        motor.setPower(p);
        double s = flowerUp ? -p : 0; // FieldC left them at their last power when the flower was down
        left.setPower(s);
        right.setPower(s);
    }

    /**
     * Toggle the flower. Does nothing until FLOWER_UP_DEG / FLOWER_DOWN_DEG are measured.
     */
    public void toggleFlower() {
        setFlower(!flowerUp);
    }

    /**
     * Command the flower up or down (always writes the servo). Does nothing until FLOWER_UP_DEG / FLOWER_DOWN_DEG are measured.
     */
    public void setFlower(boolean up) {
        if (!Double.isFinite(FLOWER_UP_DEG) || !Double.isFinite(FLOWER_DOWN_DEG)) {
            note = "flower angles not set";
            return;
        }
        flowerUp = up;
        note = "";
        flower.setPosition(clamp01((flowerUp ? FLOWER_UP_DEG : FLOWER_DOWN_DEG) / FLOWER_RANGE_DEG));
    }

    public boolean flowerUp() {
        return flowerUp;
    }

    public void halt() {
        power = 0;
        motor.setPower(0);
        left.setPower(0);
        right.setPower(0);
    }

    public String status() {
        return String.format("power %.2f, flower %s%s", power, flowerUp ? "UP" : "DOWN", note.isEmpty() ? "" : " (" + note + ")");
    }

    /**
     * Driver intake command combined with the transfer assist: while the transfer feeds, run at least
     * TRANSFER_INTAKE_POWER inward; the driver can still ask for more inward.
     */
    public static double withTransferAssist(double driverPower, boolean transferRunning) {
        if (!transferRunning) return driverPower;
        double assist = TRANSFER_INTAKE_POWER; // already signed: negative = in
        return Math.signum(driverPower) == Math.signum(assist) && Math.abs(driverPower) > Math.abs(assist) ? driverPower : assist;
    }

    static double clamp01(double x) {
        return Math.max(0, Math.min(1, x));
    }
}

package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.aimv3.Vec;

import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.*;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.*;

/**
 * The FieldC drive: IMU field-centric mecanum (heading offset TeleOpConfig DRIVE_HEADING_OFFSET), strafe boost, deadzone.
 * Same motor directions and math as BioBuzzStarterBotTeleopFieldC.
 * <p>
 * Construct AFTER Constants.create(hardwareMap) so these motor directions win over Pedro's (as in FieldC),
 * and call reassertZeroPower() after the first follower.update(): Pedro's idle stop() sets zero-power
 * behaviour once from its own config.
 */
public final class FieldCentricMecanum {
    private final DcMotor lf, lb, rf, rb;
    private final IMU imu;
    private double lastHeading, lastImuHeading, pinpointZero = Double.NaN, imuBase;
    private String headingSource = "hub IMU";

    public FieldCentricMecanum(HardwareMap hw) {
        lf = hw.get(DcMotor.class, LEFT_FRONT);
        lb = hw.get(DcMotor.class, LEFT_BACK);
        rf = hw.get(DcMotor.class, RIGHT_FRONT);
        rb = hw.get(DcMotor.class, RIGHT_BACK);
        lf.setDirection(DcMotor.Direction.FORWARD);
        lb.setDirection(DcMotor.Direction.FORWARD);
        rf.setDirection(DcMotor.Direction.REVERSE);
        rb.setDirection(DcMotor.Direction.REVERSE);
        reassertZeroPower();
        imu = hw.get(IMU.class, IMU_NAME);
        imu.initialize(new IMU.Parameters(new com.qualcomm.hardware.rev.RevHubOrientationOnRobot(IMU_LOGO, IMU_USB)));
    }

    public void reassertZeroPower() {
        for (DcMotor m : new DcMotor[]{lf, lb, rf, rb})
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /** Hub-IMU-only reset (callers without a Pinpoint heading). */
    public void resetHeading() {
        resetHeading(Double.NaN);
    }

    /**
     * Zero field-centric heading here. pinpointHeading = Pedro/Pinpoint heading now (radians), NaN if unavailable.
     */
    public void resetHeading(double pinpointHeading) {
        imu.resetYaw();
        imuBase = 0;
        pinpointZero = pinpointHeading;
    }

    /**
     * Robot FRONT (Pedro front = launcher exit = intake side) angle relative to "away from the driver", CCW+, radians.
     * 0 = front points straight away from the driver. NaN if the Pedro heading is NaN.
     *
     * @param pedroHeading Pedro field heading (radians)
     * @param awayHeading  Pedro field heading that points away from this alliance's drivers (TeleOpConfig.awayHeading)
     * @param trim         driver correction from Options (radians, 0 = none)
     */
    public static double frontAngle(double pedroHeading, double awayHeading, double trim) {
        return Vec.wrap(pedroHeading - awayHeading - trim);
    }

    /**
     * Heading fed to mix(): front angle + DRIVE_HEADING_OFFSET (mix() works in the FieldC motor frame).
     */
    public static double mixHeading(double frontAngle) {
        return frontAngle + DRIVE_HEADING_OFFSET;
    }

    /**
     * Re-zero the hub-IMU fallback so it continues from this front angle (call at START and after Options).
     */
    public void syncImu(double frontAngle) {
        imu.resetYaw();
        imuBase = Double.isFinite(frontAngle) ? frontAngle : 0;
    }

    /**
     * Field-pose field-centric: "away" comes from the Pedro pose and alliance, not from how the robot faced at START.
     *
     * @param frontAngle frontAngle(...) this loop; NaN (or DRIVE_HEADING_PINPOINT false) falls back to the hub IMU + syncImu base
     */
    public void driveField(double leftX, double leftY, double rightX, Double rotationOverride, double frontAngle) {
        lastImuHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (DRIVE_HEADING_PINPOINT && Double.isFinite(frontAngle)) {
            lastHeading = frontAngle;
            headingSource = "Pinpoint field pose";
        } else {
            lastHeading = Vec.wrap(lastImuHeading + imuBase);
            headingSource = "hub IMU";
        }
        double[] p = mix(leftX, leftY, rightX, rotationOverride, mixHeading(lastHeading), NORMAL_SPEED);
        lf.setPower(p[0]);
        lb.setPower(p[1]);
        rf.setPower(p[2]);
        rb.setPower(p[3]);
    }

    /**
     * Hub IMU yaw (radians) read during the last drive() call.
     */
    public double imuHeading() {
        return lastImuHeading;
    }

    /**
     * Heading actually used for field-centric in the last drive() call (radians, 0 = at reset).
     */
    public double fieldHeading() {
        return lastHeading;
    }

    /** Which heading source the last drive() call used. */
    public String headingSource() {
        return headingSource;
    }

    public void drive(double leftX, double leftY, double rightX, Double rotationOverride) {
        drive(leftX, leftY, rightX, rotationOverride, Double.NaN);
    }

    /**
     * @param rotationOverride null = driver rotation from rightX (FieldC: -right_stick_x);
     *                         otherwise this rotation input (aim assist)
     * @param pinpointHeading  Pedro/Pinpoint heading this loop (radians). Used when DRIVE_HEADING_PINPOINT and both it
     *                         and the reset value are finite; otherwise the hub IMU is used.
     */
    public void drive(double leftX, double leftY, double rightX, Double rotationOverride, double pinpointHeading) {
        lastImuHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (DRIVE_HEADING_PINPOINT && Double.isFinite(pinpointHeading) && Double.isFinite(pinpointZero)) {
            lastHeading = pinpointHeading - pinpointZero;
            headingSource = "Pinpoint";
        } else {
            lastHeading = lastImuHeading + imuBase;
            headingSource = "hub IMU";
        }
        double[] p = mix(leftX, leftY, rightX, rotationOverride, lastHeading + DRIVE_HEADING_OFFSET, NORMAL_SPEED);
        lf.setPower(p[0]);
        lb.setPower(p[1]);
        rf.setPower(p[2]);
        rb.setPower(p[3]);
    }

    /**
     * Pure FieldC math, returns {fl, bl, fr, br}. Rotation override is added after translation scaling.
     */
    public static double[] mix(double leftX, double leftY, double rightX, Double rotationOverride, double driveHeading, double speed) {
        double y = -leftY, x = leftX * STRAFE_BOOST, rx = -rightX;
        if (Math.abs(y) < DEADZONE) y = 0;
        if (Math.abs(x) < DEADZONE) x = 0;
        if (Math.abs(rx) < DEADZONE) rx = 0;
        double rotX = x * Math.cos(-driveHeading) - y * Math.sin(-driveHeading);
        double rotY = x * Math.sin(-driveHeading) + y * Math.cos(-driveHeading);
        double fl, bl, fr, br;
        if (rotationOverride == null) {
            fl = rotY + rotX + rx;
            bl = rotY - rotX + rx;
            fr = rotY - rotX - rx;
            br = rotY + rotX - rx;
            double max = Math.max(1, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));
            double s = speed / max;
            return new double[]{fl * s, bl * s, fr * s, br * s};
        }
        double r = Double.isFinite(rotationOverride) ? Math.max(-1, Math.min(1, rotationOverride)) : 0;
        double tx = rotX * speed, ty = rotY * speed;
        fl = ty + tx + r;
        bl = ty - tx + r;
        fr = ty - tx - r;
        br = ty + tx - r;
        double max = Math.max(1, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));
        return new double[]{fl / max, bl / max, fr / max, br / max};
    }

    /**
     * Robot-frame drive with no deadzone (for small automatic corrections, e.g. aimv3.PositionLock): forward / right
     * powers, robot FRONT = launcher side, plus the same rotation input as drive()/driveField() (aim). Same motor mixing
     * as mix() including DRIVE_HEADING_OFFSET, but no STRAFE_BOOST: the powers come from Pedro's tuned gains, which
     * already account for strafe being weaker.
     */
    public void driveRobot(double forward, double right, Double rotation) {
        double f = Double.isFinite(forward) ? forward : 0, x = Double.isFinite(right) ? right : 0;
        double o = -DRIVE_HEADING_OFFSET; // mix() rotates by -(front angle + offset); front angle is 0 in the robot frame
        double tx = x * Math.cos(o) - f * Math.sin(o), ty = x * Math.sin(o) + f * Math.cos(o);
        double r = rotation != null && Double.isFinite(rotation) ? Math.max(-1, Math.min(1, rotation)) : 0;
        double fl = ty + tx + r, bl = ty - tx + r, fr = ty - tx - r, br = ty + tx - r;
        double max = Math.max(1, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));
        lf.setPower(fl / max);
        lb.setPower(bl / max);
        rf.setPower(fr / max);
        rb.setPower(br / max);
    }

    public void halt() {
        lf.setPower(0);
        lb.setPower(0);
        rf.setPower(0);
        rb.setPower(0);
    }
}

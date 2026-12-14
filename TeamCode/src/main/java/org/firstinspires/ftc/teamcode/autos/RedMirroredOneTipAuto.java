package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.aimv3.RobotConfig;

/**
 * RED one tip, MIRRORED about x = 72: start (84.742, 9, 90 deg), audience wall, opposite side from {@link RedOneTipAuto}.
 * Shoots 4 at the mirrored audience-side cell (about 84.7, 55.6, straight ahead), then drives the curve
 * (control 127.67, 38.63) to (131.72, 94.36, 180 deg). See {@link OneTipAuto}.
 */
@Autonomous(name = "Red One Tip (Mirrored)", group = "Autos", preselectTeleOp = "BioBuzz TeleOp (aimv3)")
public final class RedMirroredOneTipAuto extends OneTipAuto {
    public RedMirroredOneTipAuto() {
        super(RobotConfig.Alliance.RED, true);
    }
}

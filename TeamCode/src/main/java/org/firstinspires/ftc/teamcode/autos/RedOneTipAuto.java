package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.aimv3.RobotConfig;

/**
 * RED one tip: start (64.75, 11.82, 90 deg), audience side. Shoots 4 at the red audience-side opening, then drives
 * the curve to (12.28, 94.36, 0 deg). See {@link OneTipAuto}.
 */
@Autonomous(name = "Red One Tip", group = "Autos", preselectTeleOp = "BioBuzz TeleOp (aimv3)")
public final class RedOneTipAuto extends OneTipAuto {
    public RedOneTipAuto() {
        super(RobotConfig.Alliance.RED);
    }
}

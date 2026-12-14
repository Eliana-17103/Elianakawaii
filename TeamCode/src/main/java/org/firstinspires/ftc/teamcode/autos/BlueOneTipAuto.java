package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.aimv3.RobotConfig;

/**
 * BLUE one tip: the RED routine rotated 180 deg about the field center (72, 72).
 * Start (84.742, 135, -90 deg), flush against the far wall. Shoots 4 at the blue scoring-side opening, then drives
 * the curve (control 127.67, 105.37) to (131.72, 49.64, 180 deg). See {@link OneTipAuto}.
 */
@Autonomous(name = "Blue One Tip", group = "Autos", preselectTeleOp = "BioBuzz TeleOp (aimv3)")
public final class BlueOneTipAuto extends OneTipAuto {
    public BlueOneTipAuto() {
        super(RobotConfig.Alliance.BLUE);
    }
}

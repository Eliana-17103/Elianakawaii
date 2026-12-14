package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.aimv3.RobotConfig;

/**
 * BLUE one tip, MIRRORED about x = 72: start (59.258, 135, -90 deg), far wall, opposite side from {@link BlueOneTipAuto}.
 * Shoots 4 at the mirrored scoring-side cell (about 59.3, 88.4, straight ahead), then drives the curve
 * (control 16.33, 105.37) to (12.28, 49.64, 0 deg). See {@link OneTipAuto}.
 */
@Autonomous(name = "Blue One Tip (Mirrored)", group = "Autos", preselectTeleOp = "BioBuzz TeleOp (aimv3)")
public final class BlueMirroredOneTipAuto extends OneTipAuto {
    public BlueMirroredOneTipAuto() {
        super(RobotConfig.Alliance.BLUE, true);
    }
}

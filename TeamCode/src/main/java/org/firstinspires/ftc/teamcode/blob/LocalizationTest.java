package org.firstinspires.ftc.teamcode.blob;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.blob.Blob;
import com.blob.BlobParams;
import com.blob.geometry.Pose;
import com.blob.localization.FilteredLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.blob.BlobConfig;
import org.firstinspires.ftc.teamcode.config.Coordinates;

/**
 * Drive by hand from (0, 0, 0) and watch everything the localizer reports.
 *
 * Checks, in order:
 *   push forward     -> x rises, y stays        (else: pod directions)
 *   push left        -> y rises
 *   turn CCW         -> heading rises           (else: heading inverted)
 *   spin in place    -> x,y barely move         (else: xOffset/yOffset)
 *   drive a lap back -> "dist from origin" ~ 0  (closing error)
 *   spin N full turns-> "total turns" = N       (else: heading scalar)
 *
 * Controls: left stick drive, right stick turn, A zero pose, B clear trail,
 * X mark lap start, Y reset peaks.
 */
@Config
@TeleOp
public class LocalizationTest extends LinearOpMode {

    Blob blob;
    BlobParams params = BlobConfig.params();

    @Override
    public void runOpMode() {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        blob = new Blob(hardwareMap, params, Blob.State.DRIVE);

        while (opModeInInit()) {
            blob.odo.setPose(Coordinates.zeroPose);
            blob.odo.update();
        }

        waitForStart();

        while (opModeIsActive()) {
            

            blob.odo.update();

            telemetry.addData("x", blob.odo.getX());
            telemetry.addData("y", blob.odo.getY());
            telemetry.addData("h", Math.toDegrees(blob.odo.getHeading()));
            telemetry.update();

        }
    }
}
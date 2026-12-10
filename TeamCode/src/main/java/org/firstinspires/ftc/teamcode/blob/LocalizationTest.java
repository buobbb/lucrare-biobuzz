package org.firstinspires.ftc.teamcode.blob;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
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
@TeleOp(name = "Tune: Blob Localization Test", group = "tuning")
public class LocalizationTest extends LinearOpMode {

    public static double DRIVE_POWER      = 0;   // blob.maxPower
    public static double TRAIL_SPACING_IN = 1.0;
    public static int    TRAIL_POINTS     = 1000;
    public static boolean DRAW_FIELD      = true;

    private static BlobParams buildParams() {
        BlobParams p = new BlobParams();
        // p.xOffset = ...; p.yOffset = ...; p.xPodDirection = ...;   <- copy from your Robot
        return p;
    }

    @Override
    public void runOpMode() {
        BlobParams params = BlobConfig.params();
        Blob blob = new Blob(hardwareMap, params, Blob.State.DRIVE);
        FtcDashboard dash = FtcDashboard.getInstance();

        double[] trailX = new double[TRAIL_POINTS], trailY = new double[TRAIL_POINTS];
        int trailCount = 0;

        boolean lastA = false, lastB = false, lastX = false, lastY = false;
        double lapX = 0, lapY = 0;
        double prevHeading = 0, unwrapped = 0;
        double maxSpeed = 0, maxOmega = 0, maxAcc = 0;
        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime runTimer = new ElapsedTime();
        long lastPacketMs = 0;
        int loops = 0;

        while (opModeInInit()) {
            blob.odo.setPose(Coordinates.zeroPose);
            blob.odo.update();
        }

        blob.maxPower = 0;

        telemetry.addLine("Left stick drive, right stick turn. A zero pose, B clear trail, X lap mark, Y reset peaks.");
        telemetry.update();
        waitForStart();

        runTimer.reset();

        while (opModeIsActive()) {
            blob.maxPower = DRIVE_POWER;

            boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
            if (a && !lastA) { blob.odo.setPose(new Pose(0, 0, 0)); trailCount = 0; unwrapped = 0; prevHeading = 0; }
            if (b && !lastB) trailCount = 0;
            if (x && !lastX) { lapX = blob.odo.getX(); lapY = blob.odo.getY(); }
            if (y && !lastY) { maxSpeed = maxOmega = maxAcc = 0; }
            lastA = a; lastB = b; lastX = x; lastY = y;

            // blob's convention: x = strafe (+right), y = forward, rx = turn (+clockwise)
            // blob.setTargetVector(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);

            double dt = loopTimer.seconds(); loopTimer.reset();
            blob.update();
            loops++;

            double px = blob.odo.getX(), py = blob.odo.getY(), h = blob.odo.getHeading();
            double vx = blob.odo.getVelX(), vy = blob.odo.getVelY(), speed = blob.odo.getSpeed();
            double w = blob.odo.getAngularVelocity();
            double ax = blob.odo.getAccX(), ay = blob.odo.getAccY(), acc = Math.hypot(ax, ay);

            // continuous heading for counting turns
            double dh = h - prevHeading;
            while (dh > Math.PI) dh -= 2 * Math.PI;
            while (dh < -Math.PI) dh += 2 * Math.PI;
            unwrapped += dh; prevHeading = h;

            if (speed > maxSpeed) maxSpeed = speed;
            if (Math.abs(w) > maxOmega) maxOmega = Math.abs(w);
            if (acc > maxAcc) maxAcc = acc;

            boolean moved = trailCount == 0
                    || Math.hypot(px - trailX[trailCount - 1], py - trailY[trailCount - 1]) > TRAIL_SPACING_IN;
            if (moved && trailCount < TRAIL_POINTS) { trailX[trailCount] = px; trailY[trailCount] = py; trailCount++; }

            TelemetryPacket pk = new TelemetryPacket();
            put(pk, "x (in)", px);
            put(pk, "y (in)", py);
            put(pk, "heading (deg)", Math.toDegrees(h));
            put(pk, "heading unwrapped (deg)", Math.toDegrees(unwrapped));
            put(pk, "total turns", unwrapped / (2 * Math.PI));
            put(pk, "dist from origin (in)", Math.hypot(px, py));
            put(pk, "dist from lap mark (in)", Math.hypot(px - lapX, py - lapY));
            put(pk, "velX field (in/s)", vx);
            put(pk, "velY field (in/s)", vy);
            put(pk, "speed (in/s)", speed);
            put(pk, "angular vel (deg/s)", Math.toDegrees(w));
            put(pk, "accX (in/s2)", ax);
            put(pk, "accY (in/s2)", ay);
            put(pk, "acc mag (in/s2)", acc);
            put(pk, "peak speed (in/s)", maxSpeed);
            put(pk, "peak omega (deg/s)", Math.toDegrees(maxOmega));
            put(pk, "peak acc (in/s2)", maxAcc);
            put(pk, "predictedX (glide)", blob.odo.getPredictedX());
            put(pk, "predictedY (glide)", blob.odo.getPredictedY());
            if (blob.odo instanceof FilteredLocalizer) {
                FilteredLocalizer f = (FilteredLocalizer) blob.odo;
                put(pk, "vel fwd robot (in/s)", f.xRobotVelocity);
                put(pk, "vel left robot (in/s)", f.yRobotVelocity);
                put(pk, "glide fwd (in)", f.forwardGlide);
                put(pk, "glide lat (in)", f.lateralGlide);
            }
            put(pk, "realHeading blob (deg)", Math.toDegrees(blob.odo.getRealHeading()));
            put(pk, "stuck", blob.isStuck() ? "yes" : "no");
            double[] wc = blob.getWheelCommand();
            put(pk, "wheels LF LB RF RB", String.format("%.2f %.2f %.2f %.2f", wc[0], wc[1], wc[2], wc[3]));
            put(pk, "battery (V)", blob.getBatteryVoltage());
            put(pk, "loop (ms)", dt * 1000);
            put(pk, "avg Hz", loops / Math.max(runTimer.seconds(), 1e-3));
            put(pk, "localizer", blob.odo.getClass().getSimpleName());
            put(pk, "trail points", trailCount);

            if (DRAW_FIELD) {
                Canvas c = pk.fieldOverlay();
                c.setStrokeWidth(1);
                c.setStroke("#7A869A");
                c.strokeLine(-4, 0, 4, 0); c.strokeLine(0, -4, 0, 4);
                c.strokeCircle(lapX, lapY, 3);
                if (trailCount > 1) {
                    double[] xs = new double[trailCount], ys = new double[trailCount];
                    System.arraycopy(trailX, 0, xs, 0, trailCount);
                    System.arraycopy(trailY, 0, ys, 0, trailCount);
                    c.setStroke("#4C9AFF");
                    c.strokePolyline(xs, ys);
                }
                c.setStroke("#FFAB00"); c.setFill("#FFAB00");
                c.fillCircle(px, py, 2);
                c.strokeLine(px, py, px + 8 * Math.cos(h), py + 8 * Math.sin(h));
                c.setStroke("#36B37E");
                c.strokeLine(px, py, px + vx * 0.25, py + vy * 0.25); // velocity vector, 0.25 s
            }

            telemetry.update();
            long now = System.currentTimeMillis();
            if (now - lastPacketMs >= 50) { dash.sendTelemetryPacket(pk); lastPacketMs = now; }
        }
    }

    private void put(TelemetryPacket pk, String key, double v) { telemetry.addData(key, "%.2f", v); pk.put(key, v); }
    private void put(TelemetryPacket pk, String key, int v)    { telemetry.addData(key, v); pk.put(key, v); }
    private void put(TelemetryPacket pk, String key, String v) { telemetry.addData(key, v); pk.put(key, v); }
}
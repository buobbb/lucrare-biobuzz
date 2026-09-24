package org.firstinspires.ftc.teamcode.blob.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.blob.Blob;
import com.blob.BlobParams;
import com.blob.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.blob.BlobConfig;

/**
 * Drives DISTANCE inches out and back forever so the translational follower can be tuned.
 * All knobs are live on FtcDashboard (Config -> BlobStraightBackAndForth).
 *
 * Controls: A start, B stop and hold, X abort (power off), Y switch PID <-> RST and clear stats,
 * dpad up/down = DISTANCE +/- 6 in (also editable on the dashboard).
 *
 * Reading the numbers (State.PID):
 *   falls short and creeps in     -> raise kP
 *   overshoots and comes back     -> lower kP or raise kD
 *   buzzes at the endpoint        -> lower kD, then kP
 * kI does nothing: blob zeroes it every loop.
 */
@Config
@TeleOp(name = "Tune: Blob Straight Back And Forth", group = "tuning")
public class BlobStraightBackAndForth extends LinearOpMode {

    // ---- dashboard-editable ----
    public static double DISTANCE      = 48.0;   // inches, one tile = 24
    public static double HEADING_DEG   = 0.0;    // field heading to hold during the run
    public static boolean USE_RST      = false;  // needs blob: Autotune constants, else refuses
    public static double PAUSE_SECONDS = 0.0;    // dwell at each end before turning around
    public static double MAX_POWER     = 1.0;    // blob.maxPower
    public static boolean DRAW_FIELD   = true;


    private enum Leg { IDLE, OUT, BACK, PAUSE_OUT, PAUSE_BACK }


    @Override
    public void runOpMode() {
        BlobParams params = BlobConfig.params();
        // Bundled Pinpoint driver: config entry "blob Pinpoint (goBILDA)", name params.pinpointName.
        // If your Robot uses SdkPinpointLocalizer / OctoQuad, construct Blob the same way it does.
        Blob blob = new Blob(hardwareMap, params, Blob.State.PID);

        FtcDashboard dash = FtcDashboard.getInstance();
        ElapsedTime legTimer = new ElapsedTime();
        ElapsedTime pauseTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();

        Leg leg = Leg.IDLE;
        boolean rst = false;
        boolean lastA = false, lastB = false, lastX = false, lastY = false, lastUp = false, lastDown = false;

        double legStartX = 0, legStartY = 0;
        double lastLegTime = 0, bestLegTime = 0, worstOvershoot = 0, maxSpeed = 0;
        int laps = 0;
        long lastPacketMs = 0;

        telemetry.addLine("A start, B hold, X abort, Y PID/RST, dpad distance");
        telemetry.update();
        waitForStart();

        Pose origin = blob.odo.getPose();
        double heading = Math.toRadians(HEADING_DEG);
        blob.setTargetPosition(origin.getX(), origin.getY(), Blob.toBlobHeading(heading));
        legStartX = origin.getX();
        legStartY = origin.getY();

        while (opModeIsActive()) {
            // live gains from the dashboard
            blob.maxPower = MAX_POWER;
            heading = Math.toRadians(HEADING_DEG);

            // ---- buttons (rising edge)
            boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            if (up && !lastUp)     DISTANCE += 6;
            if (down && !lastDown) DISTANCE = Math.max(6, DISTANCE - 6);
            if (y && !lastY) USE_RST = !USE_RST;   // synced to blob below
            if (a && !lastA) {
                leg = Leg.OUT;
                legStartX = blob.odo.getX(); legStartY = blob.odo.getY();
                legTimer.reset();
            }
            if (b && !lastB) leg = Leg.IDLE;
            if (x && !lastX) { leg = Leg.IDLE; blob.setTargetVector(0, 0, 0); }
            lastA = a; lastB = b; lastX = x; lastY = y; lastUp = up; lastDown = down;
            if (USE_RST != rst) {
                rst = USE_RST;
                blob.setMode(rst ? Blob.State.RST : Blob.State.PID);
                lastLegTime = bestLegTime = worstOvershoot = maxSpeed = 0;   // stats describe one follower
                laps = 0;
            }

            // ---- state machine
            double outX = origin.getX() + DISTANCE * Math.cos(heading);
            double outY = origin.getY() + DISTANCE * Math.sin(heading);
            double h = Blob.toBlobHeading(heading);

            switch (leg) {
                case OUT:
                    blob.setTargetPosition(outX, outY, h);
                    if (blob.inPositionVelocity()) {
                        lastLegTime = legTimer.seconds();
                        if (bestLegTime == 0 || lastLegTime < bestLegTime) bestLegTime = lastLegTime;
                        laps++;
                        leg = PAUSE_SECONDS > 0 ? Leg.PAUSE_OUT : Leg.BACK;
                        pauseTimer.reset(); legTimer.reset();
                        legStartX = blob.odo.getX(); legStartY = blob.odo.getY();
                    }
                    break;
                case PAUSE_OUT:
                    blob.setTargetPosition(outX, outY, h);
                    if (pauseTimer.seconds() >= PAUSE_SECONDS) { leg = Leg.BACK; legTimer.reset(); }
                    break;
                case BACK:
                    blob.setTargetPosition(origin.getX(), origin.getY(), h);
                    if (blob.inPositionVelocity()) {
                        lastLegTime = legTimer.seconds();
                        if (bestLegTime == 0 || lastLegTime < bestLegTime) bestLegTime = lastLegTime;
                        laps++;
                        leg = PAUSE_SECONDS > 0 ? Leg.PAUSE_BACK : Leg.OUT;
                        pauseTimer.reset(); legTimer.reset();
                        legStartX = blob.odo.getX(); legStartY = blob.odo.getY();
                    }
                    break;
                case PAUSE_BACK:
                    blob.setTargetPosition(origin.getX(), origin.getY(), h);
                    if (pauseTimer.seconds() >= PAUSE_SECONDS) { leg = Leg.OUT; legTimer.reset(); }
                    break;
                case IDLE:
                    break; // hold current target so the PID stays observable
            }

            double dt = loopTimer.seconds(); loopTimer.reset();
            blob.update();

            // ---- statistics
            double errX = blob.targetX - blob.odo.getX();
            double errY = blob.targetY - blob.odo.getY();
            double legDx = blob.targetX - legStartX, legDy = blob.targetY - legStartY;
            double legLen = Math.hypot(legDx, legDy);
            double overshoot = 0;
            if ((leg == Leg.OUT || leg == Leg.BACK) && legLen > 1e-6) {
                // signed distance past the target along the leg direction
                overshoot = -(errX * legDx + errY * legDy) / legLen;
                if (overshoot > worstOvershoot) worstOvershoot = overshoot;
            }
            double speed = blob.odo.getSpeed();
            if (speed > maxSpeed) maxSpeed = speed;

            // ---- telemetry: DS + one dashboard packet (values + field overlay)
            TelemetryPacket pk = new TelemetryPacket();
            put(pk, "follower", rst ? "RST" : "PID");
            put(pk, "leg", leg.toString());
            put(pk, "laps", laps);
            put(pk, "distance (in)", DISTANCE);
            put(pk, "x", blob.odo.getX());
            put(pk, "y", blob.odo.getY());
            put(pk, "targetX", blob.targetX);
            put(pk, "targetY", blob.targetY);
            put(pk, "errX", errX);
            put(pk, "errY", errY);
            put(pk, "heading (deg)", Math.toDegrees(blob.odo.getHeading()));
            put(pk, "heading err (deg)", Math.toDegrees(blob.error));
            put(pk, "overshoot (in)", overshoot);
            put(pk, "worst overshoot (in)", worstOvershoot);
            put(pk, "leg time (s)", lastLegTime);
            put(pk, "best leg time (s)", bestLegTime);
            put(pk, "speed (in/s)", speed);
            put(pk, "max speed (in/s)", maxSpeed);
            put(pk, "velX", blob.odo.getVelX());
            put(pk, "velY", blob.odo.getVelY());
            put(pk, "pid out x", blob.x);
            put(pk, "pid out y", blob.y);
            put(pk, "pid out rot", blob.rotation);
            double[] w = blob.getWheelCommand();
            put(pk, "wheels LF LB RF RB", String.format("%.2f %.2f %.2f %.2f", w[0], w[1], w[2], w[3]));
            put(pk, "battery (V)", blob.getBatteryVoltage());
            put(pk, "loop (ms)", dt * 1000);
            if (rst) {
                put(pk, "rst fault", String.valueOf(blob.rstFault));
                put(pk, "rst warning", String.valueOf(blob.rstWarning));
                put(pk, "rst ref f/l/w", String.format("%.1f %.1f %.2f",
                        blob.rst.forwardReference, blob.rst.lateralReference, blob.rst.angularReference));
            }

            if (DRAW_FIELD) {
                Canvas c = pk.fieldOverlay();
                c.setStrokeWidth(1);
                c.setStroke("#7A869A");
                c.strokeLine(origin.getX(), origin.getY(), outX, outY);
                c.setStroke("#FF5630");
                c.strokeCircle(blob.targetX, blob.targetY, 2);
                double rx = blob.odo.getX(), ry = blob.odo.getY(), rh = blob.odo.getHeading();
                c.setStroke("#FFAB00"); c.setFill("#FFAB00");
                c.fillCircle(rx, ry, 2);
                c.strokeLine(rx, ry, rx + 8 * Math.cos(rh), ry + 8 * Math.sin(rh));
            }

            telemetry.update();
            long now = System.currentTimeMillis();
            if (now - lastPacketMs >= 50) { dash.sendTelemetryPacket(pk); lastPacketMs = now; }
        }
    }


    private void put(TelemetryPacket pk, String key, double v) {
        telemetry.addData(key, "%.2f", v);
        pk.put(key, v);
    }
    private void put(TelemetryPacket pk, String key, int v) {
        telemetry.addData(key, v);
        pk.put(key, v);
    }
    private void put(TelemetryPacket pk, String key, String v) {
        telemetry.addData(key, v);
        pk.put(key, v);
    }
}
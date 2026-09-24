package org.firstinspires.ftc.teamcode.utils;

import com.blob.Blob;
import com.blob.BlobParams;
import com.blob.control.DriveFeedforward;
import com.blob.control.RSTDrive;

/**
 * Shoot-on-the-move solver for an FTC turret shooter (BIOBUZZ), wired for the blob follower.
 *
 * Units match blob: INCHES, seconds, RADIANS. Field frame is the localizer's: +X/+Y as set by
 * setPose(), heading CCW positive, 0 = +X. Uses blob.odo.getHeading() (the raw field heading),
 * never blob.realHeading / getRealHeading(), which are blob's mirrored convention.
 *
 * Each loop:
 *   blob.update();
 *   solver.setCommandStick(strafe, forward, turn, blob.maxPower);   // teleop: same args you give setTargetVector
 *   // or solver.setCommandRst(blob.rst);                             // auto in State.RST
 *   // or solver.clearCommand();                                      // auto in State.PID
 *   solver.updateFromBlob(blob, timer.seconds());
 *   turretServo.setPosition(solver.turretServoPos);
 *   hoodServo.setPosition(solver.hoodServoPos);
 *   launcher.setTargetVelocity(solver.targetVelocity);
 *   if (fireRequested && solver.isReadyToShoot(launcher.isAtTargetVelocity(), timer.seconds())) feed();
 */
public class ShotSolver {

    // ============================ TUNING CONSTANTS ============================

    // Up-CELL opening center, field frame, inches. Depends on where you setPose() the origin.
    // Switch between the two CELL positions when the HIVE tips.
    public double goalX = 72.0, goalY = 72.0;

    // Turret pivot offset from the localizer's tracking point, ROBOT frame, inches.
    // +x forward, +y left. 0,0 if the pivot sits on the tracked point.
    public double turretOffX = 4.0, turretOffY = 0.0;

    // Lookup tables measured on the field. Distances ascending, inches (read realDist off
    // telemetry when calibrating). Linearly interpolated, clamped at the ends.
    public double[] tableDist   = {40,   60,   80,   100,  120,  140,  160 };
    // Flywheel velocity in the units your Launcher uses (ticks/s from DcMotorEx.getVelocity()).
    // Defaults = RPM * 28/60 for a goBILDA 6000 RPM motor; replace with your regression output.
    public double[] tableVel    = {1213, 1307, 1423, 1540, 1657, 1773, 1890};
    public double[] tableHood   = {0.20, 0.28, 0.35, 0.42, 0.48, 0.53, 0.57};
    public double[] tableFlight = {0.45, 0.52, 0.60, 0.67, 0.74, 0.81, 0.88}; // seconds

    // The ONE knob for lead tuning. 1.0 = trust the flight table exactly.
    public double leadScale = 1.0;

    // Feeder command -> pollen leaves the wheels (+ ~0.05 s filter lag). Slow-mo video.
    public double releaseLatency = 0.15;

    // Turret TRACKING delay (servo response + loop + odometry), not the feeder delay.
    public double turretLag = 0.08;

    // Drivetrain response model, inches. Derived from blob's identified constants by
    // deriveLimitsFromParams() when they exist, otherwise measured with a step test.
    public double vMax       = 60.0;   // in/s at full forward stick
    public double vMaxStrafe = 45.0;   // in/s at full strafe stick
    public double aMax       = 150.0;  // in/s^2 speeding up
    public double aMaxBrake  = 150.0;  // in/s^2 slowing down
    public double omegaMax   = Math.toRadians(220);  // rad/s at full turn stick
    public double alphaMax   = Math.toRadians(900);  // rad/s^2

    // EMA on top of blob's (very light) velocity filter. Higher = faster, noisier.
    public double velAlpha = 0.5;
    public double accAlpha = 0.2;

    // Safety limits, inches
    public double minDt             = 0.004;
    public double maxPlausibleSpeed = 120.0;  // in/s, reject samples above this
    public double deadbandSpeed     = 3.0;    // in/s, below this no lead
    public double maxLead           = 40.0;   // in, clamp on the lead vector
    public double maxTurretStep     = Math.toRadians(20); // rad per loop
    public double minDist = 30.0, maxDist = 170.0;       // shooting envelope

    // Ready-to-shoot gates
    public double velTolerance            = 25.0;   // absolute, same units as tableVel (Launcher.errorInVel)
    public double maxMismatchToShoot      = 15.0;                 // in/s, |v_cmd - v_meas|
    public double maxAccelToShoot         = 120.0;                // in/s^2, fallback when no command
    public double maxOmegaToShoot         = Math.toRadians(150);
    public double maxOmegaMismatchToShoot = Math.toRadians(30);
    public double settleTime              = 0.15;
    public double largeTurretMove         = Math.toRadians(4);
    public double largeHoodMove           = 0.03;

    // Turret servo calibration: servoPos = turretServoCenter + angle * turretServoPerRad
    public double turretServoCenter = 0.50;
    public double turretServoPerRad = 0.5 / Math.toRadians(150);
    public double turretMinAngle = Math.toRadians(-140);
    public double turretMaxAngle = Math.toRadians( 140);
    public double minVel = 0, maxVel = 2700;         // clamp, same units as tableVel

    // ============================ STATE / OUTPUTS =============================

    public double vx, vy;           // filtered pivot velocity, field frame, in/s
    public double ax, ay;           // in/s^2
    public double omega;            // rad/s
    public double heading;          // rad, raw field heading

    public double cmdVx, cmdVy, cmdOmega;
    public boolean hasCommand = false;
    public double mismatch, omegaMismatch;

    public double vxRel, vyRel, omegaRel, headingAim;

    public double turretFieldAngle, turretAngle, turretServoPos, hoodServoPos;
    public double targetVelocity, flightTime, realDist, virtualDist, leadX, leadY;
    public boolean inEnvelope;

    private double px, py, prevPx, prevPy, prevVx, prevVy, prevHeading;
    private double prevTime = -1;
    private double lastTurretCmd = 0, lastHoodCmd = 0, lastBigMoveTime = -1e9;
    private boolean hasHistory = false;

    // ============================ BLOB INPUT ==================================

    /**
     * Reads pose, velocity, acceleration and angular velocity from blob's localizer.
     * Call after blob.update(). Velocity is moved from the tracking point to the turret pivot
     * (adds omega x r), so a spin contributes the tangential velocity the pollen inherits.
     */
    public void updateFromBlob(Blob blob, double now) {
        double rx0 = blob.odo.getX(), ry0 = blob.odo.getY();
        computePivot(rx0, ry0, blob.odo.getHeading());

        double w  = blob.odo.getAngularVelocity();
        double rx = px - rx0, ry = py - ry0;                 // pivot offset, field frame
        double vPivotX = blob.odo.getVelX() - w * ry;
        double vPivotY = blob.odo.getVelY() + w * rx;

        double dt = (prevTime < 0) ? 0 : now - prevTime;
        if (Math.hypot(vPivotX, vPivotY) <= maxPlausibleSpeed) {
            vx = ema(vx, vPivotX, velAlpha);
            vy = ema(vy, vPivotY, velAlpha);
        }
        // blob's localizer already filters acceleration; blend it lightly
        ax = ema(ax, blob.odo.getAccX(), accAlpha);
        ay = ema(ay, blob.odo.getAccY(), accAlpha);
        omega = ema(omega, w, velAlpha);

        prevPx = px; prevPy = py; prevVx = vx; prevVy = vy;
        prevHeading = heading; prevTime = now; hasHistory = true;
        if (dt >= 0) solve(now);
    }

    /**
     * Teleop: pass the same three numbers you pass to blob.setTargetVector(x, y, rx), plus
     * blob.maxPower. Conventions are blob's: x = strafe (+right), y = forward, rx = turn (+clockwise).
     */
    public void setCommandStick(double strafe, double forward, double turn, double maxPower) {
        // reproduce setTargetVector's normalisation so a saturated stick predicts a real speed
        double denom = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);
        double scale = maxPower / denom;
        double fwd  =  forward * scale * vMax;
        double left = -strafe  * scale * vMaxStrafe;
        double w    = -turn    * scale * omegaMax;
        setCommandRobotVelocity(fwd, left, w);
    }

    /** Autonomous in State.RST: the profile's own references (forward, left, CCW; in/s, rad/s). */
    public void setCommandRst(RSTDrive rst) {
        setCommandRobotVelocity(rst.forwardReference, rst.lateralReference, rst.angularReference);
    }

    /** Robot-frame commanded velocity: forward, left (in/s), CCW (rad/s). */
    public void setCommandRobotVelocity(double forward, double left, double w) {
        double c = Math.cos(heading), s = Math.sin(heading);
        double rx = turretOffX * c - turretOffY * s;
        double ry = turretOffX * s + turretOffY * c;
        cmdOmega = w;
        cmdVx = forward * c - left * s - w * ry;
        cmdVy = forward * s + left * c + w * rx;
        hasCommand = true;
    }

    /** No usable command (e.g. State.PID): fall back to measured acceleration. */
    public void clearCommand() { hasCommand = false; }

    /**
     * Fill vMax / vMaxStrafe / aMax / omegaMax / alphaMax from blob's identified drivetrain
     * constants, if Autotune has measured them. Leaves a value alone when its constants are 0.
     * Call once in init with blob.getBatteryVoltage().
     */
    public void deriveLimitsFromParams(BlobParams p, double volts) {
        DriveFeedforward f = new DriveFeedforward(p.forwardKS, p.forwardKV, p.forwardKA);
        DriveFeedforward l = new DriveFeedforward(p.lateralKS, p.lateralKV, p.lateralKA);
        DriveFeedforward a = new DriveFeedforward(p.angularKS, p.angularKV, p.angularKA);
        if (f.kV > 0) {
            vMax = f.maxVelocity(volts);
            if (f.kA > 0) { aMax = f.maxAcceleration(volts, 0); aMaxBrake = aMax; }
        }
        if (l.kV > 0) vMaxStrafe = l.maxVelocity(volts);
        if (a.kV > 0) {
            omegaMax = a.maxVelocity(volts);
            if (a.kA > 0) alphaMax = a.maxAcceleration(volts, 0);
        }
    }

    // ===================== GENERIC POSE INPUT (no blob) =======================

    /** Pose-only input; velocity by differencing. Use if you run without blob. */
    public void update(double robotX, double robotY, double robotHeading, double now) {
        computePivot(robotX, robotY, robotHeading);
        updateVelocity(now);
        solve(now);
    }

    public void updateVelocity(double now) {
        if (!hasHistory) {
            prevPx = px; prevPy = py; prevHeading = heading; prevTime = now;
            hasHistory = true;
            return;
        }
        double dt = now - prevTime;
        if (dt < minDt) return;
        double rawVx = (px - prevPx) / dt, rawVy = (py - prevPy) / dt;
        double rawOmega = wrap(heading - prevHeading) / dt;
        if (Math.hypot(rawVx, rawVy) <= maxPlausibleSpeed) {
            vx = ema(vx, rawVx, velAlpha);
            vy = ema(vy, rawVy, velAlpha);
            ax = ema(ax, (vx - prevVx) / dt, accAlpha);
            ay = ema(ay, (vy - prevVy) / dt, accAlpha);
        }
        omega = ema(omega, rawOmega, velAlpha);
        prevPx = px; prevPy = py; prevVx = vx; prevVy = vy;
        prevHeading = heading; prevTime = now;
    }

    private void computePivot(double robotX, double robotY, double robotHeading) {
        heading = robotHeading;
        double c = Math.cos(heading), s = Math.sin(heading);
        px = robotX + turretOffX * c - turretOffY * s;
        py = robotY + turretOffX * s + turretOffY * c;
    }

    // ============================ SOLVER =====================================

    private void solve(double now) {
        predictRelease();

        realDist = Math.hypot(goalX - px, goalY - py);
        double d = realDist, tx = goalX, ty = goalY;
        for (int i = 0; i < 2; i++) {
            flightTime = estimateFlightTime(d);
            double[] t = calculateCompensatedTarget(flightTime);
            tx = t[0]; ty = t[1];
            d = Math.hypot(tx - px, ty - py);
        }
        virtualDist = d;
        inEnvelope = virtualDist >= minDist && virtualDist <= maxDist;

        turretFieldAngle = Math.atan2(ty - py, tx - px);
        turretAngle = calculateTurretAngle(turretFieldAngle, headingAim);
        turretServoPos = turretAngleToServo(turretAngle, now);
        targetVelocity = calculateShooterVelocity(virtualDist);
        hoodServoPos = calculateHoodPosition(virtualDist, now);
    }

    private void predictRelease() {
        if (hasCommand) {
            double dvx = cmdVx - vx, dvy = cmdVy - vy;
            mismatch = Math.hypot(dvx, dvy);
            boolean braking = Math.hypot(cmdVx, cmdVy) < Math.hypot(vx, vy);
            double dvMax = (braking ? aMaxBrake : aMax) * releaseLatency;
            if (mismatch > dvMax) { dvx *= dvMax / mismatch; dvy *= dvMax / mismatch; }
            vxRel = vx + dvx; vyRel = vy + dvy;

            double dw = cmdOmega - omega;
            omegaMismatch = Math.abs(dw);
            double dwMax = alphaMax * turretLag;
            omegaRel = omega + clamp(dw, -dwMax, dwMax);
        } else {
            mismatch = 0; omegaMismatch = 0;
            vxRel = vx + ax * releaseLatency;
            vyRel = vy + ay * releaseLatency;
            if (vxRel * vx + vyRel * vy <= 0) { vxRel = 0; vyRel = 0; }
            omegaRel = omega;
        }
        headingAim = heading + omegaRel * turretLag;
    }

    public double estimateFlightTime(double dist) {
        return interp(tableDist, tableFlight, dist);
    }

    public double[] calculateCompensatedTarget(double tFlight) {
        double speed = Math.hypot(vxRel, vyRel);
        leadX = 0; leadY = 0;
        if (speed > deadbandSpeed) {
            leadX = vxRel * tFlight * leadScale;
            leadY = vyRel * tFlight * leadScale;
            double len = Math.hypot(leadX, leadY);
            if (len > maxLead) { leadX *= maxLead / len; leadY *= maxLead / len; }
        }
        return new double[]{goalX - leadX, goalY - leadY};
    }

    public double calculateTurretAngle(double fieldAngle, double robotHeading) {
        return wrap(fieldAngle - robotHeading);
    }

    private double turretAngleToServo(double angle, double now) {
        angle = clamp(angle, turretMinAngle, turretMaxAngle);
        double step = clamp(angle - lastTurretCmd, -maxTurretStep, maxTurretStep);
        double cmd = lastTurretCmd + step;
        if (Math.abs(cmd - lastTurretCmd) > largeTurretMove) lastBigMoveTime = now;
        lastTurretCmd = cmd;
        return clamp(turretServoCenter + cmd * turretServoPerRad, 0.0, 1.0);
    }

    public double calculateShooterVelocity(double dist) {
        return clamp(interp(tableDist, tableVel, dist), minVel, maxVel);
    }

    public double calculateHoodPosition(double dist, double now) {
        double cmd = clamp(interp(tableDist, tableHood, dist), 0.0, 1.0);
        if (Math.abs(cmd - lastHoodCmd) > largeHoodMove) lastBigMoveTime = now;
        lastHoodCmd = cmd;
        return cmd;
    }

    /** Pass launcher.isAtTargetVelocity() (or the numeric overload below). */
    public boolean isReadyToShoot(boolean flywheelAtSpeed, double now) {
        boolean settled  = (now - lastBigMoveTime) >= settleTime;
        boolean motionOk = hasCommand ? (mismatch <= maxMismatchToShoot)
                : (Math.hypot(ax, ay) <= maxAccelToShoot);
        boolean omegaOk  = Math.abs(omega) <= maxOmegaToShoot
                && (!hasCommand || omegaMismatch <= maxOmegaMismatchToShoot);
        boolean inRange  = turretAngle > turretMinAngle && turretAngle < turretMaxAngle;
        boolean turretOk = Math.abs(lastTurretCmd - turretAngle) < Math.toRadians(1);
        return inEnvelope && flywheelAtSpeed && settled && motionOk && omegaOk && inRange && turretOk;
    }

    public boolean isReadyToShoot(double measuredVelocity, double now) {
        return isReadyToShoot(Math.abs(measuredVelocity - targetVelocity) <= velTolerance, now);
    }

    // ============================ HELPERS =====================================

    private static double ema(double old, double sample, double alpha) { return old + alpha * (sample - old); }
    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    private static double wrap(double a) {
        while (a > Math.PI)  a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private static double interp(double[] xs, double[] ys, double x) {
        if (x <= xs[0]) return ys[0];
        int n = xs.length;
        if (x >= xs[n - 1]) return ys[n - 1];
        int i = 0;
        while (x > xs[i + 1]) i++;
        double f = (x - xs[i]) / (xs[i + 1] - xs[i]);
        return ys[i] + f * (ys[i + 1] - ys[i]);
    }
}
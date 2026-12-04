package org.firstinspires.ftc.teamcode.turretFunny;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.config.Coordinates;

@Config
public class TurretAimer {
    @Config
    public static class Params {
        public double offsetX = -0.751, offsetY = 0;   // pivot fata de punctul urmarit de odometrie, cadrul robot
        public double muzzleLateral = 0;  // cat e axa de tragere la STANGA pivotului (inch)
        public double ticksPerRev = 24576;
        public double encoderSign = 1;    // +1 daca ticks cresc cand tureta merge CCW vazuta de sus
        public double zeroAngle = Math.PI; // phi la ticks = 0
        public double minMech = -180, maxMech = 180; // limitele mecanice, in mech  //100 stanga 230 dreapta
        public double leadTime = 0;       // s; compenseaza intarzierea pozei
//        public static double funnyOffsetClose = 3; //deg
//        public static double funnyOffsetFar = -4; //deg
        public static double funnyOffset = 0;
    }

    // Rezultatele ultimului calcul (refolosite, fara alocari in bucla)
    public double pivotX, pivotY, distance;
    public double firingAngle;   // directia ceruta in teren
    public double robotAngle;    // phi cerut
    public double targetTicks;
    public double targetTicksPerSec;
    public boolean reachable;

    /** v* in cadrul terenului, omega CCW+. currentTicks alege ramura cand exista doua solutii. */
    public void compute(double x, double y, double h,
                        double vx, double vy, double omega,
                        double goalX, double goalY,
                        double currentTicks, Params p) {
        x += vx * p.leadTime;
        y += vy * p.leadTime;
        h += omega * p.leadTime;

        double c = Math.cos(h), s = Math.sin(h);
        double rx = p.offsetX * c - p.offsetY * s;
        double ry = p.offsetX * s + p.offsetY * c;
        pivotX = x + rx;
        pivotY = y + ry;

        double dx = goalX - pivotX, dy = goalY - pivotY;
        distance = Math.hypot(dx, dy);

        // Axa de tragere e paralela cu directia turelei, la muzzleLateral stanga de pivot.
        // Ca sa treaca prin tinta: d * sin(alpha - psi) = a  =>  psi = alpha - asin(a / d)
        double ratio = distance > 1e-6 ? clamp(p.muzzleLateral / distance, -1, 1) : 0;
        firingAngle = wrap(Math.atan2(dy, dx) - Math.asin(ratio));
//        double offsetFar = y > Coordinates.SWITCH_GOAL_Y ? -1 * Params.funnyOffsetFar : Params.funnyOffsetFar;
//        double offsetClose = y > Coordinates.SWITCH_GOAL_Y ? -1 * Params.funnyOffsetClose : Params.funnyOffsetClose;
//        robotAngle = wrap(firingAngle - h + Math.toRadians(x > Coordinates.SWITCH_CORNER_RIGHT_A_X ? offsetFar : offsetClose));

        robotAngle = wrap(firingAngle - h + Math.toRadians(Params.funnyOffset));

        // Viteza pivotului = v + omega x r;  d(alpha)/dt = (dy*vpx - dx*vpy) / d^2
        double vpx = vx - omega * ry, vpy = vy + omega * rx;
        double d2 = Math.max(distance * distance, 1.0);
        double robotAngleRate = (dy * vpx - dx * vpy) / d2 - omega;

        targetTicks = ticksForRobotAngle(robotAngle, currentTicks, p);
        targetTicksPerSec = reachable
                ? p.encoderSign * robotAngleRate * p.ticksPerRev / (2 * Math.PI)
                : 0;
    }

    public void compute(double x, double y, double h,
                        double vx, double vy, double omega,
                        double goalX, double goalY,
                        double currentTicks, Params p, double teleopOffset) {
        x += vx * p.leadTime;
        y += vy * p.leadTime;
        h += omega * p.leadTime;

        double c = Math.cos(h), s = Math.sin(h);
        double rx = p.offsetX * c - p.offsetY * s;
        double ry = p.offsetX * s + p.offsetY * c;
        pivotX = x + rx;
        pivotY = y + ry;

        double dx = goalX - pivotX, dy = goalY - pivotY;
        distance = Math.hypot(dx, dy);

        // Axa de tragere e paralela cu directia turelei, la muzzleLateral stanga de pivot.
        // Ca sa treaca prin tinta: d * sin(alpha - psi) = a  =>  psi = alpha - asin(a / d)
        double ratio = distance > 1e-6 ? clamp(p.muzzleLateral / distance, -1, 1) : 0;
        firingAngle = wrap(Math.atan2(dy, dx) - Math.asin(ratio));
//        double offsetFar = y > Coordinates.SWITCH_GOAL_Y ? -1 * Params.funnyOffsetFar : Params.funnyOffsetFar;
//        double offsetClose = y > Coordinates.SWITCH_GOAL_Y ? -1 * Params.funnyOffsetClose : Params.funnyOffsetClose;
//        robotAngle = wrap(firingAngle - h + Math.toRadians(x > Coordinates.SWITCH_CORNER_RIGHT_A_X ? offsetFar : offsetClose));

        robotAngle = wrap(firingAngle - h + Math.toRadians(Params.funnyOffset) + Math.toRadians(teleopOffset));

        // Viteza pivotului = v + omega x r;  d(alpha)/dt = (dy*vpx - dx*vpy) / d^2
        double vpx = vx - omega * ry, vpy = vy + omega * rx;
        double d2 = Math.max(distance * distance, 1.0);
        double robotAngleRate = (dy * vpx - dx * vpy) / d2 - omega;

        targetTicks = ticksForRobotAngle(robotAngle, currentTicks, p);
        targetTicksPerSec = reachable
                ? p.encoderSign * robotAngleRate * p.ticksPerRev / (2 * Math.PI)
                : 0;
    }

    /** Alege, dintre phi + 2*pi*k, solutia din limite cea mai apropiata de pozitia curenta. */
    public double ticksForRobotAngle(double phi, double currentTicks, Params p) {
        double raw = p.encoderSign * wrap(phi - p.zeroAngle);
        double current = 2 * Math.PI * currentTicks / p.ticksPerRev;

        double k0 = Math.rint((current - raw) / (2 * Math.PI));
        double best = Double.NaN;
        for (int i = -2; i <= 2; i++) {
            double candidate = raw + 2 * Math.PI * (k0 + i);
            if (candidate >= Math.toRadians(p.minMech) && candidate <= Math.toRadians(p.maxMech)
                    && (Double.isNaN(best) || Math.abs(candidate - current) < Math.abs(best - current))) {
                best = candidate;
            }
        }

        reachable = !Double.isNaN(best);
        if (!reachable) { // zona moarta: ramai la limita cea mai apropiata unghiular de tinta
            double toMin = Math.abs(wrap(raw - Math.toRadians(p.minMech)));
            double toMax = Math.abs(wrap(raw - Math.toRadians(p.maxMech)));
            best = toMin <= toMax ? Math.toRadians(p.minMech) : Math.toRadians(p.maxMech);
        }
        return best * p.ticksPerRev / (2 * Math.PI);
    }

    /** phi real, din encoder. */
    public static double measuredRobotAngle(double ticks, Params p) {
        return wrap(p.zeroAngle + p.encoderSign * 2 * Math.PI * ticks / p.ticksPerRev);
    }

    /** In (-pi, pi], indiferent de semn si de cate ture are intrarea. */
    public static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
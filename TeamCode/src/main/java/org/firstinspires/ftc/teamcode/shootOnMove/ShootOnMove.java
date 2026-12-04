package org.firstinspires.ftc.teamcode.shootOnMove;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShootOnMove {

    // ---------------- de reglat ----------------
    // Timp de zbor masurat: distanta (in) -> secunde. VALORILE DE AICI SUNT DOAR EXEMPLU.
    public double[] dist   = {71.7, 89.1 };
    public double[] flight = {0.77,  0,96};

    public double latency   = 0.25;  // s, de la comanda de tragere pana iese mingea
    public double leadScale = 1.0;   // 0 = opreste complet compensarea, 1 = completa
    public double velAlpha  = 0.4;   // filtru viteza, 0..1 (mai mare = mai rapid, mai zgomotos)
    public double minSpeed  = 10.0;   // in/s, sub asta nu se aplica lead (zgomot de odometrie)
    public double maxLead   = 50.0;  // in, limita de siguranta pentru deplasarea tintei
    public double steadyAccel = 100.0; // in/s^2, peste asta nu e voie sa tragi (de reglat, vezi som.accel)

    // ---------------- rezultate ----------------
    public double aimX, aimY;        // tinta virtuala (da-o turelei in loc de tinta reala)
    public double aimDist;           // distanta pana la tinta virtuala (pentru RPM / hood)
    public double flightTime;        // timpul de zbor folosit
    public double leadX, leadY;      // cat s-a mutat tinta
    public double vx, vy;            // viteza filtrata
    public double accel;             // in/s^2, modul
    public boolean steady = false;   // true daca viteza e aproape constanta

    private boolean first = true;

    public void update(double dt, double rawVx, double rawVy,
                       double px, double py, double gx, double gy) {
        double oldVx = vx, oldVy = vy;
        if (first) {
            vx = rawVx; vy = rawVy; oldVx = vx; oldVy = vy;
            first = false;
        } else {
            vx += velAlpha * (rawVx - vx);
            vy += velAlpha * (rawVy - vy);
        }
        accel = dt > 1e-4 ? Math.hypot(vx - oldVx, vy - oldVy) / dt : 0;
        steady = accel < steadyAccel;

        double lvx = vx * leadScale, lvy = vy * leadScale;
        if (Math.hypot(vx, vy) < minSpeed) { lvx = 0; lvy = 0; }

        double t = interp(Math.hypot(gx - px, gy - py));
        double d = 0;
        for (int i = 0; i < 5; i++) {
            leadX = lvx * (t + latency);
            leadY = lvy * (t + latency);
            double mag = Math.hypot(leadX, leadY);
            if (mag > maxLead) { leadX *= maxLead / mag; leadY *= maxLead / mag; }
            aimX = gx - leadX;
            aimY = gy - leadY;
            d = Math.hypot(aimX - px, aimY - py);
            t = interp(d);
        }
        aimDist = d;
        flightTime = t;
    }

    public void reset() {
        vx = 0;
        vy = 0;
        accel = 0;
        steady = false;
        first = true;
    }

    /** Interpolare liniara in tabel, cu capetele fixe. */
    public double interp(double d) {
        if (d <= dist[0]) return flight[0];
        for (int i = 1; i < dist.length; i++) {
            if (d <= dist[i]) {
                double f = (d - dist[i - 1]) / (dist[i] - dist[i - 1]);
                return flight[i - 1] + f * (flight[i] - flight[i - 1]);
            }
        }
        return flight[flight.length - 1];
    }
}
package org.firstinspires.ftc.teamcode.shootOnMove;

import java.util.Random;
public class SomCheck {
    static void ok(boolean b,String m){ if(!b) throw new RuntimeException("FAIL "+m); System.out.println("OK "+m);}
    public static void main(String[] z){
        Random r=new Random(2); double worst=0, worstT=0; int n=0;
        for(int i=0;i<200000;i++){
            ShootOnMove s=new ShootOnMove(); s.velAlpha=1; s.maxLead=1e9;
            double px=r.nextDouble()*144,py=r.nextDouble()*144,gx=r.nextDouble()*144,gy=r.nextDouble()*144;
            double d=Math.hypot(gx-px,gy-py); if(d<45||d>130) continue;
            double sp=r.nextDouble()*60+5, an=r.nextDouble()*6.283, vx=sp*Math.cos(an), vy=sp*Math.sin(an);
            s.update(0.02,vx,vy,px,py,gx,gy); n++;
            // fizica: viteza mingii fata de robot spre tinta virtuala, zbor in s.flightTime; adauga viteza robotului
            double ux=(s.aimX-px)/s.flightTime, uy=(s.aimY-py)/s.flightTime;
            double lx=px+(ux+vx)*(s.flightTime+0)+0, ly=py+(uy+vy)*s.flightTime;
            // plecare dupa latenta: robotul a avansat v*latency, aceeasi viteza relativa
            lx+=vx*s.latency; ly+=vy*s.latency;
            worst=Math.max(worst,Math.hypot(lx-gx,ly-gy));
            worstT=Math.max(worstT,Math.abs(s.flightTime-s.interp(Math.hypot(s.aimX-px,s.aimY-py))));
        }
        ok(worst<0.5,"aterizeaza in tinta, "+n+" cazuri, ratare max "+worst+" in");
        ShootOnMove s=new ShootOnMove(); s.update(.02,0,0,0,0,100,0);
        ok(s.aimX==100&&s.aimY==0&&s.leadX==0,"viteza 0 => fara lead");
        s=new ShootOnMove(); s.update(.02,1,1,0,0,100,0);
        ok(s.leadX==0,"sub minSpeed => fara lead");
        // eroare timp de zbor => ratare = v * dt
        s=new ShootOnMove(); s.velAlpha=1; s.maxLead=1e9; s.latency=0;
        s.update(.02,0,40,0,0,100,0); double t=s.flightTime;
        System.out.printf("lateral 40 in/s, t=%.3f s: lead %.2f in; cu t gresit cu 0.05 s ratezi %.1f in%n",t,s.leadY,40*0.05);
        s=new ShootOnMove(); s.update(.02,0,0,0,0,100,0); s.update(.02,0,50,0,0,100,0);
        ok(!s.steady,"pornire brusca (accel mare) => steady=false");
        s=new ShootOnMove(); for(int i=0;i<200;i++) s.update(.02,0,40,0,0,100,0);
        ok(s.steady,"viteza constanta => steady=true");
        s=new ShootOnMove(); s.update(.02,0,100,0,0,100,0);
        ok(Math.abs(Math.hypot(s.leadX,s.leadY)-40)<1e-9,"maxLead limiteaza deplasarea");
    }}
package org.firstinspires.ftc.teamcode.turretFunny;

import java.util.Random;
public class AimerCheck {
    static void ok(boolean b,String m){ if(!b) throw new RuntimeException(m); System.out.println("OK "+m);}
    public static void main(String[] z){
        Random r=new Random(1); TurretAimer A=new TurretAimer();
        // 1 echivalenta cu formula veche pe valorile implicite
        TurretAimer.Params p=new TurretAimer.Params(); p.offsetX=.751; double max=0;
        for(int i=0;i<200000;i++){double x=r.nextDouble()*144,y=r.nextDouble()*144,h=(r.nextDouble()-.5)*40,gx=r.nextDouble()*144,gy=r.nextDouble()*144;
            A.compute(x,y,h,0,0,0,gx,gy,0,p);
            double tx=x+.751*Math.cos(h),ty=y+.751*Math.sin(h);
            double old=TurretAimer.wrap(Math.atan2(gy-ty,gx-tx)-h+Math.PI);
            max=Math.max(max,Math.abs(TurretAimer.wrap(old-2*Math.PI*A.targetTicks/22528)));}
        ok(max<1e-9,"valorile implicite = formula veche, max dif "+max);
        // 2 linia de tragere trece prin tinta, parametri aleatori
        max=0;int n=0;
        for(int i=0;i<300000;i++){TurretAimer.Params q=new TurretAimer.Params();
            q.offsetX=(r.nextDouble()-.5)*16;q.offsetY=(r.nextDouble()-.5)*16;q.muzzleLateral=(r.nextDouble()-.5)*4;
            q.encoderSign=r.nextBoolean()?1:-1;q.zeroAngle=(r.nextDouble()-.5)*6.28;q.ticksPerRev=8192+r.nextDouble()*30000;q.minMech=-4;q.maxMech=4;
            double x=r.nextDouble()*144,y=r.nextDouble()*144,h=(r.nextDouble()-.5)*40,gx=r.nextDouble()*144,gy=r.nextDouble()*144;
            A.compute(x,y,h,0,0,0,gx,gy,r.nextDouble()*q.ticksPerRev-q.ticksPerRev/2,q);
            if(A.distance<5)continue; n++;
            double phi=TurretAimer.measuredRobotAngle(A.targetTicks,q),d=h+phi;
            double ex=gx-A.pivotX,ey=gy-A.pivotY; // distanta semnata la stanga axei
            double left=-Math.sin(d)*ex+Math.cos(d)*ey, fwd=Math.cos(d)*ex+Math.sin(d)*ey;
            if(fwd<0) throw new RuntimeException("trage invers");
            max=Math.max(max,Math.abs(left-q.muzzleLateral));}
        ok(max<1e-9,"axa trece prin tinta in "+n+" cazuri, eroare max "+max+" in");
        // 3 limite si continuitate
        TurretAimer.Params q=new TurretAimer.Params();q.zeroAngle=Math.PI;q.minMech=Math.toRadians(-100);q.maxMech=Math.toRadians(100);
        A.compute(0,0,0,0,0,0,10,0,0,q); ok(!A.reachable&&Math.abs(Math.abs(A.targetTicks)-22528*100/360.)<1e-6,"tinta in zona moarta: reachable=false, ramane la limita");
        q.minMech=Math.toRadians(-270);q.maxMech=Math.toRadians(270);q.zeroAngle=0;
        double cur=0,maxStep=0; for(int i=0;i<=1300;i++){double h=-Math.toRadians(i*.1*2);A.compute(0,0,h,0,0,0,50,0,cur,q);maxStep=Math.max(maxStep,Math.abs(A.targetTicks-cur));cur=A.targetTicks;}
        System.out.println("salt max la 260 grade rotatie cu interval +-270: "+maxStep+" ticks");
        ok(maxStep<20,"fara salt la trecerea prin +-180");
        // 4 viteza FF vs derivata numerica
        TurretAimer.Params v=new TurretAimer.Params();v.offsetX=5;v.offsetY=-2;v.minMech=-10;v.maxMech=10;v.zeroAngle=0;double e=1e-5;max=0;
        for(int i=0;i<20000;i++){double x=r.nextDouble()*40,y=r.nextDouble()*40,h=r.nextDouble()*6,vx=(r.nextDouble()-.5)*60,vy=(r.nextDouble()-.5)*60,w=(r.nextDouble()-.5)*6,gx=100,gy=100;
            A.compute(x,y,h,vx,vy,w,gx,gy,0,v);double t0=A.targetTicks,f=A.targetTicksPerSec;
            A.compute(x+vx*e,y+vy*e,h+w*e,vx,vy,w,gx,gy,t0,v);double num=(A.targetTicks-t0)/e;max=Math.max(max,Math.abs(num-f));}
        ok(max<1,"feedforward = derivata numerica, dif max "+max+" ticks/s");
    }}
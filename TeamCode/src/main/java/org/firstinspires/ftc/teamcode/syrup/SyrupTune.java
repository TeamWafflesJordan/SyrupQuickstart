package org.firstinspires.ftc.teamcode.syrup;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import syrup.*;

@TeleOp(name="Syrup Tune",group="Syrup")
public final class SyrupTune extends LinearOpMode {
    private TuneModel model=new TuneModel();
    private Follower.Drive drive;
    private Route.Localizer pose;
    private GainReview.Set custom;
    private void show(String status){
        GainReview.Set proposal=GainReview.pending;
        TunePage.report=model.report(status)+(custom==null?"":"\nCustom "+custom+" | RB + Left")+
          (proposal==null?"":"\nReview "+proposal+" | LB+A accept / LB+B reject");
        telemetry.addLine(TunePage.report);
        telemetry.addLine("Hold RB + A forward or RB + X left. RB + Up turn / Down ramp. RB + Right AutoTune. Y resets.");
        telemetry.update();
    }
    private void saveDriveStatus(String status){
        String report=model.report(status);
        if(model.count[0]+model.count[1]>0)TunePage.save("Drive diagnostics",report);
        if(report.contains("REF_VOLTS"))TunePage.save("Drive",report);
    }
    private boolean held(int axis){
        boolean[] keys={gamepad1.a,gamepad1.x,gamepad1.dpad_up,gamepad1.dpad_down,gamepad1.dpad_right,gamepad1.dpad_left};
        int n=0;for(boolean key:keys)if(key)n++;
        return !gamepad1.left_bumper&&gamepad1.right_bumper&&!gamepad1.b&&!gamepad1.y&&n==1&&keys[axis];
    }
    private String compare(int key) throws InterruptedException {
        if(!model.report("").contains("REF_VOLTS"))return "Finish six consistent drive runs first";
        Trials trials=model.trials;
        if(key==5&&custom==null)return "Accept gains first";
        if(key==4&&trials.n>=6)return "Comparison complete";
        double[] limits=model.result();
        double speed=Math.min(6,limits[0]);
        if(speed<3||Math.min(limits[1],limits[2])<4)return "Limits too low for comparison";
        Route.Pose a=pose.update();
        double h=Math.toRadians(a.heading),c=Math.cos(h),s=Math.sin(h);
        Plan plan=new Plan(a.x,a.y,a.heading,speed,Math.min(12,limits[1]),Math.min(12,limits[2]),"",0)
            .curve(a.x+4*c,a.y+4*s,a.x+8*c,a.y+8*s,a.heading,"",0);
        double[] power={0};
        Follower follower=new Follower(plan,pose,(f,l,w)->{
            power[0]=f;
            if(held(key)&&opModeIsActive())drive.set(f,l,w);else drive.set(0,0,0);
        },e->{},.25,limits[3]);
        int i=trials.candidate();
        if(key==5){
            follower.translationPIDF(custom.p,custom.i,custom.d,custom.f);
            follower.headingPIDF(custom.hp,custom.hi,custom.hd,custom.hf);
        }
        else follower.gains(trials.p(model.baseP,i),0,trials.d(model.baseD,i));
        Trace.begin(key==5?"AutoTune Custom":"AutoTune "+(char)('A'+i));
        long start=System.nanoTime(),last=start;
        double sum=0,duration=0,peak=0;
        try{
            while(opModeIsActive()&&held(key)){
                sleep(10);
                long now=System.nanoTime();
                double dt=(now-last)*1e-9;last=now;
                if(dt>.12||now-start>5000000000L||!held(key)||!opModeIsActive())return "Cancelled or timed out";
                Follower.State state=follower.tick(dt);
                if(state==Follower.State.FAULT)return "Follower fault "+follower.fault;
                Route.Pose b=follower.actual,t=follower.target;
                double x=b.x-a.x,y=b.y-a.y,u=x*c+y*s;
                if(u<-.6||u>10||Math.abs(y*c-x*s)>1.5||Math.abs(Math.IEEEremainder(b.heading-a.heading,360))>7)
                    return "Trial drift. Check pose";
                Trace.add(u,(t.x-a.x)*c+(t.y-a.y)*s,power[0]);
                double error=Math.hypot(t.x-b.x,t.y-b.y);
                sum+=error*error*dt;duration+=dt;peak=Math.max(peak,u-8);
                if(state==Follower.State.DONE){
                    if(!held(key)||!opModeIsActive())return "Cancelled";
                    drive.set(0,0,0);sleep(500);
                    if(!opModeIsActive())return "Cancelled";
                    Route.Pose end=pose.update();
                    double miss=Math.hypot(end.x-a.x-8*c,end.y-a.y-8*s);
                    if(miss>1.5)return "Final error too high";
                    double score=Math.sqrt(sum/duration)+peak+miss+.1*duration;
                    if(key==5)return String.format(java.util.Locale.US,"Custom score %.3f",score);
                    trials.accept(score);
                    return "Trial saved";
                }
            }
            return "Cancelled";
        }finally{drive.set(0,0,0);}
    }
    private String extra(int axis) throws InterruptedException {
        boolean turn=axis==2; Trace.begin(turn?"Turn":"Breakaway");
        if(turn?model.turns>=3:model.ramps>=3)return "Test complete";
        Route.Pose a=pose.update();
        double h=Math.toRadians(a.heading),last=0,mid=0,tm=0,angle=0,power=0;
        long start=System.nanoTime();
        try{
            while(opModeIsActive()&&held(axis)){
                Route.Pose p=pose.update();
                double t=(System.nanoTime()-start)*1e-9;
                double dx=p.x-a.x,dy=p.y-a.y;
                angle=Math.IEEEremainder(p.heading-a.heading,360);
                if(t-last>.12||Math.hypot(dx,dy)>2||!held(axis)||!opModeIsActive())return "Test interrupted or drift";
                last=t;Trace.add(turn?angle:dx*Math.cos(h)+dy*Math.sin(h),0,turn?.18:power);
                if(turn){
                    if(angle< -3||angle>100)return "Turn outside limits";
                    if(t>=.3&&tm==0){tm=t;mid=angle;}
                    if(t>=.65)break;
                    drive.set(0,0,.18);
                }else{
                    double forward=dx*Math.cos(h)+dy*Math.sin(h);
                    if(Math.abs(angle)>5||forward<-.15||Math.abs(dy*Math.cos(h)-dx*Math.sin(h))>.35)return "Ramp drift";
                    if(forward>=.2&&power>0)return model.friction(power);
                    if(t>=2)return "No motion below 20%";
                    power=.02+.01*Math.floor(t/.11);
                    drive.set(power,0,0);
                }
                sleep(10);
            }
        }finally{drive.set(0,0,0);}
        if(!turn||last<.65||!opModeIsActive())return "Cancelled";
        sleep(600);
        if(!opModeIsActive())return "Cancelled";
        return model.yaw((angle-mid)/(last-tm),Math.IEEEremainder(pose.update().heading-a.heading-angle,360));
    }
    @Override public void runOpMode() throws InterruptedException {
        Trace.begin("Idle");
        if(!RobotConfig.CHECKED){
            TunePage.report="Locked. Verify RobotConfig, motor directions and pose before enabling.";
            telemetry.addLine(TunePage.report);telemetry.update();waitForStart();return;
        }
        DcMotor[] m=RobotConfig.motors(hardwareMap);
        drive=Ftc.mecanum(m[0],m[1],m[2],m[3]);
        try{
            GoBildaPinpointDriver p=RobotConfig.board(hardwareMap);
            pose=new Ftc.Pinpoint(p);
            while(opModeInInit()){
                p.update();show("Keep still. Pinpoint "+p.getDeviceStatus());sleep(60);
            }
            GainReview.open();
            boolean armed=false;
            String status="Release controls to arm";
            while(opModeIsActive()){
                if(!gamepad1.right_bumper&&!gamepad1.a&&!gamepad1.x&&!gamepad1.y&&!gamepad1.dpad_up&&!gamepad1.dpad_down&&!gamepad1.dpad_right&&!gamepad1.dpad_left&&!gamepad1.left_bumper&&!gamepad1.b)armed=true;
                if(armed&&gamepad1.left_bumper&&!gamepad1.right_bumper&&(gamepad1.a||gamepad1.b)){
                    armed=false;
                    if(GainReview.pending!=null){
                        if(!gamepad1.b){custom=GainReview.pending;status="Custom gains accepted";}
                        else status="Proposal rejected";
                        GainReview.pending=null;
                    }
                }
                if(armed&&gamepad1.left_bumper&&!gamepad1.right_bumper&&!gamepad1.a&&!gamepad1.b&&!gamepad1.x&&!gamepad1.y&&!gamepad1.dpad_left&&!gamepad1.dpad_right&&(gamepad1.dpad_up!=gamepad1.dpad_down)){
                    int axis=gamepad1.dpad_up?0:1;
                    model.retryAxis(axis);GainReview.open();custom=null;Trace.begin("Idle");armed=false;
                    status=(axis==0?"Forward":"Left")+" trials cleared; other axis retained";
                }
                if(armed&&gamepad1.y&&!gamepad1.right_bumper){model=new TuneModel();GainReview.open();custom=null;Trace.begin("Idle");armed=false;status="Reset";}
                if(armed&&(held(4)||held(5))){armed=false;status=compare(held(5)?5:4);saveDriveStatus(status);}
                if(armed&&(held(2)||held(3))){armed=false;status=extra(held(2)?2:3);saveDriveStatus(status);}
                if(armed&&(held(0)||held(1))){
                    int axis=held(0)?0:1;
                    armed=false;
                    status=model.count[axis]==3?"Axis complete":measure(axis);saveDriveStatus(status);
                }
                show(status);sleep(25);
            }
        }finally{
            drive.set(0,0,0);
            GainReview.close();TunePage.report=model.report("Stopped");if(model.count[0]+model.count[1]>0)TunePage.save("Drive diagnostics",TunePage.report);if(TunePage.report.contains("REF_VOLTS"))TunePage.save("Drive",TunePage.report);
        }
    }
    private String measure(int axis) throws InterruptedException {
        Trace.begin(axis==0?"Forward":"Strafe");
        Route.Pose origin=pose.update();
        double h=Math.toRadians(origin.heading+axis*90),c=Math.cos(h),s=Math.sin(h);
        double[] x=new double[3],t=new double[3];
        int j=0;
        long start=System.nanoTime();
        double last=0,voltage=0;int readings=0;
        com.qualcomm.robotcore.hardware.VoltageSensor battery=hardwareMap.voltageSensor.iterator().next();
        try{
            while(opModeIsActive()){
                if(!held(axis))return "Released. Run discarded";
                Route.Pose p=pose.update();
                double now=(System.nanoTime()-start)*1e-9;
                double dx=p.x-origin.x,dy=p.y-origin.y,d=dx*c+dy*s;
                if(now-last>.15||d<-.75||Math.hypot(dx,dy)>24||Math.abs(dy*c-dx*s)>2||
                   Math.abs(Math.IEEEremainder(p.heading-origin.heading,360))>8)
                    return "Motion or timing outside limits. Check configuration";
                last=now;Trace.add(d,0,.25);
                if(now>=.45+.25*j){
                    double z=battery.getVoltage();
                    if(!TuneModel.valid(z))return "Check voltage sensor";
                    voltage+=z;readings++;
                }
                if(now>=.45+.25*j){x[j]=d;t[j++]=now;if(j==3)break;}
                if(!held(axis)||!opModeIsActive())return "Cancelled";
                drive.set(axis==0?.25:0,axis==1?.25:0,0);
                sleep(10);
            }
        }finally{drive.set(0,0,0);}
        if(j!=3||!opModeIsActive())return "Cancelled";
        sleep(600);
        if(!opModeIsActive())return "Cancelled";
        Route.Pose stop=pose.update();
        String result=model.add(axis,x[0],x[1],x[2],t[0],t[1],t[2],(stop.x-origin.x)*c+(stop.y-origin.y)*s);
        if(result.equals("Accepted"))model.battery(axis,voltage/readings);
        return result;
    }
}

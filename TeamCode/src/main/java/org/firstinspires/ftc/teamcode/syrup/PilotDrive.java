package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import syrup.*;
import static java.lang.Math.*;
/** Short, driver-held comparisons from the current pose. */
@TeleOp(name="Syrup Pilot • Path tests",group="Syrup")
public final class PilotDrive extends LinearOpMode {
    private final double[] coefficients={0,.001,.002};
    private Trials trials=new Trials();
    private Route.Localizer pose;
    private Follower.Drive drive;
    private boolean hold(int mode){
        return gamepad1.right_bumper&&!gamepad1.left_bumper&&!gamepad1.y&&!gamepad1.b&&
          (mode==0?gamepad1.a&&!gamepad1.x&&!gamepad1.dpad_up:mode==1?gamepad1.x&&!gamepad1.a&&!gamepad1.dpad_up:gamepad1.dpad_up&&!gamepad1.a&&!gamepad1.x);
    }
    public void runOpMode() throws InterruptedException{
        if(!RobotConfig.CHECKED){telemetry.addLine("Locked. Verify RobotConfig first.");telemetry.update();waitForStart();return;}
        DcMotor[] m=RobotConfig.motors(hardwareMap);
        drive=Ftc.mecanum(m[0],m[1],m[2],m[3]);
        try{
            pose=new Ftc.Pinpoint(RobotConfig.board(hardwareMap));
            telemetry.addLine("Stay still. Clear all sides. Release to stop.");telemetry.update();waitForStart();
            boolean armed=false;String status="Release all controls";
            while(opModeIsActive()){
                if(!gamepad1.right_bumper&&!gamepad1.a&&!gamepad1.x&&!gamepad1.y&&!gamepad1.b&&!gamepad1.dpad_up)armed=true;
                if(armed&&gamepad1.y&&!gamepad1.right_bumper){trials=new Trials();status="Reset";armed=false;}
                for(int i=0;i<3&&armed;i++)if(hold(i)){armed=false;status=runTrial(i);}
                TunePage.report="RB+A straight / RB+X left / RB+Up curve. Y resets.\n"+status+"\nCurve"+trials.report()+
                    (trials.best()<0?"":"\nSuggested centripetal "+coefficients[trials.best()]);
                telemetry.addLine(TunePage.report);telemetry.update();sleep(30);
            }
        }finally{drive.set(0,0,0);RunLog.end();}
    }
    private String runTrial(int mode)throws InterruptedException{
        boolean curve=mode==2;
        if(curve&&trials.n==6)return "Six curve trials complete";
        Route.Pose a=pose.update();
        double h=toRadians(a.heading),c=cos(h),s=sin(h);
        double x=mode==1?0:12,y=mode==0?0:12;
        double cx=curve?12:x/2,cy=curve?0:y/2;
        double ex=a.x+c*x-s*y,ey=a.y+s*x+c*y;
        Plan plan=new Plan(a.x,a.y,a.heading,min(6,MotionLimits.SPEED),min(12,MotionLimits.ACCEL),min(12,MotionLimits.BRAKE),"",0)
            .curve(a.x+c*cx-s*cy,a.y+s*cx+c*cy,ex,ey,a.heading,"",0);
        Follower f=new Follower(plan,pose,(u,v,w)->{
            if(opModeIsActive()&&hold(mode))drive.set(u,v,w);else drive.set(0,0,0);
        },name->{},.25,MotionLimits.DRIVE_SCALE);
        if(MotionLimits.USE_PID)f.gains(MotionLimits.KP,MotionLimits.KI,MotionLimits.KD);
        PilotGains.apply(f);
        if(curve){f.adaptive(true);f.centripetal(coefficients[trials.candidate()]);}
        long begin=System.nanoTime(),last=begin;double sum=0,time=0;
        RunLog.begin(f.predictedSeconds());
        try{
            while(opModeIsActive()&&hold(mode)){
                sleep(10);long now=System.nanoTime();double dt=(now-last)*1e-9;last=now;
                if(dt>.12||now-begin>6000000000L||!hold(mode)||!opModeIsActive())return "Cancelled or timed out";
                Follower.State state=f.tick(dt);RunLog.record(f);
                if(state==Follower.State.FAULT)return f.fault;
                double e=hypot(f.actual.x-f.target.x,f.actual.y-f.target.y);
                if(e>3||abs(IEEEremainder(f.actual.heading-a.heading,360))>10||hypot(f.actual.x-a.x,f.actual.y-a.y)>20)return "Excessive drift";
                time+=dt;sum+=dt*e*e;
                if(state==Follower.State.DONE){
                    drive.set(0,0,0);sleep(400);
                    if(!opModeIsActive())return "Stopped";
                    Route.Pose end=pose.update();double miss=hypot(end.x-ex,end.y-ey);
                    if(miss>1.5)return "Unstable endpoint";
                    if(curve)trials.accept(sqrt(sum/time)+miss+.1*time);
                    String result=String.format(java.util.Locale.US,"Endpoint %.2f in, RMS %.2f in, %.2f s",miss,sqrt(sum/time),time);
                    TunePage.save(curve?"Curve":mode==0?"Straight":"Strafe",result+(curve?trials.report()+(trials.best()<0?"":"\nCentripetal "+coefficients[trials.best()]):""));
                    return result;
                }
            }
            return "Released";
        }finally{drive.set(0,0,0);RunLog.end();}
    }
}

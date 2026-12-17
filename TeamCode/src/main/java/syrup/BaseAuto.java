package syrup;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;


/** Extend in TeamCode and annotate the concrete class with @Autonomous. */
public abstract class BaseAuto extends LinearOpMode {
    protected final Commands commands=new Commands();
    protected abstract Follower.Drive configureDrive();
    protected abstract void configureSensors();
    protected void sensorTelemetry(){}
    protected abstract Route.Localizer startLocalizer(Route.Pose start);
    protected abstract double measuredFullSpeedInchesPerSecond();
    protected abstract void onMarker(String name);
    protected abstract void stopSubsystems();
    protected void configureFollower(Follower follower){}
    protected void periodic() {}
    protected void onSample(Follower c) {}
    protected Plan plan(){return AutoPlans.auto1();}
    protected double powerLimit(){return .3;}

    @Override public final void runOpMode() throws InterruptedException {
        Plan p=plan();
        Follower.Drive drive=configureDrive();
        try{
            drive.set(0,0,0);
            configureSensors();
            while(opModeInInit()){
                sensorTelemetry();
                telemetry.addData("Start","%.1f %.1f %.1f",p.start.x,p.start.y,p.start.heading);
                telemetry.update();
                idle();
            }
            if(!opModeIsActive())return;
            Route.Localizer localizer=startLocalizer(p.start);
            Follower c=new Follower(p,localizer,drive,this::onMarker,powerLimit(),measuredFullSpeedInchesPerSecond());
            configureFollower(c);
            RunLog.begin(c.predictedSeconds(),c.diagnostics);
            long last=System.nanoTime();
            while(opModeIsActive()&&c.state()==Follower.State.RUNNING){
                long now=System.nanoTime();
                double dt=(now-last)*1e-9;
                if(dt<.005){idle();continue;}
                last=now;
                c.tick(dt);
                RunLog.record(c);
                commands.tick();
                onSample(c);
                if(c.state()==Follower.State.RUNNING)periodic();
                telemetry.addData("Syrup",c.state()+" "+c.fault);
                telemetry.addData("Waypoint",c.waypoint());
                if(c.actual!=null)telemetry.addData("Pose","%.1f %.1f %.1f",c.actual.x,c.actual.y,c.actual.heading);
                telemetry.update();
                idle();
            }
        }finally{
            try{drive.set(0,0,0);}finally{RunLog.end();try{commands.cancel();}finally{stopSubsystems();}}
        }
    }
}

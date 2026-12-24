package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import syrup.*;

@Disabled
@Autonomous(name="Syrup • First 12 inches",group="Syrup")
public class FirstAuto extends SyrupAuto {
    private DcMotor[] wheels;
    private long began,lastReport;
    private boolean completed;
    private String lastReportText="Not started";
    private static final double TICKS_PER_INCH=0; // Optional calibrated signed drive encoders
    @Override protected void configureFollower(Follower f){
        com.qualcomm.robotcore.hardware.VoltageSensor battery=hardwareMap.voltageSensor.iterator().next();
        f.diagnostics(new Follower.Diagnostics(){
            public double volts(){return battery.getVoltage();}
            public double forwardInches(){
                if(TICKS_PER_INCH<=0)return Double.NaN;
                double sum=0;for(DcMotor motor:wheels)sum+=motor.getCurrentPosition();
                return sum/(4*TICKS_PER_INCH);
            }
        });
        f.headingGain(.013);f.strafeGainScale(1);
        f.endpoint(.75,3,.1);
        f.adaptive(false); // Experimental. Compare against baseline before enabling.
        if(MotionLimits.USE_PID)f.gains(MotionLimits.KP,MotionLimits.KI,MotionLimits.KD);
        if(MotionLimits.USE_VOLTAGE)f.voltage(hardwareMap.voltageSensor.iterator().next(),MotionLimits.REF_VOLTS);
        PilotGains.apply(f);
        began=System.nanoTime();lastReport=0;completed=false;
        lastReportText="First auto: 12-inch supervised practice path. Stop immediately if movement is unexpected.";
        TunePage.report=lastReportText;
    }
    @Override protected Plan plan(){
        // Replace the return expression with AutoPlans.auto1() after reviewing your export.
        return new Plan(0,0,0,Math.min(6,MotionLimits.SPEED),Math.min(12,MotionLimits.ACCEL),Math.min(12,MotionLimits.BRAKE),"",0)
                .curve(6,0,12,0,0,"",0);
    }
    @Override protected Follower.Drive configureDrive(){
        DcMotor[] m=RobotConfig.motors(hardwareMap);wheels=m;
        return Ftc.mecanum(m[0],m[1],m[2],m[3]);
    }
    @Override protected GoBildaPinpointDriver configurePinpoint(){return RobotConfig.board(hardwareMap);}
    @Override protected double measuredFullSpeedInchesPerSecond(){return MotionLimits.DRIVE_SCALE;}
    @Override protected double powerLimit(){return .25;}
    @Override protected void onMarker(String name){throw new IllegalArgumentException("Unmapped event "+name);}
    @Override protected void onSample(Follower f){
        long now=System.nanoTime();
        double elapsed=(now-began)*1e-9;
        Route.Pose p=f.actual;
        String warning="";
        if(f.state()==Follower.State.RUNNING&&(elapsed>6||(p!=null&&(p.x < -1||p.x>14||Math.abs(p.y)>2||Math.abs(Math.IEEEremainder(p.heading,360))>8)))){
            warning="Practice cutoff (time or pose outside safe test limits). ";
            f.stop();RunLog.record(f);
        }
        if(now-lastReport>=100_000_000L||f.state()!=Follower.State.RUNNING){
            completed=f.state()==Follower.State.DONE;
            lastReportText=warning+String.format(java.util.Locale.US,"First auto: %s | %.2f s",f.state(),elapsed)
                +(p==null?"":String.format(java.util.Locale.US,"\nPose X %.2f in, Y %.2f in, heading %.2f deg\n12-inch target error %.2f in",p.x,p.y,p.heading,Math.hypot(p.x-12,p.y)))
                +(f.fault.isEmpty()?"":"\n"+f.fault);
            TunePage.report=lastReportText;lastReport=now;
        }
    }
    @Override protected void stopSubsystems(){
        if(began!=0){
            if(!completed&&!lastReportText.contains("FAULT")&&!lastReportText.contains("STOPPED"))
                lastReportText="Stopped before completion.\n"+lastReportText;
            TunePage.report=lastReportText;
            TunePage.save("First auto",lastReportText);
        }
    }
}

package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import syrup.*;

@Disabled
@Autonomous(name="Syrup • First 12 inches",group="Syrup")
public class FirstAuto extends SyrupAuto {
    private DcMotor[] wheels;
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
    }
    @Override protected Plan plan(){
        // Replace the return expression with AutoPlans.auto1() after reviewing your export.
        return new Plan(0,0,0,MotionLimits.SPEED,MotionLimits.ACCEL,MotionLimits.BRAKE,"",0)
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
    @Override protected void stopSubsystems(){/* Stop every mechanism you add here. */}
}

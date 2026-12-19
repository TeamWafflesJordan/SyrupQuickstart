package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import syrup.*;

/** Select a non-Pinpoint source here. Calibrate signs, scale and mounting before enabling. */
@Disabled @Autonomous(name="Syrup • Sensor example",group="Syrup")
public class SensorAuto extends BaseAuto {
    enum Source { OTOS, DRIVE_IMU, TWO_IMU, THREE }
    static final Source SOURCE=Source.DRIVE_IMU;
    static final boolean VERIFIED=false;
    static final double TICKS_PER_INCH=0, LATERAL_SCALE=1, LEFT_Y=0, RIGHT_Y=0, SIDE_X=0;
    private DcMotor[] m;
    private DcMotor left,right,side;
    private IMU imu;
    private SparkFunOTOS otos;
    protected Follower.Drive configureDrive(){
        if(!VERIFIED)throw new IllegalStateException("Check tracking geometry first");
        m=RobotConfig.motors(hardwareMap);return Ftc.mecanum(m[0],m[1],m[2],m[3]);
    }
    protected void configureSensors(){
        if(SOURCE==Source.OTOS){
            otos=hardwareMap.get(SparkFunOTOS.class,"otos");
            // Set your sensor's mounting offset and calibrated scalars here.
            otos.calibrateImu();return;
        }
        if(!(TICKS_PER_INCH>0))throw new IllegalStateException("Measure ticks per inch");
        if(SOURCE!=Source.THREE){
            imu=hardwareMap.get(IMU.class,"imu");
            if(!imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
              RevHubOrientationOnRobot.LogoFacingDirection.UP,RevHubOrientationOnRobot.UsbFacingDirection.FORWARD))))
                throw new IllegalStateException("IMU setup failed");
        }
        if(SOURCE==Source.DRIVE_IMU)return;
        left=hardwareMap.get(DcMotor.class,"parallel");
        side=hardwareMap.get(DcMotor.class,"perpendicular");
        if(SOURCE==Source.THREE)right=hardwareMap.get(DcMotor.class,"parallelRight");
    }
    protected Route.Localizer startLocalizer(Route.Pose start){
        if(SOURCE==Source.OTOS)return Ftc.otos(otos,start);
        if(SOURCE==Source.DRIVE_IMU)return Ftc.driveEncoders(m[0],m[1],m[2],m[3],imu,TICKS_PER_INCH,LATERAL_SCALE,start);
        DeadWheels.Reader reader=()->new DeadWheels.Reading(left.getCurrentPosition()/TICKS_PER_INCH,
            side.getCurrentPosition()/TICKS_PER_INCH,SOURCE==Source.THREE?right.getCurrentPosition()/TICKS_PER_INCH:
            imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        return SOURCE==Source.THREE?DeadWheels.three(reader,start,LEFT_Y,RIGHT_Y,SIDE_X):DeadWheels.two(reader,start,LEFT_Y,SIDE_X);
    }
    protected Plan plan(){return new Plan(0,0,0,6,8,8,"",0).curve(6,0,12,0,0,"",0);}
    protected double measuredFullSpeedInchesPerSecond(){return MotionLimits.DRIVE_SCALE;}
    protected double powerLimit(){return .20;}
    protected void onMarker(String name){throw new IllegalArgumentException(name);}
    protected void stopSubsystems(){}
}

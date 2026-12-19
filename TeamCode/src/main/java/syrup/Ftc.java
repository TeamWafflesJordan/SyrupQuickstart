package syrup;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.navigation.*;

public final class Ftc {
    private Ftc(){}
    /** OTOS local +Y forward, +X right. Calibrate and configure mounting before seeding. */
    public static Route.Localizer otos(com.qualcomm.hardware.sparkfun.SparkFunOTOS sensor,Route.Pose start){
        sensor.setLinearUnit(DistanceUnit.INCH);sensor.setAngularUnit(AngleUnit.DEGREES);
        sensor.setPosition(new com.qualcomm.hardware.sparkfun.SparkFunOTOS.Pose2D(-start.y,start.x,start.heading));
        return ()->{
            com.qualcomm.hardware.sparkfun.SparkFunOTOS.Pose2D p=sensor.getPosition();
            return new Route.Pose(p.y,-p.x,p.h);
        };
    }
    /** Signed motor encoders, X roller pattern and an initialized IMU. */
    public static Route.Localizer driveEncoders(DcMotor fl,DcMotor fr,DcMotor bl,DcMotor br,
            com.qualcomm.robotcore.hardware.IMU imu,double ticksPerInch,double lateralScale,Route.Pose start){
        if(!(ticksPerInch>0&&lateralScale>0&&Double.isFinite(ticksPerInch+lateralScale)))throw new IllegalArgumentException();
        return Localization.mecanum(()->new double[]{fl.getCurrentPosition()/ticksPerInch,fr.getCurrentPosition()/ticksPerInch,
            bl.getCurrentPosition()/ticksPerInch,br.getCurrentPosition()/ticksPerInch,
            imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES)},start,lateralScale);
    }
    /** Requires calibrated camera extrinsics and a field tag map. Caller supplies frame conversion. */
    public interface FieldTransform { Route.Pose convert(Pose3D pose); }
    public static boolean aprilTag(Localization.Tags tags,org.firstinspires.ftc.vision.apriltag.AprilTagDetection detection,FieldTransform transform){
        if(detection==null||detection.robotPose==null)return false;
        return tags.correct(transform.convert(detection.robotPose),detection.frameAcquisitionNanoTime,System.nanoTime());
    }
    /** Caller configures pod type, offsets, directions and stationary calibration. */
    public static final class Pinpoint implements Route.Localizer {
        private final GoBildaPinpointDriver board;
        public Pinpoint(GoBildaPinpointDriver board){this.board=board;}
        private void check(){
            board.update();
            if(board.getDeviceStatus()!=GoBildaPinpointDriver.DeviceStatus.READY)
                throw new IllegalStateException("Pinpoint "+board.getDeviceStatus());
        }
        public void seed(Route.Pose p){
            check();
            board.setPosition(new Pose2D(DistanceUnit.INCH,p.x,p.y,AngleUnit.DEGREES,p.heading));
        }
        public Route.Pose update(){
            check();
            Pose2D p=board.getPosition();
            return new Route.Pose(p.getX(DistanceUnit.INCH),p.getY(DistanceUnit.INCH),p.getHeading(AngleUnit.DEGREES));
        }
    }
    /** Positive motor power must drive each wheel forward. Standard X roller layout. */
    public static Follower.Drive mecanum(DcMotor fl,DcMotor fr,DcMotor bl,DcMotor br){
        return (f,l,w)->{
            fl.setPower(f-l-w);fr.setPower(f+l+w);
            bl.setPower(f+l-w);br.setPower(f-l+w);
        };
    }
}

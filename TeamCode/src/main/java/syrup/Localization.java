package syrup;

import static java.lang.Math.*;

/** Localizer composition in inches and CCW degrees. All inputs must share one field frame. */
public final class Localization {
    private Localization(){}
    public interface Wheels { double[] read(); }
    /** Signed cumulative wheel inches in FL, FR, BL, BR order followed by IMU yaw degrees. */
    public static Route.Localizer mecanum(Wheels source,Route.Pose start,double lateralScale){
        if(!(lateralScale>0&&lateralScale<=3))throw new IllegalArgumentException("Lateral scale");
        return DeadWheels.two(()->{
            double[] w=source.read();
            if(w==null||w.length!=5)throw new IllegalStateException("Expected four wheels and IMU");
            return new DeadWheels.Reading((w[0]+w[1]+w[2]+w[3])/4,
                (-w[0]+w[1]+w[2]-w[3])*lateralScale/4,w[4]);
        },start,0,0);
    }
    /** Provide robot field poses computed from a known tag map and calibrated camera transform. */
    public static final class Tags implements Route.Localizer {
        private final Route.Localizer odometry;
        private Route.Pose prior,corrected;
        private long lastFrame=Long.MIN_VALUE;
        public Tags(Route.Localizer odometry){this.odometry=odometry;}
        public Route.Pose update(){
            Route.Pose p=odometry.update();
            if(prior==null)corrected=p;
            else{
                double h=toRadians(corrected.heading-prior.heading),dx=p.x-prior.x,dy=p.y-prior.y;
                corrected=new Route.Pose(corrected.x+dx*cos(h)-dy*sin(h),corrected.y+dx*sin(h)+dy*cos(h),
                    IEEEremainder(corrected.heading+IEEEremainder(p.heading-prior.heading,360),360));
            }
            prior=p;return corrected;
        }
        /** Call on the OpMode thread after update. Reject stale, duplicate and inconsistent fixes. */
        public boolean correct(Route.Pose robot,long captureNs,long nowNs){
            if(corrected==null||robot==null||captureNs<=lastFrame||captureNs>nowNs||nowNs-captureNs>100000000L)return false;
            double dx=robot.x-corrected.x,dy=robot.y-corrected.y,dh=IEEEremainder(robot.heading-corrected.heading,360);
            if(hypot(dx,dy)>4||abs(dh)>8)return false;
            corrected=new Route.Pose(corrected.x+.2*dx,corrected.y+.2*dy,corrected.heading+.2*dh);
            lastFrame=captureNs;return true;
        }
    }
    /** One deliberate hand test from a known pose. */
    public static String check(double expected,double observed,double tolerance){
        if(!Double.isFinite(expected+observed+tolerance)||tolerance<0||abs(expected)<=tolerance)throw new IllegalArgumentException();
        if(abs(observed)<abs(expected)*.05)return "No motion: check wiring and axis mapping";
        if(expected*observed<0)return "Sign reversed: check direction and axis";
        return abs(expected-observed)>tolerance?"Check scale, orientation and slip":"Within tolerance";
    }
}

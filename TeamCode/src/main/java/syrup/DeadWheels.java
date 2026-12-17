package syrup;

import static java.lang.Math.*;

/** Input distances are signed cumulative inches, measured in a single loop.
 * Forward wheels read positive forward. Transverse wheel reads positive left.
 * Coordinates of wheel centers are relative to the robot reference point.
 */
public final class DeadWheels implements Route.Localizer {
    public interface Reader { Reading sample(); }
    public static final class Reading {
        public final double forward, leftward, other;
        /** other = IMU yaw in degrees CCW for two pods, right pod inches for three. */
        public Reading(double forward,double leftward,double other){
            if(!Double.isFinite(forward)||!Double.isFinite(leftward)||!Double.isFinite(other))
                throw new IllegalArgumentException("Invalid sensor reading");
            this.forward=forward;this.leftward=leftward;this.other=other;
        }
    }
    private final Reader source;
    private final double forwardY, transverseX, spacing;
    private Route.Pose pose;
    private Reading prev;

    private DeadWheels(Reader reader,Route.Pose start,double y,double x,double width){
        if(reader==null||start==null||!Double.isFinite(y+x+width))
            throw new IllegalArgumentException();
        source=reader;forwardY=y;transverseX=x;spacing=width;
        reset(start);
    }
    public static DeadWheels two(Reader reader,Route.Pose start,double forwardY,double transverseX){
        return new DeadWheels(reader,start,forwardY,transverseX,0);
    }
    public static DeadWheels three(Reader reader,Route.Pose start,double leftY,double rightY,double transverseX){
        if(!(leftY>rightY))throw new IllegalArgumentException("Expected leftY > rightY");
        return new DeadWheels(reader,start,leftY,transverseX,leftY-rightY);
    }
    public void reset(Route.Pose start){
        if(start==null)throw new IllegalArgumentException();
        Reading r=source.sample();
        if(r==null)throw new IllegalStateException("Missing baseline");
        prev=r;pose=start;
    }
    public Route.Pose update(){
        Reading r=source.sample();
        double df=r.forward-prev.forward,dl=r.leftward-prev.leftward,other=r.other-prev.other;
        double turn=spacing==0?toRadians(((other%360+540)%360)-180):(other-df)/spacing;
        double forward=df+forwardY*turn,left=dl-transverseX*turn;
        double half=turn/2,scale=abs(half)<1e-8?1:sin(half)/half;
        double mid=toRadians(pose.heading)+half;
        pose=new Route.Pose(pose.x+scale*(forward*cos(mid)-left*sin(mid)),
                            pose.y+scale*(forward*sin(mid)+left*cos(mid)),
                            pose.heading+toDegrees(turn));
        prev=r;
        return pose;
    }
}

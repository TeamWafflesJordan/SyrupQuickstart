package syrup;

import java.util.ArrayList;
import java.util.List;

/** Field inches, counterclockwise degrees from +X. */
public final class Route {
    public static final class Pose {
        public final double x, y, heading;
        public Pose(double x, double y, double heading) {
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading))
                throw new IllegalArgumentException("Invalid pose");
            this.x=x; this.y=y; this.heading=heading;
        }
    }

    /** Return one fresh field pose per control loop. */
    public interface Localizer { Pose update(); }

    private final List<Pose> samples = new ArrayList<>();
    private final List<Double> distances = new ArrayList<>();
    public Route(double x, double y, double heading) {
        samples.add(new Pose(x,y,heading));
        distances.add(0.0);
    }
    int count(){return samples.size();}
    double distance(int i){return distances.get(i);}
    Pose sample(int i){return samples.get(i);}
    public double length() { return distances.get(distances.size()-1); }

    private static Pose interpolate(Pose a, Pose b, double t) {
        double dh = ((b.heading-a.heading)%360+540)%360-180;
        return new Pose(a.x+t*(b.x-a.x), a.y+t*(b.y-a.y), a.heading+t*dh);
    }

    public enum Heading { LINEAR, CONSTANT, TANGENT, CUSTOM }
    public Route curve(double cx, double cy, double x, double y, double heading) {
        return curve(cx,cy,x,y,heading,Heading.LINEAR,0);
    }
    public Route curve(double cx,double cy,double x,double y,double heading,Heading mode,double mid) {
        return segment(cx,cy,cx,cy,x,y,heading,mode,mid,false);
    }
    Route segment(double cx,double cy,double ex,double ey,double x,double y,double heading,Heading mode,double mid,boolean cubic){
        Pose start=samples.get(samples.size()-1), end=new Pose(x,y,heading);
        Pose control=new Pose(cx,cy,0);
        if (start.x==x && start.y==y) throw new IllegalArgumentException("Duplicate anchors");
        Pose halfway=new Pose(0,0,mid);
        Pose prev=start;
        for (int i=1; i<=200; i++) {
            double t=i/200.0, u=1-t;
            double yaw=interpolate(start,end,t).heading;
            if(mode==Heading.CONSTANT)yaw=start.heading;
            if(mode==Heading.CUSTOM)yaw=t<.5?interpolate(start,halfway,2*t).heading:interpolate(halfway,end,2*t-1).heading;
            if(mode==Heading.TANGENT){
                double a=u*(cx-start.x)+t*(x-cx),b=u*(cy-start.y)+t*(y-cy);
                if(cubic){
                    a=u*u*(cx-start.x)+2*u*t*(ex-cx)+t*t*(x-ex);
                    b=u*u*(cy-start.y)+2*u*t*(ey-cy)+t*t*(y-ey);
                }
                if(a==0&&b==0){a=x-start.x;b=y-start.y;}
                yaw=Math.toDegrees(Math.atan2(b,a));
            }
            Pose p=cubic?new Pose(u*u*u*start.x+3*t*u*u*cx+3*t*t*u*ex+t*t*t*x,
                    u*u*u*start.y+3*t*u*u*cy+3*t*t*u*ey+t*t*t*y,yaw):new Pose(u*u*start.x+2*t*u*control.x+t*t*x,
                            u*u*start.y+2*t*u*control.y+t*t*y,
                            yaw);
            distances.add(length()+Math.hypot(p.x-prev.x,p.y-prev.y));
            samples.add(p);
            prev=p;
        }
        return this;
    }

    public Pose at(double inches) {
        if (!Double.isFinite(inches)) throw new IllegalArgumentException("Invalid distance");
        int lo=0, hi=samples.size()-1;
        if (inches<=0) return samples.get(0);
        if (inches>=length()) return samples.get(hi);
        while (hi-lo>1) {
            int mid=(lo+hi)/2;
            if (distances.get(mid)<inches) lo=mid;
            else hi=mid;
        }
        return interpolate(samples.get(lo),samples.get(hi),
            (inches-distances.get(lo))/(distances.get(hi)-distances.get(lo)));
    }
}

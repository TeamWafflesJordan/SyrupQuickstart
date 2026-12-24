package syrup;
import static java.lang.Math.*;
/** Two hand-pivot trials about a fixed physical center. Distances in millimeters. */
public final class OffsetFit {
    public static final double MAX_PAIR_DIFF_MM=6.0;
    public static double[] estimate(Route.Pose a,Route.Pose b,double configuredX,double configuredY){
        double t=toRadians(b.heading-a.heading),s=sin(t),k=1-cos(t),det=s*s+k*k;
        if(det<3.7)throw new IllegalArgumentException("Aim for half a turn");
        double h=toRadians(a.heading),x=25.4*(b.x-a.x),y=25.4*(b.y-a.y);
        double forward=x*cos(h)+y*sin(h),left=y*cos(h)-x*sin(h);
        double px=configuredX+(-s*forward-k*left)/det;
        double py=configuredY+(-k*forward+s*left)/det;
        if(!(abs(px)<=400&&abs(py)<=400))throw new IllegalArgumentException("Check pod setup");
        return new double[]{px,py};
    }
    public static double[] combine(double[] a,double[] b){
        if(hypot(a[0]-b[0],a[1]-b[1])>MAX_PAIR_DIFF_MM)throw new IllegalArgumentException("Pivot estimates differ by over 6 mm. Reset and retry");
        return new double[]{(a[0]+b[0])/2,(a[1]+b[1])/2};
    }
}

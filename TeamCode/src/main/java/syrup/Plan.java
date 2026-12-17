package syrup;
import java.util.ArrayList;
import java.util.List;
import static java.lang.Math.*;

/** One autonomous sequence. Each leg ends at a mandatory stop. */
public final class Plan {
    static final class Leg {
        final Route path;
        final String event;
        final double wait;
        int waypoint;
        Leg(Route p,String e,double w){
            if(!Double.isFinite(w)||w<0||e==null) throw new IllegalArgumentException();
            path=p; event=e; wait=w;
        }
    }
    final List<Leg> legs=new ArrayList<>();
    final double speed,accel,brake;
    public final Route.Pose start;
    private Route.Pose end;
    private int number=1;
    private boolean blend;
    private double tx,ty;
    private boolean sealed;
    void seal(){sealed=true;}
    public Plan(double x,double y,double h,double speed,double accel,double brake,String event,double wait){
        if(!Double.isFinite(speed+accel+brake)||min(speed,min(accel,brake))<=0) throw new IllegalArgumentException();
        this.speed=speed;this.accel=accel;this.brake=brake;
        start=end=new Route.Pose(x,y,h);
        legs.add(new Leg(new Route(x,y,h),event,wait));
        legs.get(0).waypoint=1;
    }
    public Plan curve(double cx,double cy,double x,double y,double h,String event,double wait){
        return curve(cx,cy,x,y,h,event,wait,false);
    }
    public Plan curve(double cx,double cy,double x,double y,double h,String event,double wait,boolean through){
        return curve(cx,cy,x,y,h,event,wait,through,Route.Heading.LINEAR,0);
    }
    public Plan curve(double cx,double cy,double x,double y,double h,String event,double wait,boolean through,Route.Heading mode,double mid){
        return segment(cx,cy,cx,cy,x,y,h,event,wait,through,mode,mid,false);
    }
    public Plan cubic(double cx,double cy,double ex,double ey,double x,double y,double h,String event,double wait,boolean through,Route.Heading mode,double mid){
        return segment(cx,cy,ex,ey,x,y,h,event,wait,through,mode,mid,true);
    }
    private Plan segment(double cx,double cy,double ex,double ey,double x,double y,double h,String event,double wait,boolean through,Route.Heading mode,double mid,boolean cubic){
        if(sealed)throw new IllegalStateException("Plan already in use");
        double ux=cx-end.x,uy=cy-end.y;
        boolean join=blend && hypot(tx,ty)>.001 && hypot(ux,uy)>.001
            && tx*ux+ty*uy >= cos(toRadians(2))*hypot(tx,ty)*hypot(ux,uy);
        Route path=join?legs.get(legs.size()-1).path:new Route(end.x,end.y,end.heading);
        Leg next=new Leg(path,event,wait);
        path.segment(cx,cy,ex,ey,x,y,h,mode,mid,cubic);
        if(join)legs.remove(legs.size()-1);
        next.waypoint=++number;
        legs.add(next);
        tx=x-ex;ty=y-ey;
        blend=through && event.isEmpty() && wait==0;
        end=path.at(path.length());
        return this;
    }
    double lateral=36;
    public Plan lateral(double inchesPerSecondSquared){
        if(sealed||!Double.isFinite(inchesPerSecondSquared)||inchesPerSecondSquared<=0)
            throw new IllegalArgumentException("Invalid lateral limit or sealed plan");
        lateral=inchesPerSecondSquared;
        return this;
    }
}

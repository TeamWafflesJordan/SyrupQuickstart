package syrup;
import static java.lang.Math.*;

/** Hold-to-run TeleOp helper. The caller must cancel on STOP and before returning to manual drive. */
public final class Assist {
    public interface Planner { Plan from(Route.Pose measured); }
    public interface Configure { void apply(Follower f); }
    private final Route.Localizer localizer;
    private final Follower.Drive drive;
    private final double speed;
    private Follower current;
    private boolean armed=true,replanned;
    public String status="Idle";
    public Assist(Route.Localizer sensor,Follower.Drive drive,double speed){
        this.localizer=sensor;this.drive=drive;this.speed=speed;
    }
    public void cancel(){
        if(current!=null)current.stop();
        current=null;armed=false;drive.set(0,0,0);
    }
    private Follower make(Planner planner,Configure config,Route.Pose p){
        Plan path=planner.from(p);
        if(path==null||hypot(path.start.x-p.x,path.start.y-p.y)>.1||abs(IEEEremainder(path.start.heading-p.heading,360))>1)
            throw new IllegalArgumentException("Planner must start at measured pose");
        for(Plan.Leg leg:path.legs)if(!leg.event.isEmpty())throw new IllegalArgumentException("Drive-only assist");
        Follower f=new Follower(path,localizer,drive,e->{},.25,speed);
        f.adaptive(true);config.apply(f);return f;
    }
    /** Explicitly enable one replan. The planner must check clearance, returning null if blocked. */
    public boolean tick(boolean held,double dt,Planner planner,Configure configure,boolean replan){
        if(!held){if(current!=null)cancel();armed=true;status="Idle";return false;}
        try{
            if(current==null){
                if(!armed)return false;
                armed=false;replanned=false;current=make(planner,configure,localizer.update());status="Following";
            }
            Follower.State state=current.tick(dt);
            if(state!=Follower.State.RUNNING){
                status=state==Follower.State.FAULT?current.fault:state.name();cancel();return false;
            }
            Route.Pose p=current.actual,t=current.target;
            if(replan&&!replanned&&t!=null&&hypot(p.x-t.x,p.y-t.y)>4.5){
                current.stop();replanned=true;current=make(planner,configure,p);status="Replanned";
            }
            return true;
        }catch(RuntimeException ex){status=ex.toString();cancel();return false;}
    }
}

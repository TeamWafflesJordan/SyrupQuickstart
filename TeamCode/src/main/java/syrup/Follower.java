package syrup;
import static java.lang.Math.*;

/** Call tick from a single OpMode loop. All callbacks must be nonblocking. */
public final class Follower {
    public interface Drive { void set(double forward,double left,double ccw); }
    public interface Diagnostics { double volts(); double forwardInches(); }
    Diagnostics diagnostics;
    public void diagnostics(Diagnostics input){diagnostics=input;}
    public interface Events { void fire(String name); }
    public enum State { RUNNING,DONE,STOPPED,FAULT }
    private double kp=.065,ki,kd,reference;
    private com.qualcomm.robotcore.hardware.VoltageSensor sensorV;
    private final Axis xControl=new Axis(),yControl=new Axis();
    private final class Axis {
        double prev,integral,rate; boolean ready;
        void reset(){integral=rate=0;ready=false;}
        double update(double error,double dt){
            if(ready)rate+=dt/(.06+dt)*((error-prev)/dt-rate);
            ready=true;prev=error;
            integral=abs(error)<2?max(-1,min(1,integral+dt*error)):0;
            return kp*error+ki*integral+max(-.05,min(.05,kd*rate));
        }
    }
    public void gains(double p,double i,double d){
        if(!(p>0&&p<=.2&&i>=0&&i<=.05&&d>=0&&d<=.02))throw new IllegalArgumentException("PID range");
        kp=p;ki=i;kd=d;
    }
    public void voltage(com.qualcomm.robotcore.hardware.VoltageSensor input,double ref){
        if(input==null||!(ref>=9&&ref<=15))throw new IllegalArgumentException("Voltage reference");
        sensorV=input;reference=ref;
    }
    private double translationF=1,headingI,headingD,headingF,turnSum,turnRate,oldHeading,curveGain=.001;
    private boolean headingReady;
    public double forwardCommand,leftCommand,turnCommand;
    public void translationPIDF(double p,double i,double d,double f){
        if(!(f>=0&&f<=1.5))throw new IllegalArgumentException("Translation feedforward");
        gains(p,i,d);translationF=f;
    }
    public void headingPIDF(double p,double i,double d,double f){
        if(!(i>=0&&i<=.005&&d>=0&&d<=.01&&f>=0&&f<=.01))throw new IllegalArgumentException("Heading gains");
        headingGain(p);headingI=i;headingD=d;headingF=f;headingReady=false;
    }
    public void centripetal(double value){
        if(!(value>=0&&value<=.004))throw new IllegalArgumentException("Curve gain");
        curveGain=value;
    }
    private double yaw(double error,double rate,double dt){
        if(!headingReady){turnSum=turnRate=0;headingReady=true;}
        else turnRate+=dt/(.06+dt)*(wrap(error-oldHeading)/dt-turnRate);
        oldHeading=error;
        turnSum=abs(error)<15?max(-10,min(10,turnSum+error*dt)):0;
        return headingP*error+headingI*turnSum+max(-.06,min(.06,headingD*turnRate))+max(-.1,min(.1,headingF*rate));
    }
    private void output(double f,double l,double w){
        forwardCommand=f;leftCommand=l;turnCommand=w;drive.set(f,l,w);
    }
    private boolean adaptive;
    private double quiet,runTime,completedDistance;
    private Route.Pose anchor;
    private final java.util.List<Runnable> markers=new java.util.ArrayList<>();
    private boolean ticking;
    /** One-shot planned distance or active time, or actual field position. */
    public Follower marker(String event,double threshold,boolean seconds){
        if(ticking||event==null||event.isEmpty()||!(threshold>=0&&Double.isFinite(threshold)))throw new IllegalArgumentException();
        markers.add(()->{if((seconds?runTime:completedDistance+profile.at(time))>=threshold)fireOnce(event);});
        return this;
    }
    public Follower near(String event,double x,double y,double radius){
        if(ticking||event==null||event.isEmpty()||!(radius>0&&Double.isFinite(x+y+radius)))throw new IllegalArgumentException();
        markers.add(()->{if(hypot(actual.x-x,actual.y-y)<=radius)fireOnce(event);});
        return this;
    }
    private int markerIndex;
    private void dispatch(){
        for(markerIndex=0;markerIndex<markers.size();markerIndex++){
            Runnable r=markers.get(markerIndex);
            if(r!=null)r.run();
            if(paused||state!=State.RUNNING)return;
        }
    }
    private void fireOnce(String name){markers.set(markerIndex,null);events.fire(name);}
    private void watchMotion(double dt){
        boolean commanded=hypot(forwardCommand,leftCommand)>=.10||abs(turnCommand)>=.10;
        if(!commanded||anchor==null||hypot(actual.x-anchor.x,actual.y-anchor.y)>=.18||abs(wrap(actual.heading-anchor.heading))>=1.5){
            anchor=actual;quiet=0;
        }else if((quiet+=dt)>=.85)throw new IllegalStateException("Stall or frozen localization");
    }
    private double headingP=.013,sideFactor=1,positionTolerance=.75,headingTolerance=3,settle=.1;
    private boolean paused;
    public void headingGain(double p){
        if(!(p>=.003&&p<=.025))throw new IllegalArgumentException();
        headingP=p;
    }
    public void strafeGainScale(double factor){
        if(!(factor>=.5&&factor<=1.5))throw new IllegalArgumentException();
        sideFactor=factor;
    }
    public void endpoint(double inches,double degrees,double seconds){
        if(!(inches>=.1&&inches<=1.5&&degrees>=.5&&degrees<=6&&seconds>=.1&&seconds<=1))throw new IllegalArgumentException();
        positionTolerance=inches;headingTolerance=degrees;settle=seconds;
    }
    public void pause(){
        if(state==State.RUNNING){paused=true;headingReady=false;output(0,0,0);}
    }
    public boolean resume(){
        if(state!=State.RUNNING||!paused)return false;
        try{
            Route.Pose pose=sensor.update();
            Route.Pose ref=plan.legs.get(index).path.at(profile.at(time));
            if(hypot(pose.x-ref.x,pose.y-ref.y)>3||abs(wrap(pose.heading-ref.heading))>12)return false;
            paused=false;previous=null;stable=0;xControl.reset();yControl.reset();return true;
        }catch(RuntimeException e){fault=e.toString();finish(State.FAULT);return false;}
    }
    public boolean paused(){return paused;}
    private double vx,vy;
    private Route.Pose previous;
    public void adaptive(boolean enabled){adaptive=enabled;previous=null;}
    public double predictedSeconds(){
        double total=0;
        for(int i=0;i<profiles.length;i++)total+=profiles[i].duration+plan.legs.get(i).wait+.1;
        return total;
    }
    private final Drive drive;
    private final Route.Localizer sensor;
    private final Events events;
    private final Plan plan;
    private State state=State.RUNNING;
    private int index;
    private double time,stable,hold=-1,elapsed;
    private Motion profile;
    private final Motion[] profiles;
    public Route.Pose actual,target;
    public String fault="";
    private final double maxPower,fullSpeed;
    public Follower(Plan plan,Route.Localizer sensor,Drive drive,Events events,double maxPower,double fullSpeed){
        if(!(maxPower>0&&maxPower<=1&&fullSpeed>0&&Double.isFinite(fullSpeed)))throw new IllegalArgumentException();
        plan.seal();this.plan=plan;this.sensor=sensor;this.drive=drive;this.events=events;
        this.maxPower=maxPower;this.fullSpeed=fullSpeed;
        profiles=new Motion[plan.legs.size()];
        for(int i=0;i<profiles.length;i++)profiles[i]=new Motion(plan.legs.get(i).path,plan);
        profile=profiles[0];
    }
    public State state(){return state;}
    public int waypoint(){return plan.legs.get(min(index,plan.legs.size()-1)).waypoint;}
    private State finish(State s){state=s;headingReady=false;output(0,0,0);return s;}
    public void stop(){if(state==State.RUNNING)finish(State.STOPPED);}
    private static double wrap(double x){return ((x%360+540)%360)-180;}
    public State tick(double dt){
        if(state!=State.RUNNING)return state;
        try{
            if(!(dt>0&&dt<=.25))throw new IllegalStateException("Loop timing");
            ticking=true;
            actual=sensor.update();
            if(paused){headingReady=false;output(0,0,0);return state;}
            watchMotion(dt);
            runTime+=dt;
            Plan.Leg leg=plan.legs.get(index);
            elapsed+=dt;
            if(elapsed>max(profile.duration,leg.path.length()/(maxPower*fullSpeed))*3+4+leg.wait)
                throw new IllegalStateException("Waypoint timeout");
            if(hold>=0){
                dispatch();
                if(paused||state!=State.RUNNING)return state;
                headingReady=false;output(0,0,0);
                hold+=dt;
                if(hold>=leg.wait){
                    completedDistance+=leg.path.length();
                    if(++index==plan.legs.size())return finish(State.DONE);
                    profile=profiles[index];
                    previous=null;xControl.reset();yControl.reset();stable=time=elapsed=0;hold=-1;
                }
                return state;
            }
            Route.Pose ref=leg.path.at(profile.at(time));
            if(hypot(ref.x-actual.x,ref.y-actual.y)>12)throw new IllegalStateException("Tracking error");
            double gap=hypot(ref.x-actual.x,ref.y-actual.y);
            double pace=adaptive?max(0,min(1,(4-gap)/2)):1;
            if(gap<4)time=min(profile.duration,time+dt*pace);
            target=leg.path.at(profile.at(time));
            dispatch();
            if(paused||state!=State.RUNNING)return state;
            Route.Pose next=leg.path.at(profile.at(time+.03));
            double dx=target.x-actual.x,dy=target.y-actual.y,dh=wrap(target.heading-actual.heading);
            if(time>=profile.duration&&hypot(dx,dy)<positionTolerance&&abs(dh)<headingTolerance){
                previous=null;headingReady=false;output(0,0,0);stable+=dt;
                if(stable>=settle){
                    hold=0;
                    if(!leg.event.isEmpty())events.fire(leg.event);
                }
                return state;
            }
            stable=0;
            double ex=xControl.update(dx,dt),ey=yControl.update(dy,dt);
            double x=ex+translationF*pace*(next.x-target.x)/(.03*fullSpeed);
            double y=ey+translationF*pace*(next.y-target.y)/(.03*fullSpeed);
            if(adaptive&&previous!=null&&dt<.1){
                double alpha=dt/(.07+dt);
                vx+=alpha*((actual.x-previous.x)/dt-vx);
                vy+=alpha*((actual.y-previous.y)/dt-vy);
                double dist=profile.at(time),remaining=leg.path.length()-dist;
                Route.Pose ahead=leg.path.at(dist+1),behind=leg.path.at(dist-1);
                double ux=ahead.x-behind.x,uy=ahead.y-behind.y,len=hypot(ux,uy);
                if(len>.05){
                    ux/=len;uy/=len;
                    double v=max(0,vx*ux+vy*uy);
                    double available=max(0,remaining+dx*ux+dy*uy);
                    double excess=v-sqrt(2*plan.brake*available);
                    if(excess>0){
                        double reduce=min(max(0,x*ux+y*uy),excess/fullSpeed);
                        x-=reduce*ux;y-=reduce*uy;
                    }
                    if(dist>=1&&remaining>=1){
                        double curve=ux*(ahead.y-2*target.y+behind.y)-uy*(ahead.x-2*target.x+behind.x);
                        double normal=max(-.04,min(.04,curve*v*v*curveGain));
                        x-=uy*normal;y+=ux*normal;
                    }
                }
            }else{vx=vy=0;}
            previous=actual;
            double h=toRadians(actual.heading);
            double f=x*cos(h)+y*sin(h),l=-x*sin(h)+y*cos(h),w=yaw(dh,pace*wrap(next.heading-target.heading)/.03,dt);
            l+=(sideFactor-1)*.065*(-dx*sin(h)+dy*cos(h));
            if(sensorV!=null){
                double volts=sensorV.getVoltage();
                if(!(volts>=9&&volts<=15))throw new IllegalStateException("Voltage reading");
                double correction=max(.9,min(1.1,reference/volts));
                f*=correction;l*=correction;w*=correction;
            }
            double scale=max(1,(abs(f)+abs(l)+abs(w))/maxPower);
            output(f/scale,l/scale,w/scale);
            return state;
        }catch(RuntimeException e){fault=e.toString();return finish(State.FAULT);}
    }
}

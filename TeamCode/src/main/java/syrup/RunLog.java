package syrup;
import java.util.Arrays;
/** One bounded in-memory recording. Serialize snapshots outside the control lock. */
public final class RunLog {
    private static final String[] samples=new String[1500];
    private static int n;
    private static long start,last;
    private static String status="IDLE";
    private static double estimate;
    private static double lastWheel,groundTravel,wheelTravel;
    private static Route.Pose lastPose;
    private static Follower.Diagnostics diagnostics;
    public static synchronized void begin(double seconds){begin(seconds,null);}
    public static synchronized void begin(double seconds,Follower.Diagnostics input){
        diagnostics=input;lastPose=null;groundTravel=wheelTravel=0;
        start=System.nanoTime();last=start-50000000;n=0;status="RUNNING";estimate=seconds;
    }
    public static synchronized void record(Follower f){
        long now=System.nanoTime();
        status=f.state().name();
        if(n>=samples.length||(now-last<50000000&&f.state()==Follower.State.RUNNING))return;
        Route.Pose a=f.actual,b=f.target;
        if(a==null||b==null)return;
        last=now;
        double volts=0,slip=0;
        if(diagnostics!=null){
            double v=diagnostics.volts(),z=diagnostics.forwardInches();
            if(Double.isFinite(v)&&v>0&&v<20)volts=v;
            if(Double.isFinite(z)){
                if(lastPose!=null){
                    double h=Math.toRadians(lastPose.heading);
                    groundTravel+=Math.abs((a.x-lastPose.x)*Math.cos(h)+(a.y-lastPose.y)*Math.sin(h));
                    wheelTravel+=Math.abs(z-lastWheel);
                }
                lastWheel=z;lastPose=a;
                if(wheelTravel>4)slip=100*(wheelTravel-groundTravel)/wheelTravel;
            }
        }
        samples[n++]="["+(now-start)/1000000+","+a.x+","+a.y+","+a.heading+","+b.x+","+b.y+","+b.heading+","+volts+","+slip+","+wheelTravel+","+f.forwardCommand+","+f.leftCommand+","+f.turnCommand+","+f.waypoint()+"]";
    }
    public static synchronized void end(){diagnostics=null;if(status.equals("RUNNING"))status="STOPPED";}
    public static String json(){
        String[] data;String header;
        synchronized(RunLog.class){
            data=Arrays.copyOf(samples,n);
            header="{\"id\":\""+start+"\",\"state\":\""+status+"\",\"estimate\":"+estimate+",\"rows\":[";
        }
        StringBuilder out=new StringBuilder(header);
        for(int i=0;i<data.length;i++){if(i>0)out.append(',');out.append(data[i]);}
        return out.append("]}").toString();
    }
}

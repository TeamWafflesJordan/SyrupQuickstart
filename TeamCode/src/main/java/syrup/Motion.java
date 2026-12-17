package syrup;
import static java.lang.Math.*;
import java.util.Arrays;

/** Arc length velocity envelope with transverse acceleration bound. */
final class Motion {
    final double[] distance,velocity,time;
    final double duration;
    Motion(Route r, Plan p) {
        int n=r.count();
        distance=new double[n];velocity=new double[n];time=new double[n];
        for(int i=0;i<n;i++)distance[i]=r.distance(i);
        for(int i=1;i<n-1;i++){
            Route.Pose a=r.sample(i-1),b=r.sample(i),c=r.sample(i+1);
            double x=b.x-a.x,y=b.y-a.y,u=c.x-b.x,v=c.y-b.y;
            double ds=distance[i]-distance[i-1],next=distance[i+1]-distance[i];
            double den=ds*next*hypot(x+u,y+v);
            double k=den<1e-14?0:2*abs(x*v-y*u)/den;
            double limit=k>0?sqrt(p.lateral/k):p.speed;
            if(x*u+y*v<0)limit=0;
            velocity[i]=min(min(p.speed,limit),sqrt(velocity[i-1]*velocity[i-1]+2*p.accel*ds));
        }
        for(int i=n-2;i>=0;i--){
            double ds=distance[i+1]-distance[i];
            velocity[i]=min(velocity[i],sqrt(velocity[i+1]*velocity[i+1]+2*p.brake*ds));
        }
        for(int i=1;i<n;i++){
            double sum=velocity[i]+velocity[i-1],ds=distance[i]-distance[i-1];
            if(sum==0&&ds>1e-9)throw new IllegalArgumentException("Split reversal into separate stops");
            time[i]=time[i-1]+(sum==0?0:2*ds/sum);
        }
        duration=time[n-1];
    }
    double at(double t){
        if(t<=0)return 0;
        if(t>=duration)return distance[distance.length-1];
        int i=Arrays.binarySearch(time,t);
        if(i>=0)return distance[i];
        i=-i-2;
        double dt=t-time[i];
        return distance[i]+dt*(velocity[i]+.5*(velocity[i+1]-velocity[i])*dt/(time[i+1]-time[i]));
    }
}

package org.firstinspires.ftc.teamcode.syrup;
import java.util.Arrays;
import java.util.Locale;

/** Inputs are signed inches along the commanded axis and seconds. */
public final class TuneModel {
    private static final double MAX_SPREAD=.40;
    private final double[][][] runs=new double[2][3][3];
    final int[] count=new int[2];
    String add(int axis,double early,double middle,double end,double t1,double t2,double t3,double stopped){
        double v1=(middle-early)/(t2-t1), v=(end-middle)/(t3-t2);
        double braking=stopped-end;
        if(!(t1>0&&t2>t1&&t3>t2&&v>3&&v<55&&Math.abs(v1-v)<.22*v))
            return "No steady cruise. Check pods and clearance";
        if(!(braking>.04&&braking<10))return "Brake travel out of range";
        double ramp=2*(t3-end/v);
        if(!(ramp>.025&&ramp<t3))return "Unreliable ramp. Repeat run";
        if(count[axis]>=3)return "Axis complete";
        runs[axis][count[axis]++]=new double[]{v,v/ramp,v*v/(2*braking)};
        return "Accepted";
    }
    double[] result(){
        if(count[0]!=3||count[1]!=3)return null;
        double[] out={Double.MAX_VALUE,Double.MAX_VALUE,Double.MAX_VALUE};
        for(int axis=0;axis<2;axis++)for(int k=0;k<3;k++){
            double[] a={runs[axis][0][k],runs[axis][1][k],runs[axis][2][k]};
            Arrays.sort(a);
            if(a[2]-a[0]>MAX_SPREAD*a[1])return null;
            out[k]=Math.min(out[k],a[1]);
        }
        return new double[]{.8*out[0],Math.min(72,.7*out[1]),Math.min(72,.7*out[2]),out[0]/.25};
    }
    private final double[] volts=new double[6], turn=new double[3],coast=new double[3],threshold=new double[3];
    int turns,ramps;
    static boolean valid(double v){return v>=9&&v<=15;}
    void battery(int axis,double v){volts[axis*3+count[axis]-1]=v;}
    String yaw(double rate,double overshoot){
        if(!(rate>5&&rate<200&&overshoot>=-1&&overshoot<35))return "Invalid turn";
        turn[turns]=rate;coast[turns++]=Math.max(0,overshoot);return "Turn accepted";
    }
    String friction(double power){
        threshold[ramps++]=power;return "Ramp accepted";
    }
    private double median(double[] a){
        double[] b=a.clone();Arrays.sort(b);return b[1];
    }
    private boolean stable(double[] a){
        double[] b=a.clone();Arrays.sort(b);return b[2]-b[0]<=MAX_SPREAD*b[1];
    }
    double[] stats(int axis){
        double[] out=new double[3];
        for(int k=0;k<3;k++)out[k]=median(new double[]{runs[axis][0][k],runs[axis][1][k],runs[axis][2][k]});
        return out;
    }
    Trials trials=new Trials();
    void retryAxis(int axis){
        count[axis]=0;
        for(double[] run:runs[axis])Arrays.fill(run,0);
        Arrays.fill(volts,axis*3,axis*3+3,0);
        trials=new Trials();baseP=baseD=0;
    }
    String diagnosticReport(){
        StringBuilder text=new StringBuilder();
        String[] axisNames={"Forward","Left"},metrics={"Speed (in/s)","Accel (in/s²)","Brake (in/s²)"};
        for(int axis=0;axis<2;axis++){
            if(count[axis]==0)continue;
            text.append("\n").append(axisNames[axis]).append(" trial measurements:");
            for(int k=0;k<3;k++){
                text.append("\n").append(metrics[k]).append(": ");
                double[] values=new double[count[axis]];
                for(int i=0;i<count[axis];i++){
                    values[i]=runs[axis][i][k];
                    if(i>0)text.append(", ");
                    text.append(String.format(Locale.US,"%.2f",values[i]));
                }
                if(values.length==3){
                    Arrays.sort(values);double spread=(values[2]-values[0])/values[1];
                    text.append(String.format(Locale.US," | spread %.1f%% %s (limit %.0f%%)",100*spread,spread<=MAX_SPREAD?"PASS":"FAIL",100*MAX_SPREAD));
                }
            }
        }
        return text.toString();
    }
    double baseP,baseD;
    String report(String status){
        String text="Forward "+count[0]+"/3   Left "+count[1]+"/3   Turn "+turns+"/3   Ramp "+ramps+"/3\n"+status;
        if(turns==3)text+=stable(turn)?String.format(Locale.US,"\nCCW at 18%% %.1f deg/s  Coast %.1f deg",median(turn),median(coast)):"\nTurn inconsistent. Reset to retry";
        if(ramps==3)text+=stable(threshold)?String.format(Locale.US,"\nBreakaway proxy %.1f%% power",100*median(threshold)):"\nRamp inconsistent. Reset to retry";
        text+=diagnosticReport();
        double[] v=result();
        if(v==null)return text+(count[0]+count[1]==6?"\nHigh variation. Review FAIL rows. LB+Up retries forward; LB+Down retries left.":"");
        double[] f=stats(0),l=stats(1);
        double low=99,high=0,sum=0;
        for(double z:volts){if(!valid(z))return text+"\nMissing voltage. Reset and repeat";low=Math.min(z,low);high=Math.max(z,high);sum+=z;}
        if(high-low>.75)return text+"\nVoltage spread above 0.75 V. Reset and repeat";
        double kp=Math.min(.065,2.5/v[3]),kd=Math.min(.006,kp*.15*v[0]/.8/Math.min(f[1],l[1]));
        baseP=kp;baseD=kd;
        int winner=trials.best();
        if(winner>=0){kp=trials.p(kp,winner);kd=trials.d(kd,winner);}
        text+=trials.report();
        return text+String.format(Locale.US,
            "\n25%% power | in/s, in/s² accel, brake\nForward %.2f  %.2f  %.2f\nLeft %.2f  %.2f  %.2f\nStrafe ratio %.1f%%\nPeak trial cruise %.2f in/s\nEstimated full speed F/L %.1f / %.1f in/s\nReview limits and suggested PID\nSPEED %.3f   ACCEL %.3f   BRAKE %.3f\nDRIVE_SCALE %.3f\nREF_VOLTS %.3f\nKP %.6f   KI 0.0   KD %.6f",
            f[0],f[1],f[2],l[0],l[1],l[2],100*l[0]/f[0],
            Arrays.stream(runs).flatMap(Arrays::stream).mapToDouble(a->a[0]).max().getAsDouble(),
            f[0]*4,l[0]*4,v[0],v[1],v[2],v[3],sum/6,kp,kd);
    }
}

package org.firstinspires.ftc.teamcode.syrup;
import java.util.Locale;
final class Trials {
    int n;
    private final double[] scores=new double[6];
    int candidate(){return n<3?n:5-n;}
    double p(double base,int i){return base*(i==0?1:i==1?.8:1.1);}
    double d(double base,int i){return base*(i==0?1:i==1?1.25:.8);}
    int best(){
        if(n!=6)return -1;
        int best=-1;
        for(int i=0;i<3;i++){
            double a=scores[i],b=scores[5-i];
            if(Math.abs(a-b)>.4*Math.max(.1,(a+b)/2))continue;
            if(best<0||a+b<scores[best]+scores[5-best])best=i;
        }
        return best;
    }
    void accept(double score){
        if(n>=6||!Double.isFinite(score)||score<0)throw new IllegalArgumentException();
        scores[n++]=score;
    }
    String report(){
        String s="\nAutoTune "+n+"/6";
        for(int i=0;i<n;i++)s+=String.format(Locale.US,"  %c %.3f",'A'+(i<3?i:5-i),scores[i]);
        return s+(n<6?"   Next "+(char)('A'+candidate()):best()<0?"   No repeatable pair. Baseline retained":"   Selected "+(char)('A'+best()));
    }
}

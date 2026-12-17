package org.firstinspires.ftc.teamcode.syrup;

final class Trace {
    private static String name="Idle";
    private static long start,last;
    private static final String[] rows=new String[240];
    private static int size;
    static synchronized void begin(String label){
        name=label;start=System.nanoTime();last=start-30000000L;size=0;
    }
    static synchronized void add(double position,double target,double power){
        long now=System.nanoTime();
        if(now-last<25000000L||size>=rows.length||!Double.isFinite(position+target+power))return;
        last=now;
        rows[size++]="["+(now-start)/1000000+","+position+","+target+","+power+"]";
    }
    static synchronized String json(){
        StringBuilder b=new StringBuilder("{\"label\":\"").append(name).append("\",\"id\":\"").append(start).append("\",\"rows\":[");
        for(int i=0;i<size;i++){if(i>0)b.append(',');b.append(rows[i]);}
        return b.append("]}").toString();
    }
}

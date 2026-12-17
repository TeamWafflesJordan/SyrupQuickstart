package org.firstinspires.ftc.teamcode.syrup;
import java.util.Locale;
import fi.iki.elonen.NanoHTTPD;
/** A browser may propose bounded settings. Driver acceptance is separate. */
final class GainReview {
    static final class Set {
        final double p,i,d;
        Set(double p,double i,double d){
            if(!(p>=.005&&p<=.09&&i>=0&&i<=.01&&d>=0&&d<=.01))throw new IllegalArgumentException();
            this.p=p;this.i=i;this.d=d;
        }
        public String toString(){return String.format(Locale.US,"P %.6f I %.6f D %.6f",p,i,d);}
    }
    static volatile Set pending;
    static volatile String token="";
    static synchronized void open(){pending=null;token=java.util.UUID.randomUUID().toString();}
    static synchronized void close(){token="";pending=null;}
    static synchronized boolean propose(NanoHTTPD.IHTTPSession req){
        if(token.isEmpty()||req.getMethod()!=NanoHTTPD.Method.POST||!token.equals(req.getHeaders().get("x-syrup-review"))||pending!=null)return false;
        String host=req.getHeaders().get("host");
        if(host==null||!host.matches("192\\.168\\.43\\.1:8080")||!("http://"+host).equals(req.getHeaders().get("origin")))return false;
        try{
            java.util.Map<String,String> q=req.getParms();
            pending=new Set(Double.parseDouble(q.get("p")),Double.parseDouble(q.get("i")),Double.parseDouble(q.get("d")));
            return true;
        }catch(RuntimeException e){return false;}
    }
}

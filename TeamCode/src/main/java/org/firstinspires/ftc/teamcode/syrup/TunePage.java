package org.firstinspires.ftc.teamcode.syrup;
import android.content.Context;
import com.qualcomm.robotcore.util.WebHandlerManager;
import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import fi.iki.elonen.NanoHTTPD;

/** Only bounded gain proposals can be submitted. The network never commands the drivetrain. */
public final class TunePage {
    static volatile String report="Start Syrup Tune on the Driver Station.";
    private static volatile android.content.SharedPreferences store;
    static void save(String key,String value){
        if(store!=null)store.edit().putString(key,new java.util.Date()+"\n"+value).apply();
    }
    private static String saved(){
        StringBuilder out=new StringBuilder();
        for(String key:new String[]{"Offset diagnostics","Offsets","Drive diagnostics","Drive","Axes","Straight","Strafe","Curve","First auto"}){
            String value=store.getString(key,"");
            if(!value.isEmpty())out.append(key).append(" · ").append(value).append("\n\n");
        }
        return out.toString();
    }
    @WebHandlerRegistrar
    public static void register(Context ctx,WebHandlerManager server){
        store=ctx.getSharedPreferences("SyrupPilot11",Context.MODE_PRIVATE);
        server.register("/syrup-guide",request->NanoHTTPD.newChunkedResponse(NanoHTTPD.Response.Status.OK,"text/html; charset=utf-8",ctx.getAssets().open("tuning-guide.html")));
        server.register("/pilot",request->NanoHTTPD.newChunkedResponse(NanoHTTPD.Response.Status.OK,"text/html; charset=utf-8",ctx.getAssets().open("pilot.html")));
        server.register("/syrup-results",request->NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK,"text/plain; charset=utf-8",saved()));
        server.register("/syrup",request->NanoHTTPD.newChunkedResponse(NanoHTTPD.Response.Status.OK,
            "text/html; charset=utf-8",ctx.getAssets().open("syrup-tune.html")));
        server.register("/syrup-review",request->{
            String response=request.getMethod()==NanoHTTPD.Method.GET?GainReview.token:
                (GainReview.propose(request)?"queued":"rejected");
            NanoHTTPD.Response r=NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK,"text/plain",response);
            r.addHeader("Cache-Control","no-store");return r;
        });
        server.register("/syrup-field",request->NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK,"application/json",syrup.RunLog.json()));
        server.register("/syrup-trace",request->NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK,"application/json",Trace.json()));
        server.register("/syrup-data",request->{
            NanoHTTPD.Response r=NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK,"text/plain; charset=utf-8",report);
            r.addHeader("Cache-Control","no-store");
            return r;
        });
    }
}

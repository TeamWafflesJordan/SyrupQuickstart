package org.firstinspires.ftc.teamcode.syrup;
import android.content.Context;
import com.qualcomm.robotcore.util.WebHandlerManager;
import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import fi.iki.elonen.NanoHTTPD;

/** Only bounded gain proposals can be submitted. The network never commands the drivetrain. */
public final class TunePage {
    static volatile String report="Start Syrup Tune on the Driver Station.";
    @WebHandlerRegistrar
    public static void register(Context ctx,WebHandlerManager server){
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

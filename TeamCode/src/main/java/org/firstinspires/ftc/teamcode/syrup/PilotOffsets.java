package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.robotcore.eventloop.opmode.*;
import syrup.*;
import java.util.Locale;
@TeleOp(name="Syrup Pilot • Hand pivot",group="Syrup")
public final class PilotOffsets extends LinearOpMode {
    private static String trial(String side,double[] fit){
        return String.format(Locale.US,"%s: X %+.2f mm, Y %+.2f mm",side,fit[0],fit[1]);
    }
    private static String pair(double[] first,double[] second){
        double gap=Math.hypot(first[0]-second[0],first[1]-second[1]);
        return trial("CCW",first)+"\n"+trial("CW",second)+"\n"+
            trial("Average (review only)",new double[]{(first[0]+second[0])/2,(first[1]+second[1])/2})+"\n"+
            String.format(Locale.US,"Pair disagreement: %.2f mm (limit %.2f mm)",gap,OffsetFit.MAX_PAIR_DIFF_MM);
    }
    public void runOpMode() throws InterruptedException {
        Ftc.Pinpoint sensor=new Ftc.Pinpoint(RobotConfig.board(hardwareMap));
        telemetry.addLine("Keep still for calibration. Hand rotation only.");telemetry.update();
        waitForStart();
        Route.Pose origin=null;
        double[] first=null;
        boolean pressed=true,done=false;
        double rotation=0,previous=0;
        String message="Tap A to mark start. Rotate left 180 degrees by hand. Tap A to finish.";
        String diagnostics="";
        while(opModeIsActive()){
            Route.Pose p;
            try{p=sensor.update();}
            catch(IllegalStateException e){
                origin=null;first=null;pressed=true;done=false;rotation=0;diagnostics="";
                message="Tracking interrupted. Stop moving, then tap A to restart CCW. "+e.getMessage();
                TunePage.report=message+"\nNo settings applied.";
                telemetry.addLine(TunePage.report);telemetry.update();sleep(60);continue;
            }
            if(origin!=null){rotation+=Math.IEEEremainder(p.heading-previous,360);previous=p.heading;}
            if(gamepad1.y){
                origin=null;first=null;done=false;rotation=0;diagnostics="";
                message="Reset. Tap A to mark start. Turn left first.";
            }else if(gamepad1.a&&!pressed&&!done){
                if(origin==null){
                    origin=p;rotation=0;previous=p.heading;
                    message="Turn "+(first==null?"left (+180)":"right (-180)")+" degrees by hand, then tap A.";
                }else{
                    try{
                        if((first==null?rotation:-rotation)<150||(first==null?rotation:-rotation)>210)
                            throw new IllegalArgumentException(String.format(Locale.US,"Turn was %+.1f deg; expected %s180 deg. Tap A to mark a new start.",rotation,first==null?"+":"-"));
                        double[] fit=OffsetFit.estimate(origin,p,RobotConfig.X_OFFSET_MM,RobotConfig.Y_OFFSET_MM);
                        if(first==null){
                            first=fit;diagnostics=trial("CCW",first);
                            message="CCW accepted. Tap A to start the clockwise return.";
                        }else{
                            diagnostics=pair(first,fit);
                            try{
                                double[] accepted=OffsetFit.combine(first,fit);
                                message=String.format(Locale.US,"CONSISTENT - review X_OFFSET_MM %.2f, Y_OFFSET_MM %.2f against physical measurements.",accepted[0],accepted[1]);
                                TunePage.save("Offsets",message+"\n"+diagnostics);
                            }catch(IllegalArgumentException e){
                                message="REJECTED - "+e.getMessage()+". Average is diagnostic only; do not apply.";
                            }
                            TunePage.save("Offset diagnostics",message+"\n"+diagnostics);
                            done=true;
                        }
                    }catch(IllegalArgumentException e){message=e.getMessage();}
                    origin=null;
                }
            }
            pressed=gamepad1.a||gamepad1.y;
            TunePage.report=message+(diagnostics.isEmpty()?"":"\n"+diagnostics)+
                (origin==null?"":String.format(Locale.US,"\nCurrent turn: %+.1f deg",rotation))+
                "\nY resets. No settings applied.";
            telemetry.addLine(TunePage.report);telemetry.addData("Turn",rotation);telemetry.update();sleep(25);
        }
    }
}

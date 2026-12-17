package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.robotcore.eventloop.opmode.*;
import syrup.*;
import java.util.Locale;
@TeleOp(name="Syrup Pilot • Hand pivot",group="Syrup")
public final class PilotOffsets extends LinearOpMode {
    public void runOpMode() throws InterruptedException {
        Ftc.Pinpoint sensor=new Ftc.Pinpoint(RobotConfig.board(hardwareMap));
        telemetry.addLine("Keep still for calibration. Hand rotation only.");telemetry.update();
        waitForStart();
        Route.Pose origin=null;
        double[] first=null;
        boolean pressed=true,done=false;
        double rotation=0,previous=0;
        String message="A marks start. Rotate left 180 degrees by hand. A ends.";
        while(opModeIsActive()){
            Route.Pose p;
            try{p=sensor.update();}
            catch(IllegalStateException e){origin=null;first=null;pressed=true;telemetry.addLine(e.toString());telemetry.update();sleep(60);continue;}
            if(origin!=null){rotation+=Math.IEEEremainder(p.heading-previous,360);previous=p.heading;}
            if(gamepad1.y){origin=null;first=null;done=false;message="Reset. A marks start. Turn left first.";}
            else if(gamepad1.a&&!pressed&&!done){
                if(origin==null){origin=p;rotation=0;previous=p.heading;message="Turn "+(first==null?"left":"right")+" 180 degrees by hand, then tap A.";}
                else{
                    try{
                        if((first==null?rotation:-rotation)<150||(first==null?rotation:-rotation)>210)throw new IllegalArgumentException("Wrong angle or direction. Tap A to retry");
                        double[] fit=OffsetFit.estimate(origin,p,RobotConfig.X_OFFSET_MM,RobotConfig.Y_OFFSET_MM);
                        if(first==null){first=fit;message="Tap A to start the right-hand return.";}
                        else{
                            fit=OffsetFit.combine(first,fit);
                            message=String.format(Locale.US,"Review X_OFFSET_MM %.2f, Y_OFFSET_MM %.2f",fit[0],fit[1]);
                            TunePage.save("Offsets",message);done=true;
                        }
                    }catch(IllegalArgumentException e){message=e.getMessage();}
                    origin=null;
                }
            }
            pressed=gamepad1.a||gamepad1.y;
            TunePage.report=message+"\nY resets. No settings applied.";
            telemetry.addLine(TunePage.report);telemetry.addData("Turn",rotation);telemetry.update();sleep(25);
        }
    }
}

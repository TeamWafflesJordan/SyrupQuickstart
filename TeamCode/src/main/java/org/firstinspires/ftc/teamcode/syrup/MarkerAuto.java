package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.robotcore.eventloop.opmode.*;
import syrup.Follower;
/** FirstAuto's 12-inch line. Replace these telemetry hooks with your own subsystem calls. */
@Disabled @Autonomous(name="Syrup • Marker example",group="Syrup")
public class MarkerAuto extends FirstAuto {
    private boolean intake;
    @Override protected void configureFollower(Follower f){
        super.configureFollower(f);
        f.marker("Prime",.15,true).marker("Intake",3,false).near("StopIntake",10,0,1.5);
    }
    @Override protected void onMarker(String name){
        if("Prime".equals(name))telemetry.addLine("Prime");
        else if("Intake".equals(name))commands.run("intake",1,()->setIntake(true),()->setIntake(false));
        else if("StopIntake".equals(name))setIntake(false);
        else throw new IllegalArgumentException(name);
    }
    private void setIntake(boolean enabled){intake=enabled;}
    @Override protected void periodic(){telemetry.addData("Intake requested",intake);}
    @Override protected void stopSubsystems(){setIntake(false);}
}

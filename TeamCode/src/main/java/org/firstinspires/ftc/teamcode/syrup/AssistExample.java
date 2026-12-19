package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import syrup.*;

/** Start at the marked origin. Clear the entire 12-inch lane first. */
@Disabled @TeleOp(name="Syrup • Hold to assist",group="Syrup")
public class AssistExample extends LinearOpMode {
    public void runOpMode() throws InterruptedException {
        DcMotor[] m=RobotConfig.motors(hardwareMap);
        Follower.Drive drive=Ftc.mecanum(m[0],m[1],m[2],m[3]);
        Ftc.Pinpoint sensor=new Ftc.Pinpoint(RobotConfig.board(hardwareMap));
        Assist a=new Assist(sensor,(x,y,w)->{
            if(opModeIsActive()&&gamepad1.right_bumper&&gamepad1.a&&!gamepad1.b)drive.set(x,y,w);
            else drive.set(0,0,0);
        },MotionLimits.DRIVE_SCALE);
        try{
            waitForStart();if(!opModeIsActive())return;
            sensor.seed(new Route.Pose(0,0,0));
            long last=System.nanoTime();boolean ready=false;
            while(opModeIsActive()){
                long now=System.nanoTime();double dt=(now-last)*1e-9;
                if(dt<.005){idle();continue;}last=now;
                if(!gamepad1.a&&!gamepad1.right_bumper)ready=true;
                a.tick(ready&&gamepad1.right_bumper&&gamepad1.a&&!gamepad1.b,dt,p->{
                    if(p.x< -2||p.x>11||Math.abs(p.y)>5||Math.abs(p.heading)>15)return null;
                    return new Plan(p.x,p.y,p.heading,6,8,8,"",0).curve((12+p.x)/2,p.y/2,12,0,0,"",0);
                },PilotGains::apply,true);
                telemetry.addData("Hold RB + A",a.status);telemetry.update();idle();
            }
        }finally{a.cancel();}
    }
}

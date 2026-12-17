package org.firstinspires.ftc.teamcode.syrup;

import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import syrup.*;
import static java.lang.Math.*;

/** Supervised P comparisons. No motion until the driver holds a single test combination. */
@TeleOp(name="Syrup • Axis Tune",group="Syrup")
public final class AxisTune extends LinearOpMode {
    private final double[] head={.013,.010,.016},side={1,.8,1.2};
    private Trials turn=new Trials(),strafe=new Trials();
    private Route.Localizer pose;
    private Follower.Drive drive;
    private boolean held(boolean yaw){
        return gamepad1.right_bumper&&!gamepad1.left_bumper&&!gamepad1.b&&!gamepad1.y&&
            (yaw?gamepad1.a&&!gamepad1.x:gamepad1.x&&!gamepad1.a);
    }
    private String result(){
        return "Heading"+turn.report()+"\nLeft strafe"+strafe.report()+
            "\nHeading P = "+(turn.best()<0?"pending":head[turn.best()])+
            "\nStrafe scale = "+(strafe.best()<0?"pending":side[strafe.best()]);
    }
    public void runOpMode() throws InterruptedException {
        if(!RobotConfig.CHECKED){telemetry.addLine("Locked. Verify setup first.");telemetry.update();waitForStart();return;}
        DcMotor[] m=RobotConfig.motors(hardwareMap);
        drive=Ftc.mecanum(m[0],m[1],m[2],m[3]);
        try{
            pose=new Ftc.Pinpoint(RobotConfig.board(hardwareMap));
            Trace.begin("Idle");
            TunePage.report="Axis Tune. Stay still during calibration.";
            telemetry.addLine("Clear all sides. RB+A 25 deg CCW. RB+X 6 in left.");telemetry.update();
            waitForStart();
            boolean armed=false;String status="Release controls";
            while(opModeIsActive()){
                if(!gamepad1.right_bumper&&!gamepad1.a&&!gamepad1.b&&!gamepad1.x&&!gamepad1.y&&!gamepad1.left_bumper)armed=true;
                if(armed&&gamepad1.y&&!gamepad1.right_bumper){turn=new Trials();strafe=new Trials();armed=false;status="Reset";}
                if(armed&&(held(true)||held(false))){armed=false;status=test(held(true));}
                TunePage.report=status+"\n"+result();
                telemetry.addLine("Hold RB+A turn / RB+X left. Y resets.");telemetry.addLine(TunePage.report);telemetry.update();sleep(40);
            }
        }finally{drive.set(0,0,0);TunePage.report="Stopped\n"+result();if(turn.n==6||strafe.n==6)TunePage.save("Axes",result());}
    }
    private String test(boolean yaw)throws InterruptedException{
        Trials group=yaw?turn:strafe;
        if(group.n>=6)return "Complete";
        int index=group.candidate();
        Route.Pose start=pose.update();
        double c=cos(toRadians(start.heading)),s=sin(toRadians(start.heading));
        double last=0,stable=0,total=0,peak=0,goal=yaw?25:6;
        long begin=System.nanoTime();
        Trace.begin("AutoTune "+(yaw?"Heading ":"Strafe ")+(char)('A'+index));
        try{
            while(opModeIsActive()&&held(yaw)){
                sleep(10);
                Route.Pose p=pose.update();
                double t=(System.nanoTime()-begin)*1e-9,dt=t-last;
                last=t;
                double dx=p.x-start.x,dy=p.y-start.y,angle=IEEEremainder(p.heading-start.heading,360);
                double x=dx*c+dy*s,y=dy*c-dx*s,measured=yaw?angle:y;
                if(dt<=0||dt>.12||t>3.5||!held(yaw)||!opModeIsActive())return "Cancelled or timed out";
                if(yaw?(angle< -3||angle>38||hypot(x,y)>1.5):(y<-.5||y>8||abs(x)>1.5||abs(angle)>7))return "Drift. Check setup";
                double error=goal-measured,command=max(-.18,min(.18,error*(yaw?head[index]:.065*side[index])));
                if(abs(error)<(yaw?2:.5)){stable+=dt;command=0;}else stable=0;
                total+=error*error*dt;peak=max(peak,-error);
                Trace.add(measured,goal,command);
                if(!opModeIsActive()||!held(yaw))return "Cancelled";
                drive.set(0,yaw?0:command,yaw?command:0);
                if(stable>=.18){
                    drive.set(0,0,0);sleep(400);
                    if(!opModeIsActive())return "Cancelled";
                    Route.Pose end=pose.update();
                    double miss=yaw?abs(IEEEremainder(end.heading-start.heading-goal,360)):hypot(end.x-start.x+goal*s,end.y-start.y-goal*c);
                    if(miss>(yaw?4:1.5))return "Unstable finish";
                    group.accept(sqrt(total)+peak+miss+.2*t);return "Saved";
                }
            }
            return "Released";
        }finally{drive.set(0,0,0);}
    }
}

package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;

@TeleOp(name="Syrup • Wheel check",group="Syrup")
public final class WheelCheck extends LinearOpMode {
    public void runOpMode() throws InterruptedException {
        DcMotor[] m=new DcMotor[4];
        int[] start=new int[4],delta=new int[4],id={-1,-1,-1,-1};
        boolean[] reverse=new boolean[4];
        String[] label={"front left","front right","back left","back right"};
        for(int i=0;i<4;i++){
            m[i]=hardwareMap.get(DcMotor.class,RobotConfig.MOTORS[i]);
            m[i].setPower(0);
            for(int j=0;j<i;j++)if(m[i]==m[j])throw new IllegalArgumentException("Duplicate motor");
            m[i].setDirection(DcMotorSimple.Direction.FORWARD);
            m[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        telemetry.addLine("Secure on stands. Hand turn only. Requires drive encoders.");telemetry.update();
        waitForStart();
        int step=0;boolean reset=true,pressed=true;
        while(opModeIsActive()){
            if(reset){for(int i=0;i<4;i++)start[i]=m[i].getCurrentPosition();reset=false;}
            int best=-1,count=0;
            for(int i=0;i<4;i++){
                delta[i]=m[i].getCurrentPosition()-start[i];
                if(Math.abs(delta[i])>=20){best=i;count++;}
            }
            boolean ok=count==1;
            for(int i=0;i<step;i++)if(id[i]==best)ok=false;
            if(step<4){
                telemetry.addLine("Turn "+label[step]+" forward by hand. A confirms. B re-zero. Y restart.");
                telemetry.addLine(ok?RobotConfig.MOTORS[best]+" REVERSE="+(delta[best]<0):"Need one unused encoder with 20+ ticks");
                if(!pressed&&gamepad1.a&&ok&&!gamepad1.b&&!gamepad1.y){
                    id[step]=best;reverse[step++]=delta[best]<0;reset=true;
                }
            }else telemetry.addLine("Review suggestions. Y restart. No changes saved.");
            for(int i=0;i<step;i++)telemetry.addData(label[i],RobotConfig.MOTORS[id[i]]+" REVERSE="+reverse[i]);
            if(!pressed&&gamepad1.b)reset=true;
            if(!pressed&&gamepad1.y){step=0;reset=true;}
            pressed=gamepad1.a||gamepad1.b||gamepad1.y;
            telemetry.update();sleep(40);
        }
    }
}

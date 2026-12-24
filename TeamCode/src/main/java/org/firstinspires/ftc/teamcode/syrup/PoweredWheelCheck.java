package org.firstinspires.ftc.teamcode.syrup;

import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;
import java.util.Locale;

/** Stand-only, encoderless verification. The normal RobotConfig movement lock stays intact.
 * No network or autonomous commands can start this diagnostic pulse. */
@TeleOp(name="Syrup • Powered wheel check",group="Syrup")
public final class PoweredWheelCheck extends LinearOpMode {
    private static final double POWER=0.15;
    private static final long MAX_NS=500_000_000L;
    @Override public void runOpMode() throws InterruptedException {
        DcMotor[] motors=new DcMotor[4];
        String[] labels={"front left","front right","back left","back right"};
        try{
            // Map every motor and validate uniqueness before permitting a pulse.
            for(int i=0;i<4;i++){
                motors[i]=hardwareMap.get(DcMotor.class,RobotConfig.MOTORS[i]);
                motors[i].setPower(0);
                for(int j=0;j<i;j++)if(motors[j]==motors[i])throw new IllegalArgumentException("Duplicate drive motor");
                motors[i].setDirection(RobotConfig.REVERSE[i]?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            telemetry.addLine("STANDS ONLY: all four wheels off the ground. Stay clear of wheels.");
            telemetry.addLine("Start only when secured. D-pad selects; hold RB + A for one brief pulse.");
            telemetry.update();
            waitForStart();
            int selected=0;
            boolean armed=false,previousLeft=false,previousRight=false,pulsing=false;
            long start=0L;
            while(opModeIsActive()&&!isStopRequested()){
                boolean rb=gamepad1.right_bumper,a=gamepad1.a,left=gamepad1.dpad_left,right=gamepad1.dpad_right;
                boolean clear=!rb&&!a&&!left&&!right&&!gamepad1.b&&!gamepad1.x&&!gamepad1.y&&!gamepad1.left_bumper;
                boolean pulseRequest=rb&&a&&!left&&!right&&!gamepad1.b&&!gamepad1.x&&!gamepad1.y&&!gamepad1.left_bumper;
                long now=System.nanoTime();
                if(pulsing&&(!pulseRequest||now-start>=MAX_NS)){
                    pulsing=false;
                    armed=false;
                }
                if(!pulsing&&!rb&&!a){
                    if(right&&!previousRight&&!left)selected=(selected+1)%4;
                    if(left&&!previousLeft&&!right)selected=(selected+3)%4;
                }
                if(clear&&!pulsing)armed=true;
                if(pulseRequest&&armed&&!pulsing){armed=false;pulsing=true;start=now;}
                for(int i=0;i<4;i++)motors[i].setPower(pulsing&&i==selected?POWER:0);
                telemetry.addLine("STANDS ONLY. Keep hands clear; release RB or A to stop.");
                telemetry.addData("Selected",labels[selected]+" / "+RobotConfig.MOTORS[selected]);
                telemetry.addData("Configured reverse",RobotConfig.REVERSE[selected]);
                telemetry.addData("Pulse",pulsing?"ACTIVE (max 0.5 s)":armed?"READY":"RELEASE ALL CONTROLS");
                telemetry.addLine("D-pad left/right selects motor while stopped.");
                telemetry.addLine("Hold RB + A once; observe which wheel moves and whether it rolls forward.");
                telemetry.addLine("Record each result; no directions are changed automatically.");
                telemetry.update();
                previousLeft=left;previousRight=right;
                sleep(20);
            }
        }finally{
            for(DcMotor motor:motors)if(motor!=null)motor.setPower(0);
        }
    }
}

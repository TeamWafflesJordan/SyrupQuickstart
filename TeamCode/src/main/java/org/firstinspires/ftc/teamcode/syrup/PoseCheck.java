package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.*;
import syrup.*;

@TeleOp(name="Syrup • Pose check",group="Syrup")
public class PoseCheck extends LinearOpMode {
    public void runOpMode() throws InterruptedException {
        GoBildaPinpointDriver board=RobotConfig.board(hardwareMap);
        Ftc.Pinpoint tracker=new Ftc.Pinpoint(board);
        while(!isStopRequested()){
            board.update();
            telemetry.addData("Pinpoint",board.getDeviceStatus());
            if(board.getDeviceStatus()==GoBildaPinpointDriver.DeviceStatus.READY){
                Route.Pose p=tracker.update();
                telemetry.addData("Inches / degrees","X %.2f   Y %.2f   H %.1f",p.x,p.y,p.heading);
            }
            telemetry.addLine("No motors. Push forward for +X, left for +Y, turn CCW for +heading.");
            telemetry.addLine("If Pinpoint is not READY: keep still. Check configured name, Hub and actual I2C bus. Stop and power off before reseating cables.");
            telemetry.update();sleep(40);
        }
    }
}

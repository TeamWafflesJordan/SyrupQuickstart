package org.firstinspires.ftc.teamcode.syrup;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** Replace the example values with your Control Hub configuration. */
public final class RobotConfig {
    public static final boolean CHECKED=false;
    public static final String[] MOTORS={"frontLeft","frontRight","backLeft","backRight"};
    public static final boolean[] REVERSE={true,false,true,false};
    public static final String PINPOINT="pinpoint";
    public static final double X_OFFSET_MM=0, Y_OFFSET_MM=0;
    public static final boolean REVERSE_X=false, REVERSE_Y=false, FOUR_BAR=true;

    public static GoBildaPinpointDriver board(HardwareMap hw){
        GoBildaPinpointDriver p=hw.get(GoBildaPinpointDriver.class,PINPOINT);
        p.setOffsets(X_OFFSET_MM,Y_OFFSET_MM,DistanceUnit.MM);
        p.setEncoderResolution(FOUR_BAR?GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD:GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        p.setEncoderDirections(direction(REVERSE_X),direction(REVERSE_Y));
        p.resetPosAndIMU();
        return p;
    }
    private static GoBildaPinpointDriver.EncoderDirection direction(boolean reverse){
        return reverse?GoBildaPinpointDriver.EncoderDirection.REVERSED:GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }
    public static DcMotor[] motors(HardwareMap hw){
        if(!CHECKED)throw new IllegalStateException("Verify RobotConfig before enabling movement");
        DcMotor[] m=new DcMotor[4];
        for(int i=0;i<4;i++){
            m[i]=hw.get(DcMotor.class,MOTORS[i]);
            m[i].setPower(0);
            for(int j=0;j<i;j++)if(m[i]==m[j])throw new IllegalArgumentException("Duplicate motor");
            m[i].setDirection(REVERSE[i]?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);
            m[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        return m;
    }
}

package syrup;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

/** Pinpoint specialization. Use BaseAuto directly for other odometry. */
public abstract class SyrupAuto extends BaseAuto {
    private GoBildaPinpointDriver board;
    protected abstract GoBildaPinpointDriver configurePinpoint();
    @Override protected final void configureSensors(){board=configurePinpoint();}
    @Override protected final void sensorTelemetry(){
        board.update();
        telemetry.addData("Pinpoint",board.getDeviceStatus());
    }
    @Override protected final Route.Localizer startLocalizer(Route.Pose start){
        Ftc.Pinpoint localizer=new Ftc.Pinpoint(board);
        localizer.seed(start);
        return localizer;
    }
}

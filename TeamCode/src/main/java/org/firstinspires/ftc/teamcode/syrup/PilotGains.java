package org.firstinspires.ftc.teamcode.syrup;
import syrup.Follower;
/** Optional reviewed overrides for FirstAuto and Pilot path tests. */
public final class PilotGains {
    public static final boolean ENABLED=false;
    public static void apply(Follower f){
        if(!ENABLED)return;
        f.translationPIDF(.065,0,0,1);
        f.headingPIDF(.013,0,0,0);
        f.centripetal(.001);
    }
}

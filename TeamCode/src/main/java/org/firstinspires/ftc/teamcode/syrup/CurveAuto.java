package org.firstinspires.ftc.teamcode.syrup;
import com.qualcomm.robotcore.eventloop.opmode.*;
import syrup.*;

/** Verify FirstAuto first. Allow clearance for the full robot along both legs. */
@Disabled
@Autonomous(name="Syrup • S bend and return", group="Syrup")
public class CurveAuto extends FirstAuto {
    @Override protected Plan plan(){
        return new Plan(0,0,0,8,12,12,"",0)
            .cubic(8,0,8,12,16,12,0,"",.5,false,Route.Heading.CONSTANT,0)
            .cubic(8,12,8,0,0,0,0,"",0,false,Route.Heading.CONSTANT,0);
    }
}

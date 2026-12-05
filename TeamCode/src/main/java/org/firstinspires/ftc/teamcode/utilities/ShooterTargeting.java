package org.firstinspires.ftc.teamcode.utilities;

import com.seattlesolvers.solverslib.util.InterpLUT;

public class ShooterTargeting {
    public static final InterpLUT VELOCITY_LUT = new InterpLUT() {{
        add(38.4242, 650);
        add(42.8603, 690);
        add(48.0676, 690);
        add(51.2563, 720);
        add(63.4662, 755);
        // TODO fill in the rest of the table
        createLUT();
    }};

    private static final double MINIMUM_VELOCITY_THRESHOLD = 500;
        //TODO Must assign later after tuning shooter
    private static final double MAXIMUM_VELOCITY_THRESHOLD = 7000;
        //TODO Must assign later after tuning shooter


    public static double calculateVelocity(double distance){
        double velocity = VELOCITY_LUT.get(distance);

            return Math.min(MAXIMUM_VELOCITY_THRESHOLD, Math.max(MINIMUM_VELOCITY_THRESHOLD, velocity));

    }
}

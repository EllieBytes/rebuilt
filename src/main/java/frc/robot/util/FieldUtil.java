package frc.robot.util;

import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.math.geometry.Translation2d;

public class FieldUtil {
    private FieldUtil() {}

    public static final Translation2d
        hubPoseBlue = 
            new Translation2d(
                Inches.of(182.11),
                Inches.of(158.84)),
        hubPoseRed = 
            new Translation2d(
                Inches.of(469.11),
                Inches.of(158.84));
}

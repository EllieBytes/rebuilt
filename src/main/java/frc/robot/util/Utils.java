package frc.robot.util;

import edu.wpi.first.wpilibj.DriverStation;

public class Utils {
    private Utils() {}

    public static enum RobotState {
        None,          //< No valid state.
        Disabled,      //< Disabled.
        Autonomous,    //< Running in auto.
        Teleoperated,  //< Running in teleop.
        Test,          //< Running in test.
        EStopped,      //< EStop (This is also the state in AStop!)
    };

    /**
     * Gets the current state of the robot.
     * @return The robot's state.
     */
    public static RobotState getRobotState() {
        if (DriverStation.isDisabled()) return RobotState.Disabled;
        if (DriverStation.isAutonomousEnabled()) return RobotState.Autonomous;
        if (DriverStation.isTeleopEnabled()) return RobotState.Teleoperated;
        if (DriverStation.isTest()) return RobotState.Test;
        if (DriverStation.isEStopped()) return RobotState.EStopped;
        return RobotState.None;
    }
}

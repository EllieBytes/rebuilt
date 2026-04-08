package frc.robot;

import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.mechanisms.swerve.LegacySwerveModule.ClosedLoopOutputType;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;

import edu.wpi.first.units.measure.Current;

public class Constants {
    private Constants() {}

    public static CANBus
        kDriveCanBus = new CANBus("drive"),
        kRioCanBus = new CANBus("rio");

    public static class DriveConstants {
        public static final Slot0Configs 
            steerGains = new Slot0Configs()
                .withKP(100)
                .withKI(0)
                .withKD(0.5)
                .withKS(0.1)
                .withKV(2.05)
                .withKA(0)
                .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign),
            driveGains = new Slot0Configs()
                .withKP(0.1)
                .withKI(0)
                .withKD(0)
                .withKS(0)
                .withKV(0.124);
        
        public static final ClosedLoopOutputType
            driveClosedLoopOutput = ClosedLoopOutputType.Voltage,
            steerClosedLoopOutput = ClosedLoopOutputType.Voltage;
        
        public static final DriveMotorArrangement
            driveMotorType = DriveMotorArrangement.TalonFX_Integrated,
            steerMotorType = DriveMotorArrangement.TalonFX_Integrated;
        
        public static final SteerFeedbackType
            steerFeedback = SteerFeedbackType.FusedCANcoder;

        public static final Current
            driveSlipCurrent = Amps.of(80);

        public static final TalonFXConfiguration
            driveInitConfigs = new TalonFXConfiguration()
                .withCurrentLimits(new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(Amps.of(80))
                    .withStatorCurrentLimitEnable(true)
                    .withStatorCurrentLimit(Amps.of(50))),
            steerInitConfigs = new TalonFXConfiguration();
    }
}

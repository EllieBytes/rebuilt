package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.Constants;

// The spindexer is special in its nature, as it is not powered on immediately.
// The robot actually *waits* to boot the spindexer until the intake is down.
// This saves scheduler time.
public class Spindexer implements Subsystem {
    private TalonFX spindexerMotor = new TalonFX(16, Constants.kRioCanBus);
    
    public Spindexer() {
        double
            kP = 0.01,
            kV = 0.125;
        
        spindexerMotor.getConfigurator().apply(new Slot0Configs()
            .withKP(kP)
            .withKV(kV));

        spindexerMotor.getConfigurator().apply(new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(Amps.of(35))
            .withSupplyCurrentLimitEnable(true));
    }


    public Command spindex() {
        return runOnce(() -> spindexerMotor.setControl(new VelocityVoltage(RotationsPerSecond.of(75))));
    }

    public Command spindexAt(AngularVelocity v) {
        return runOnce(() -> spindexerMotor.setControl(new VelocityVoltage(v)));
    }

    public Command stop() {
        return runOnce(() -> {
            spindexerMotor.setControl(new StaticBrake());
        });
    }

    public void enable() {
        register();
    }
}

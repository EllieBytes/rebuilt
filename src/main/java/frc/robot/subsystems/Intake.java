package frc.robot.subsystems;

import com.ctre.phoenix6.configs.AudioConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.ReverseLimitSourceValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;
import frc.robot.util.LimitSwitch;

public class Intake extends SubsystemBase {
    public static enum IntakeState {
        Collapsed,
        Expanded,
        Bumping,
    }

    private boolean
        zeroFound = false,
        isVomiting = false;

    private TalonFX
        extensionMotor = new TalonFX(22, Constants.kRioCanBus),
        intakeMotor = new TalonFX(21, Constants.kRioCanBus);

    private LimitSwitch
        collapseSwitch = new LimitSwitch(0, true);

    private IntakeState
        state;

    public Intake() {
        extensionMotor.getConfigurator().apply(new TalonFXConfiguration()
        .withSlot0(new Slot0Configs()
            .withKP(0.2)
            .withKV(1)
            .withKG(2)
            .withGravityType(GravityTypeValue.Arm_Cosine))
        .withMotionMagic(new MotionMagicConfigs()
            .withMotionMagicCruiseVelocity(100)
            .withMotionMagicAcceleration(150)
            .withMotionMagicJerk(1500))
        .withVoltage(new VoltageConfigs()
            .withPeakForwardVoltage(10)
            .withPeakReverseVoltage(-10))
        .withAudio(new AudioConfigs()
            .withAllowMusicDurDisable(true))
        .withMotorOutput(new MotorOutputConfigs()
            .withNeutralMode(NeutralModeValue.Brake)
            .withInverted(InvertedValue.Clockwise_Positive))
        .withCurrentLimits(new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(10)
            .withSupplyCurrentLimitEnable(true)));
        if (collapseSwitch.read())
            this.atZero();
    }

    @Override
    public void periodic() {
        if ((!zeroFound) && collapseSwitch.read())
            zeroFound = true;

        if (this.state == IntakeState.Collapsed && collapseSwitch.read())
            this.extensionMotor.setControl(new StaticBrake());
    }

    private void reachedZero() {
        this.extensionMotor.setControl(new StaticBrake());
        this.extensionMotor.setPosition(0);
    }

    public boolean isAtZero() {
        return collapseSwitch.read();
    }

    public boolean getVomiting() {
        return this.isVomiting;
    }

    public Trigger atZero() {
        return new Trigger(this::isAtZero);
    }

    public Trigger vomiting() {
        return new Trigger(this::getVomiting);
    };

    public Command expand() {
        return runOnce(() -> {
            if (zeroFound && collapseSwitch.read()) {
                this.state = IntakeState.Expanded;
                this.extensionMotor.setControl(new PositionVoltage(-150));
            }
        });
    }

    public Command bump() {
        return runOnce(() -> {
            if (zeroFound)
                this.extensionMotor.setControl(new PositionVoltage(-90));
        });
    }

    public Command intake() {
        return runOnce(() -> { 
            this.isVomiting = false;
            intakeMotor.set(-1);
        });
    }

    public Command vomit() {
        return runOnce(() -> {
            this.isVomiting = true;
            intakeMotor.set(1);
        });
    }

    public Command stopIntake() {
        return runOnce(() -> {
            this.isVomiting = false;
            intakeMotor.setControl(new CoastOut());
        });
    }

    public Command unBump() {
        return runOnce(() -> {
            if (zeroFound)
                this.extensionMotor.setControl(new PositionVoltage(-150));
        });
    }

    public Command collapse() {
        return Commands.sequence(
            runOnce(() -> this.state = IntakeState.Collapsed),
            runOnce(() -> extensionMotor.setControl(new VelocityVoltage(100))),
            Commands.waitUntil(() -> collapseSwitch.read()).withTimeout(3),
            runOnce(this::reachedZero)
        );
    }

    public Command brake() {
        return runOnce(() -> extensionMotor.setControl(new CoastOut()));
    }
}
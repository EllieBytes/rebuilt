package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import java.util.function.DoubleSupplier;

import org.opencv.core.Mat;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.util.datalog.BooleanLogEntry;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.DataLogBackgroundWriter;
import edu.wpi.first.util.datalog.DataLogEntry;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.util.MathUtils;
import frc.robot.util.MathUtils.MovingAverage;

public class Shooter extends SubsystemBase {
    private final double[] speedTable = {
        0, 0, 0, 0, 0, 41, 48, 50, 52, 54, 56,
        58, 59, 61, 63, 65, 66, 67//!!!!
    };


    private final double[] angleTable = {
        0, 5, 5, 5, 5, 5,  5,  5,  5,  5,  5,
        5, 5, 5, 5, 5,  7,  10, 12 //was 7
    };

    private TalonFX
        flyLead = new TalonFX(15, Constants.kRioCanBus),
        flyFollow = new TalonFX(17, Constants.kRioCanBus);

    private Servo
        angleServo = new Servo(0);

    private MovingAverage
        averager = new MovingAverage(6);

    private Trigger
        // Fires when shooter is ready to fire.
        readyTrigger = new Trigger(this::isReady);

    private DoubleSupplier
        distToHubSupplier = () -> 5;

    private boolean
        shouldFire = false,
        wantsFire = false;

    private static final TalonFXConfiguration
        commonConfig = new TalonFXConfiguration()
        .withSlot0(new Slot0Configs()
            .withKP(0.01)
            .withKD(0.005)
            .withKS(0.25)
            .withKA(0.01)
            .withKV(0.125))
        .withCurrentLimits(new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(Amps.of(35))
            .withSupplyCurrentLimitEnable(true))
        .withMotorOutput(new MotorOutputConfigs()
            .withInverted(InvertedValue.Clockwise_Positive));
    
    public Shooter() {
        flyLead.getConfigurator().apply(commonConfig);
        flyFollow.getConfigurator().apply(commonConfig);
        flyLead.getClosedLoopError().setUpdateFrequency(Hertz.of(60));//was 100
    }

    @Override
    public void periodic() {
        if (this.isReady() && this.wantsFire)
            this.shouldFire = true;
            
        SmartDashboard.putBoolean("Shooter Ready", 
            this.shouldFire);

        SmartDashboard.putNumber("Shooter Speed", 
            flyLead.getVelocity().getValue().in(RotationsPerSecond));

        SmartDashboard.putNumber("Distance To Hub", 
            distToHubSupplier.getAsDouble());
    }

    public boolean isReady() {
        return averager.next(flyLead.getClosedLoopError().getValueAsDouble()) < 1.0;
    }

    // Trigger getters.
    public Trigger ready() { return this.readyTrigger; }
    public Trigger firing() { return new Trigger(() -> this.shouldFire); }

    public void spinTowards(AngularVelocity velocity) {
        if (velocity.in(RotationsPerSecond) > 0) {
            this.wantsFire = true;
            flyLead.setControl(new VelocityVoltage(velocity.in(RotationsPerSecond)));
            flyFollow.setControl(new Follower(flyLead.getDeviceID(), MotorAlignmentValue.Aligned));
        }
    }

    public void angle(Angle angle) {
        angleServo.setAngle((-1.56*(MathUtils.clamp(angle.in(Degrees),30.0,5.0)-5))+127.8);
    }

    public void stop() {
        this.wantsFire = false;
        this.shouldFire = false;
        flyLead.setControl(new CoastOut());
        flyFollow.setControl(new CoastOut());
        angle(Degrees.of(5));
    }

    // Simply preps the shooter to snowblow.
    public Command snowblow() {
        return fireWith(55, 5);
    }

    public Command halt() {
        return runOnce(this::stop);
    }

    public Command fireWith(double kV, double kA) {
        return Commands.sequence(
            runOnce(() -> this.spinTowards(RotationsPerSecond.of(kV))),
            runOnce(() -> this.angle(Degrees.of(kA)))
        );
    }

    public Command autoFire() {
        return run(() -> {
            SmartDashboard.putNumber("Shooter Distance", distToHubSupplier.getAsDouble());

            this.spinTowards(RotationsPerSecond.of(MathUtil.interpolate(
                this.speedTable[
                    (int) MathUtils.clamp(
                    (int) Math.floor(distToHubSupplier.getAsDouble()), 
                    this.speedTable.length - 1, 0)], 
                this.speedTable[
                    (int) MathUtils.clamp(
                    (int) Math.ceil(distToHubSupplier.getAsDouble()),
                    this.speedTable.length - 1, 0)], 
                distToHubSupplier.getAsDouble() - Math.floor(distToHubSupplier.getAsDouble()))));

            this.angle(Degrees.of(MathUtil.interpolate(
                this.angleTable[
                    (int) MathUtils.clamp(
                    (int) Math.ceil(distToHubSupplier.getAsDouble()),
                    this.angleTable.length - 1, 0)], 
                this.angleTable[
                    (int) MathUtils.clamp(
                    (int) Math.ceil(distToHubSupplier.getAsDouble()),
                    this.angleTable.length - 1, 0)],
                distToHubSupplier.getAsDouble() - Math.floor(distToHubSupplier.getAsDouble()))));
        });
    }

    public Command towerShot() {
        return runOnce(() -> {
            this.spinTowards(RotationsPerSecond.of(speedTable[speedTable.length - 1]));
            this.angle(Degrees.of(angleTable[angleTable.length - 1]));
        });
    }

    public void setDistanceSupplier(DoubleSupplier dSupplier) {
        this.distToHubSupplier = dSupplier;
    }
}

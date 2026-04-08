package frc.robot.subsystems;

import java.io.File;
import java.io.IOException;
import java.lang.invoke.VarHandle.AccessMode;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.LocalADStar;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.util.FieldUtil;
import frc.robot.util.MathUtils.MovingAverage;
import swervelib.SwerveDrive;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class Drive extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements Subsystem {
    private double maximumSpeed = 8.5;
    private SwerveDrive swerveDrive;
    private boolean hasPerspective = false;

    private Translation2d hub = FieldUtil.hubPoseBlue;

    private final SwerveRequest
        brake      = new SwerveRequest.SwerveDriveBrake(),
        driveField = new SwerveRequest.FieldCentric(),
        driveRobot = new SwerveRequest.RobotCentric(),
        pointAt    = new SwerveRequest.FieldCentricFacingAngle(),
        idle       = new SwerveRequest.Idle();

    private ProfiledPIDController headingController = 
        new ProfiledPIDController(
            3
        ,   0
        ,   0.0125
        ,   new Constraints(maximumSpeed * 0.75, maximumSpeed * 1.5));

    private boolean atTarget = false;
    private MovingAverage goalAverager = new MovingAverage(5);

    public Drive(
        SwerveDrivetrainConstants kConstants,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(
            TalonFX::new, TalonFX::new, CANcoder::new,    
            kConstants, modules
        );

        try {
        AutoBuilder.configure(
            () -> swerveDrive.getPose(), 
            (p) -> swerveDrive.resetOdometry(p), 
            () -> swerveDrive.getRobotVelocity(), 
            (s, f) -> {}, 
            new PPHolonomicDriveController(
                new PIDConstants(2, 0.1, 0.05),
                new PIDConstants(3, 0.1, 0.05)), 
            RobotConfig.fromGUISettings(), 
            () -> {
                return 
                (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue) 
                ? false : true;
            }, this);
        } catch (Exception e) {
            System.exit(1);
        }
    }

    private double calcSlowFastMode(double m, double s, double f) {
        return m / ((1 + (s * 3) - f) + 1);
    }

    public Command xBrake() {
        return run(() -> super.setControl(brake));
    }

    public Command driveAngleControl(
        DoubleSupplier tx
    ,   DoubleSupplier ty
    ,   DoubleSupplier hx
    ,   DoubleSupplier hy
    ,   DoubleSupplier sm
    ,   DoubleSupplier fm) {
        return run(() -> {
            Translation2d scaledInputs = SwerveMath.scaleTranslation(
                new Translation2d(
                    tx.getAsDouble(), 
                    ty.getAsDouble()
                ), 1 / ((1 + (sm.getAsDouble() * 3) - fm.getAsDouble()) + 1));

            swerveDrive.driveFieldOriented(swerveDrive.swerveController.getTargetSpeeds(
                scaledInputs.getX(), scaledInputs.getY(),
                hx.getAsDouble(), hy.getAsDouble(),
                swerveDrive.getMaximumChassisVelocity()));
        });
    }

    public Command faceTowardsHub() {
        
        DriverStation.getAlliance().ifPresent((a) -> {
            this.hub = (a == Alliance.Red) 
            ? FieldUtil.hubPoseRed
            : FieldUtil.hubPoseBlue;
        });

        return Commands.sequence(
            this.driveVelocityControl(() -> 0.0, () -> 0.0, () -> {
                return
                this.headingController.calculate(
                    swerveDrive.getOdometryHeading().getRadians(),
                    Math.atan2(
                        this.hub.getX() - swerveDrive.getPose().getX(),
                        this.hub.getY() - swerveDrive.getPose().getY())
                );
            }, () -> 0, () -> 0.3).until(headingController::atGoal)
        );
    }
    
    public Command driveVelocityControl(
        DoubleSupplier tx
    ,   DoubleSupplier ty
    ,   DoubleSupplier hv
    ,   DoubleSupplier sm
    ,   DoubleSupplier fm) {
        return run(() -> {
            swerveDrive.drive(new Translation2d(
                tx.getAsDouble() * calcSlowFastMode(maximumSpeed, sm.getAsDouble(), fm.getAsDouble()),
                ty.getAsDouble() * calcSlowFastMode(maximumSpeed, sm.getAsDouble(), fm.getAsDouble())
            ),
            hv.getAsDouble() * calcSlowFastMode(maximumSpeed, sm.getAsDouble(), sm.getAsDouble()),
            true,
            false
            );
        });
    }

    @Override
    public void periodic() {
        if (headingController.getPositionError() < (Rotation2d.fromDegrees(3).getRadians()))
            atTarget = true;

        if (this.hasPerspective || DriverStation.isDisabled())
            DriverStation.getAlliance().ifPresent((alliance) -> {
                this.hasPerspective = true;
                swerveDrive.setGyroOffset(new Rotation3d(Rotation2d.k180deg));
            });
    }

    public void addVisionMeasurement(Pose2d pose, double time) {
        super.addVisionMeasurement(pose, time);
    }

    public Command applyRequest(SwerveRequest rq) {
        return run(() -> super.setControl(rq));
    }

    public SwerveDrive getSwerveDrive() {
        return swerveDrive;
    }

    public boolean isAtGoal() {
        return atTarget;
    }
}

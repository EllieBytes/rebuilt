package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degree;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import java.io.File;
import java.io.IOException;
import java.lang.invoke.VarHandle.AccessMode;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.util.DriveFeedforwards;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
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
    private final double maximumSpeed = 4.572;
    private final double maximumAzimuth = 20;
    private boolean hasPerspective = false;
        
    
    private final Translation2d shooterOffset = new Translation2d(
        Inches.of(-6),
        Inches.of(-8));

    private Translation2d hub = FieldUtil.hubPoseBlue;

    private static SwerveRequest.SwerveDriveBrake
        brake      = new SwerveRequest.SwerveDriveBrake();
    private static SwerveRequest.FieldCentric
        driveField = new SwerveRequest.FieldCentric();
    private static SwerveRequest.RobotCentric
        driveRobot = new SwerveRequest.RobotCentric();
    private static SwerveRequest.FieldCentricFacingAngle
        pointAt    = new SwerveRequest.FieldCentricFacingAngle();
    private static SwerveRequest.Idle
        idle       = new SwerveRequest.Idle();

    private ProfiledPIDController headingController = 
        new ProfiledPIDController(
            5
        ,   0
        ,   0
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
            () -> super.getState().Pose, 
            super::resetPose, 
            () -> super.getState().Speeds, 
            this::autonDrive, 
            new PPHolonomicDriveController(
                new PIDConstants(5, 0.0, 0.0),
                new PIDConstants(5, 0.0, 0.0)), 
            RobotConfig.fromGUISettings(), 
            () -> {
                return 
                (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue) 
                ? false : true;
            }, this);
        } catch (Exception e) {
            System.exit(1);
        }
        SmartDashboard.putNumber("Drive Angle", super.getState().Pose.getRotation().getDegrees());
    }

    private double calcSlowFastMode(double m, double s, double f) {
        return m / ((1 + (s * 3) - f) + 1);
    }

    public Command xBrake() {
        return run(() -> super.setControl(brake));
    }

    // I've lost the beeps, the sweeps, and the creeps.
    public void autonDrive(ChassisSpeeds speeds, DriveFeedforwards _feeds) {
        // USE driveRobot (Robot-Centric) instead of driveField
        super.setControl(driveRobot
            .withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond));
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
                super.setControl(pointAt
                .withCenterOfRotation(new Translation2d(Inches.of(-9.5), Inches.of(-9.5)))
                .withVelocityX(tx.getAsDouble())
                .withVelocityY(ty.getAsDouble())
                .withHeadingPID(3, 0.0125, 0.005)
                .withTargetRateFeedforward(maximumSpeed / 5)
                .withTargetDirection(Rotation2d.fromRadians(Math.atan2(hx.getAsDouble(), hy.getAsDouble()))));
        });
    }

    @Deprecated
    public Command faceTowardsHub(
        DoubleSupplier vx,
        DoubleSupplier vy,
        DoubleSupplier fm,
        DoubleSupplier sm
    ) {
        DriverStation.getAlliance().ifPresent((a) -> {
            this.hub = (a == Alliance.Red) 
            ? FieldUtil.hubPoseRed
            : FieldUtil.hubPoseBlue;
        });

        return run(() -> {
            Translation2d delta = this.hub.minus(super.getState().Pose.getTranslation()
                .minus(new Translation2d(Inches.of(9.5), Inches.of(9.5))));
            Rotation2d toHub = Rotation2d.fromRadians(Math.atan2(delta.getY(), delta.getX()));

            super.setControl(pointAt
                .withCenterOfRotation(new Translation2d(Inches.of(-9.5), Inches.of(-9.5)))
                .withVelocityX(vx.getAsDouble())
                .withVelocityY(vy.getAsDouble())
                .withHeadingPID(5, 0.0, 0.0)
                .withTargetRateFeedforward(maximumSpeed / 5)
                .withTargetDirection(toHub));
        });
    }
    
    public Command driveVelocityControl(
        DoubleSupplier tx
    ,   DoubleSupplier ty
    ,   DoubleSupplier hv
    ,   DoubleSupplier sm
    ,   DoubleSupplier fm) {
        return run(() -> {
            super.setControl(driveField
                .withVelocityX(calcSlowFastMode(maximumSpeed, sm.getAsDouble(), fm.getAsDouble()) * tx.getAsDouble())
                .withVelocityY(calcSlowFastMode(maximumSpeed, sm.getAsDouble(), fm.getAsDouble()) * ty.getAsDouble())
                .withRotationalRate(calcSlowFastMode(maximumAzimuth, sm.getAsDouble(), fm.getAsDouble()) * hv.getAsDouble()));
        });
    }

    public Command driveFacingHub(
        DoubleSupplier tx
    ,   DoubleSupplier ty
    ,   DoubleSupplier sm
    ,   DoubleSupplier fm
    ) {
        return run(() -> {
            this.setControl(pointAt
            .withVelocityX(tx.getAsDouble() * calcSlowFastMode(maximumSpeed, sm.getAsDouble(), fm.getAsDouble()))
            .withVelocityY(ty.getAsDouble() * calcSlowFastMode(maximumSpeed, sm.getAsDouble(), fm.getAsDouble()))
            .withHeadingPID(5, 0, 0)
            .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)
            .withTargetRateFeedforward(maximumAzimuth / 2)
            .withTargetDirection(getAngleToHub().plus(
                (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red)
                ? Rotation2d.k180deg
                : Rotation2d.kZero
            )));
        });
    }

    public Command faceHub() {
        return run(() -> 
            this.setControl(pointAt
            .withHeadingPID(5, 0, 0)
            .withTargetRateFeedforward(maximumAzimuth / 2)
            .withTargetDirection(getAngleToHub())
            .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
        )).withTimeout(Seconds.of(2));
    }

    public Rotation2d getAngleToHub() {
        Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Blue);

        Translation2d delta = 
            this.hub.minus(super.getState().Pose.getTranslation()
            .plus(shooterOffset));

        Angle angleToHub = Radians.of(Math.atan2(delta.getY(), delta.getX()))
            .minus(Degrees.of(21.5));

        return new Rotation2d(angleToHub);
    }

    public Pose2d getPose() {
        return super.getState().Pose;
    }

    @Override    
    public void periodic() {
        if (!this.hasPerspective) {
            DriverStation.getAlliance().ifPresent((a) -> {
                this.hub = (a == Alliance.Red) 
                ? FieldUtil.hubPoseRed
                : FieldUtil.hubPoseBlue;
            });
            
            DriverStation.getAlliance().ifPresent((alliance) -> {
                this.hasPerspective = true;
                super.setOperatorPerspectiveForward((alliance == Alliance.Blue)
                ? Rotation2d.kZero
                : Rotation2d.k180deg);
            });
        }

        //System.out.println(super.getState().Pose);
    }

    public void addVisionMeasurement(Pose2d pose, double time) {
        //super.resetPose(pose);
        super.addVisionMeasurement(pose, Utils.fpgaToCurrentTime(time));
    }

    public Command applyRequest(SwerveRequest rq) {
        return run(() -> super.setControl(rq));
    }


    public boolean isAtGoal() {
        return atTarget;
    }
}




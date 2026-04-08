// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Spindexer;
import frc.robot.util.FieldUtil;
import frc.robot.vision.VisionManager;

public class RobotContainer {
  private Shooter shooter = new Shooter();
  private Spindexer spindexer = new Spindexer();
  private Intake intake = new Intake();
  private Drive drive = new Drive(
    TunerConstants.DrivetrainConstants,
    TunerConstants.FrontLeft,
    TunerConstants.FrontRight,
    TunerConstants.BackLeft,
    TunerConstants.BackRight
  );

  private SendableChooser<Command> autoChooser;

  private CommandXboxController
    driverController,
    operatorController;

  public RobotContainer() {
    configure();
  }

  private void configure() {
    configureAuto();
    configureBindings(); 
    configureVision();
    configureLogging();
    configureISC();
  }

  private void configureVision() {
    VisionManager.init();
    
    VisionManager.addLimelight("limelight-side");
    VisionManager.addLimelight("limelight-rear");

    VisionManager.onGoodMeasurement(drive::addVisionMeasurement);
    //TODO: Check Pigeon2 connection status.
    VisionManager.setSanityCheckSupplier(() -> true);
    VisionManager.setYawSupplier(() -> drive.getPose().getRotation());
    VisionManager.setYawRateSupplier(() -> 
      RadiansPerSecond.of(drive.getState().Speeds.omegaRadiansPerSecond)
    );
  }

  private void configureAuto() {
    NamedCommands.registerCommand("Snowblow", shooter.snowblow());
    NamedCommands.registerCommand("Stop shooter", shooter.halt());
    NamedCommands.registerCommand("Intake expand", intake.expand());
    NamedCommands.registerCommand("Intake collapse", intake.collapse());
    NamedCommands.registerCommand("Wait until collapsed", Commands.waitUntil(intake::isAtZero));

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData(autoChooser);
  }

  private void configureLogging() {

  }

  /**
   * Inter Subsystem Communication
   * Subsystems talk to, but never touch one another.
   */
  private void configureISC() {
    // Wire spindexer to shooter.
    shooter.firing().onTrue(spindexer.spindex());
    shooter.firing().onFalse(spindexer.stop());
  }

  private void configureBindings() {
    driverController = new CommandXboxController(0);
    operatorController = new CommandXboxController(1);

    // Quickie drive.
    // Its 1:13AM I should sleep
    // I WONT!

    //// ================================ ////
    //// ======= DRIVER BINDINGS ======== ////
    //// ================================ ////
    drive.setDefaultCommand(drive.driveVelocityControl(
      () -> driverController.getLeftY(), 
      () -> driverController.getLeftX(),
      () -> -driverController.getRightX(), 
      driverController::getRightTriggerAxis,
      driverController::getLeftTriggerAxis
    ));

    driverController.rightStick().whileTrue(drive.driveAngleControl(
      () -> driverController.getLeftY(), 
      () -> driverController.getLeftX(), 
      () -> -driverController.getRightX(), 
      () -> -driverController.getRightY(), 
      driverController::getRightTriggerAxis, 
      driverController::getLeftTriggerAxis
    ));

    driverController.x().onTrue(drive.xBrake());

    //// =============================== ////
    //// ====== OPERATOR BINDINGS ====== ////
    //// =============================== ////
    
    operatorController.rightBumper().onTrue(shooter.snowblow());
    operatorController.b().onTrue(shooter.halt());
    operatorController.a().onTrue(shooter.autoFire(() ->
      drive
      .getPose()
      .getTranslation()
      .getDistance((DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue)
      ? FieldUtil.hubPoseBlue
      : FieldUtil.hubPoseRed)));
    operatorController.x().onTrue(intake.intake());
    operatorController.y().onTrue(intake.stopIntake());
    operatorController.leftBumper().onTrue(intake.bump());
    operatorController.leftBumper().onTrue(intake.unBump());
    operatorController.back().onTrue(intake.collapse().until(() -> intake.isAtZero()));
    operatorController.back().onFalse(intake.brake());
    operatorController.start().onTrue(intake.expand());
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}

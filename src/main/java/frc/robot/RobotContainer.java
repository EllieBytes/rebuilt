// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.Inch;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Rotation2d;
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
    VisionManager.setYawSupplier(() -> drive.getState().Pose.getRotation());
    VisionManager.setYawRateSupplier(() -> 
      RadiansPerSecond.of(drive.getState().Speeds.omegaRadiansPerSecond)
    );
  }

  private void configureAuto() {
        // === SHOOTER COMMANDS ===
    NamedCommands.registerCommand("Auto Fire", shooter.autoFire());
    NamedCommands.registerCommand("Snowblow", shooter.snowblow());
    NamedCommands.registerCommand("Stop Shooter", shooter.halt());

    // === INTAKE COMMANDS ===
    NamedCommands.registerCommand("Intake Note", intake.intake());
    NamedCommands.registerCommand("Stop Intake", intake.stopIntake());
    NamedCommands.registerCommand("Intake Bump", intake.bump());
    NamedCommands.registerCommand("Intake UnBump", intake.unBump());
    NamedCommands.registerCommand("Intake Expand", intake.expand());
    NamedCommands.registerCommand("Intake Collapse", intake.collapse());
    NamedCommands.registerCommand("Vomit", intake.vomit());
    NamedCommands.registerCommand("Align Hub", drive.faceHub());

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);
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
    intake.vomiting().onTrue(spindexer.spindexAt(RotationsPerSecond.of(-36)));
    intake.vomiting().onFalse(spindexer.stop());

    shooter.setDistanceSupplier(() -> 
      Meters.of(drive
      .getState().Pose
      .getTranslation()
      .getDistance((DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue)
      ? FieldUtil.hubPoseBlue
      : FieldUtil.hubPoseRed))
      .in(Feet)
    );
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
      () -> -driverController.getLeftY(), 
      () -> -driverController.getLeftX(),
      () -> -driverController.getRightX(), 
      driverController::getRightTriggerAxis,
      driverController::getLeftTriggerAxis
    ));

    driverController.rightStick().whileTrue(drive.driveAngleControl(
      () -> -driverController.getLeftY(), 
      () -> -driverController.getLeftX(), 
      () -> -driverController.getRightX(), 
      () -> -driverController.getRightY(), 
      driverController::getRightTriggerAxis, 
      driverController::getLeftTriggerAxis
    ));

    driverController.a().whileTrue(drive.driveFacingHub(
      () -> -driverController.getLeftY(), 
      () -> -driverController.getLeftX(), 
      driverController::getRightTriggerAxis, 
      driverController::getLeftTriggerAxis));

    driverController.x().whileTrue(drive.xBrake());
    driverController.leftStick().whileTrue(Commands.run(VisionManager::scan));
    driverController.b().onTrue(drive.runOnce(() -> drive.tareEverything()));

    //// =============================== ////
    //// ====== OPERATOR BINDINGS ====== ////
    //// =============================== ////
    
    operatorController.rightBumper().onTrue(shooter.snowblow());
    operatorController.b().onTrue(shooter.halt());
    operatorController.a().onTrue(shooter.autoFire().until(operatorController.b()));
    operatorController.x().onTrue(intake.intake());
    operatorController.y().onTrue(intake.stopIntake());
    operatorController.leftBumper().onTrue(intake.bump());
    operatorController.leftBumper().onFalse(intake.unBump());
    operatorController.back()
      .onTrue(intake.collapse().until(() -> intake.isAtZero()))
      .onFalse(intake.brake());
    operatorController.start().onTrue(intake.expand());
    operatorController.povDown().onTrue(intake.vomit());
    operatorController.povUp().onTrue(shooter.towerShot());
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  //public Command getAutonomousCommand() {
    // "Test Auto" must be the exact name of the file in your 
    // src/main/deploy/pathplanner/autos folder
   // return new PathPlannerAuto("TEST");
//}
  
}
//JONATHAN
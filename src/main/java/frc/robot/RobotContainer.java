// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.KitbotAddition;


public class RobotContainer {

    private final SendableChooser<Command> autoChooser;
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.05).withRotationalDeadband(MaxAngularRate * 0.05) // Add a 10% deadband changed to 5%
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors


    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController P1controller = new CommandXboxController(0);
    private final CommandXboxController P2controller = new CommandXboxController(1);

    private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    private final KitbotAddition m_kit = new KitbotAddition();
    // We need to initialize an object of the camera subsystem, we don't have to use it
    //private CameraSubsystem m_CameraSubsystem = new CameraSubsystem(drivetrain);

    public RobotContainer() {

        configureBindings();

        m_kit.setDefaultCommand(m_kit.FishFryBurger(Constants.KitbotAdditionConstants.KitMotorDefaultSpeed));

        NamedCommands.registerCommand("ShootFish", m_kit.FishFryBurger(Constants.KitbotAdditionConstants.KitMotorSpeed).withTimeout(0.75));
        NamedCommands.registerCommand("StopShootFish", m_kit.FishFryBurger(0).withTimeout(0.1));
        // Build an auto chooser. This will use Commands.none() as the default option.
        autoChooser = AutoBuilder.buildAutoChooser();

        // Another option that allows you to specify the default auto by its name
        // autoChooser = AutoBuilder.buildAutoChooser("My Default Auto");

        SmartDashboard.putData("Auto Chooser", autoChooser);
        
    }
    private void configureBindings() {

        drivetrain.registerTelemetry(logger::telemeterize);

        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(P1controller.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(P1controller.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-P1controller.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
                    //.withCenterOfRotation(Translation2d) // FOUND THIS. WILL BE USEFUL FOR DEFENCE SWERVE oR MAYBE SPINNING AROUND AN OBJECT
            )
        );

          // Resets the gyro
   // Resets the gyro
//    P1controller.back().onTrue(
//     Commands.runOnce(
//         () -> drivetrain.seedFieldCentric(),
//         drivetrain
//     )
// );

      // Medium speed
      P1controller.rightTrigger().whileTrue(drivetrain.applyRequest(() ->
      drive.withVelocityX(P1controller.getLeftY() * MaxSpeed*Constants.OperatorConstants.kMidModeSpeed) // Drive forward with negative Y (forward)
          .withVelocityY(P1controller.getLeftX() * MaxSpeed*Constants.OperatorConstants.kMidModeSpeed) // Drive left with negative X (left)
          .withRotationalRate(-P1controller.getRightX() * MaxAngularRate*Constants.OperatorConstants.kMidModeSpeed) // Drive counterclockwise with negative X (left)
          //.withCenterOfRotation(Translation2d) // FOUND THIS. WILL BE USEFUL FOR DEFENCE SWERVE oR MAYBE SPINNING AROUND AN OBJECT
  )
      );
    
      // Slow speed
       P1controller.leftTrigger().whileTrue(drivetrain.applyRequest(() ->
       drive.withVelocityX(P1controller.getLeftY() * MaxSpeed*Constants.OperatorConstants.kSlowModeSpeed) // Drive forward with negative Y (forward)
           .withVelocityY(P1controller.getLeftX() * MaxSpeed*Constants.OperatorConstants.kSlowModeSpeed) // Drive left with negative X (left)
           .withRotationalRate(-P1controller.getRightX() * MaxAngularRate*Constants.OperatorConstants.kSlowModeSpeed) // Drive counterclockwise with negative X (left)
           //.withCenterOfRotation(Translation2d) // FOUND THIS. WILL BE USEFUL FOR DEFENCE SWERVE oR MAYBE SPINNING AROUND AN OBJECT
   )
       );
  
    //    P1controller.a().onTrue(gyro)
  
  
      /* Operator Controls */
      P2controller.a().whileTrue(m_kit.FishFryBurger(Constants.KitbotAdditionConstants.KitMotorSpeed));
      P2controller.y().whileTrue(m_kit.FishFryBurger(Constants.KitbotAdditionConstants.KitReverseSpeed));
      // Sets the speed of the shooter motors and starts intake/feed motor
      // When the button is released, the arm goes to idle position and the m_box default command is ran
      // P2controller.leftTrigger().whileTrue(
      //   m_box.setShooterFeederCommand(ArmSubsystem::getArmState, true)
      // ).onFalse(m_arm.setArmPIDCommand(ArmConstants.ArmState.IDLE, false));
  
      //P2controller.rightTrigger().whileTrue(
       //  m_box.setShooterFeederCommand(ArmSubsystem::getArmState, true)
       //).onFalse(m_arm.setArmPIDCommand(ArmConstants.ArmState.IDLE, false));
       //Intakes note into robot
      //P2controller.rightBumper().whileTrue(m_box.setIntakeMotorCommand(BoxConstants.kIntakeSpeed));
  
      // Smartshoot button, only shoots the note when Velocity is correct and the button is held down.
    //   P2controller.rightTrigger().whileTrue(
    //     Commands.sequence(
    //       Commands.waitUntil(m_box::isVelocityReached),
    //       m_box.setShooterFeederCommand(ArmSubsystem::getArmState, true)
    //     )
    //   ).onFalse(m_arm.setArmPIDCommand(ArmConstants.ArmState.IDLE, false));
    
    //   // Arm set point for climbing
    //   P2controller.button(9).whileTrue(
    //     m_arm.setArmPIDCommand(ArmConstants.ArmState.CLIMB_1, false)
    //   );
  
        // Arm set point for shooting speaker from subwoofer
      //   P2controller.a().whileTrue(
      //   Commands.parallel(
      //     m_arm.setArmPIDCommand(ArmConstants.ArmState.SHOOT_SUB, true),
      //     m_box.setShooterFeederCommand(ArmSubsystem::getArmState, false)
      //   )
      // ).onFalse(m_arm.setArmPIDCommand(ArmConstants.ArmState.IDLE, false));
  
      // // Arm set point for playing amp
      // P2controller.x().whileTrue(
      //   Commands.parallel(
      //     m_arm.setArmPIDCommand(ArmConstants.ArmState.AMP, true),
      //     m_box.setShooterFeederCommand(ArmSubsystem::getArmState, false)
      //   )
      // ).onFalse(m_arm.setArmPIDCommand(ArmConstants.ArmState.IDLE, false));
  
      // Idle mode arm set point
      //P2controller.b().whileTrue(m_arm.setArmPIDCommand(ArmConstants.ArmState.IDLE, false))
  
      // Arm set point for shooting podium
    //   P2controller.y().whileTrue(
    //     Commands.parallel(
    //       m_arm.setArmPIDCommand(ArmConstants.ArmState.SHOOT_N2, true),
    //       m_box.setShooterFeederCommand(ArmSubsystem::getArmState, false)
    //     )
    //   ).onFalse(m_arm.setArmPIDCommand(ArmConstants.ArmState.IDLE, false));
  
      // Arm set point for shooting horizontal across the field
      // P2controller.y().whileTrue(
      //   Commands.parallel(
      //     m_arm.setArmPIDCommand(ArmConstants.ArmState.SHOOT_HORIZONTAL, true),
      //     m_box.setShooterFeederCommand(ArmSubsystem::getArmState, false)
      //   )
      // ).onFalse(m_arm.setArmPIDCommand(ArmConstants.ArmState.IDLE, false));
  
      // Arm set point for shooting trap
      /*m_operatorController.povRight().whileTrue(
        Commands.parallel(
          m_arm.setArmPIDCommand(ArmConstants.ArmState.TRAP, true),
          m_box.setShooterFeederCommand(ArmSubsystem::getArmState, false)
        )
      ).onFalse(m_arm.setArmPIDCommand(ArmConstants.ArmState.IDLE, false));*/
  
      // Manual control toggle for arm
           }

    public Command getAutonomousCommand() {
        //return Commands.print("No autonomous command configured");
        //return new PathPlannerAuto("Scarlette's Road");
        return autoChooser.getSelected();
    }
}
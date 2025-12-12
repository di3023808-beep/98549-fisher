# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       97925                                                        #
# 	Created:      9/29/2025, 11:21:52 AM                                       #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #

# Library imports
from vex import *

brain = Brain()

#robot configuration code
intakemotor = Motor(Ports.PORT3,GearSetting.RATIO_18_1,True)
towertrackmotor = Motor(Ports.PORT10,GearSetting.RATIO_18_1,True)
towertrack = MotorGroup(intakemotor,towertrackmotor)
towertrack.set_velocity(100,PERCENT)
left_motor_A = Motor(Ports.PORT11, GearSetting.RATIO_18_1, True)
left_motor_B = Motor(Ports.PORT14, GearSetting.RATIO_18_1, True)
left_motor_C = Motor(Ports.PORT20, GearSetting.RATIO_18_1, True)
left_drive_smart = MotorGroup(left_motor_A, left_motor_B, left_motor_C)
right_motor_A = Motor(Ports.PORT13, GearSetting.RATIO_18_1, False)
right_motor_B = Motor(Ports.PORT15, GearSetting.RATIO_18_1, False)
right_motor_C = Motor(Ports.PORT17, GearSetting.RATIO_18_1, False)
right_drive_smart = MotorGroup(right_motor_A, right_motor_B, right_motor_C)
controller_1 = Controller(PRIMARY)
colorsortpiston = DigitalOut(brain.three_wire_port.d)
towermech = DigitalOut(brain.three_wire_port.b)
Optical_1 = Optical(Ports.PORT9)
Optical_1.set_light_power(100)

inert = Inertial(Ports.PORT20)
drivetrain = DriveTrain(left_drive_smart , right_drive_smart, inert, 319.19, 292.1, 40, MM)

#Pneumatics variables
colorsortpiston.set(False) 
towermech.set(False)

# define variables used for controlling motors based on controller inputs
drivetrain_l_needs_to_be_stopped_controller_1 = False
drivetrain_r_needs_to_be_stopped_controller_1 = False

def rc_auto_loop_function_controller_1():
    global drivetrain_l_needs_to_be_stopped_controller_1, drivetrain_r_needs_to_be_stopped_controller_1, remote_control_code_enabled
    # process the controller input every 20 milliseconds
    # update the motors based on the input values
    while True:
        if remote_control_code_enabled:
            
            # calculate the drivetrain motor velocities from the controller joystick axies
            # left = axis3 + axis1
            # right = axis3 - axis1
            drivetrain_left_side_speed = controller_1.axis3.position() + controller_1.axis1.position()
            drivetrain_right_side_speed = controller_1.axis3.position() - controller_1.axis1.position()
            
            # check if the value is inside of the deadband range
            if drivetrain_left_side_speed < 5 and drivetrain_left_side_speed > -5:
                # check if the left motor has already been stopped
                if drivetrain_l_needs_to_be_stopped_controller_1:
                    # stop the left drive motor
                    left_drive_smart.stop()
                    # tell the code that the left motor has been stopped
                    drivetrain_l_needs_to_be_stopped_controller_1 = False
            else:
                # reset the toggle so that the deadband code knows to stop the left motor next
                # time the input is in the deadband range
                drivetrain_l_needs_to_be_stopped_controller_1 = True
            # check if the value is inside of the deadband range
            if drivetrain_right_side_speed < 5 and drivetrain_right_side_speed > -5:
                # check if the right motor has already been stopped
                if drivetrain_r_needs_to_be_stopped_controller_1:
                    # stop the right drive motor
                    right_drive_smart.stop()
                    # tell the code that the right motor has been stopped
                    drivetrain_r_needs_to_be_stopped_controller_1 = False
            else:
                # reset the toggle so that the deadband code knows to stop the right motor next
                # time the input is in the deadband range
                drivetrain_r_needs_to_be_stopped_controller_1 = True
            
            # only tell the left drive motor to spin if the values are not in the deadband range
            if drivetrain_l_needs_to_be_stopped_controller_1:
                left_drive_smart.set_velocity(drivetrain_left_side_speed, PERCENT)
                left_drive_smart.spin(FORWARD)
            # only tell the right drive motor to spin if the values are not in the deadband range
            if drivetrain_r_needs_to_be_stopped_controller_1:
                right_drive_smart.set_velocity(drivetrain_right_side_speed, PERCENT)
                right_drive_smart.spin(FORWARD)

            #tower mechanism
            if controller_1.buttonL1.pressing():
                towermech.set(True)
            elif controller_1.buttonL2.pressing():
                towermech.set(False)

            # tower intake
            if controller_1.buttonR1.pressing():
                towertrack.spin(FORWARD)
            elif controller_1.buttonR2.pressing():
                towertrack.spin(REVERSE)
            else:
                towertrack.stop()
         # wait before repeating the process
        wait(20, MSEC)   

remote_control_code_enabled = True

rc_auto_loop_thread_controller_1 = Thread(rc_auto_loop_function_controller_1)

# Color sorting variables and thread
def colorsorting():
    global colorsorting_enabled
    while True:
        if colorsorting_enabled:
            if Optical_1.color() == Color.BLUE:
                if Optical_1.is_near_object():
                    towertrack.set_max_torque(0, PERCENT)
                    towertrack.stop()
                    wait(0.5, SECONDS)
                    colorsortpiston.set(True)                    
                    towertrack.set_max_torque(100, PERCENT)
            elif not Optical_1.color() == Color.BLUE:
                colorsortpiston.set(False)
        wait(20, MSEC)

colorsorting_enabled = True

colorsorting_thread = Thread(colorsorting)

def pre_autonomous():
    # actions to do when the program starts
    brain.screen.clear_screen()
    brain.screen.print("pre auton code")
    
    wait(1, SECONDS)

def autonomous():
    brain.screen.clear_screen()
    brain.screen.print("autonomous code")
    # automonous code 
    left_drive_smart.set_velocity(100,PERCENT)
    right_drive_smart.set_velocity(100,PERCENT)
    intakemotor.set_velocity(100,PERCENT)
    wait(20,MSEC)
    drivetrain.drive(FORWARD)
    wait(0.5, SECONDS)
    intakemotor.spin(FORWARD)
    wait(0.4, SECONDS)
    drivetrain.stop()
    intakemotor.stop()
    wait(0.2, SECONDS)
    left_drive_smart.spin(REVERSE)
    right_drive_smart.spin(FORWARD)
    wait(0.3,SECONDS)
    drivetrain.stop
    wait(0.2, SECONDS)
    drivetrain.drive(REVERSE)
    wait(0.5, SECONDS)
    drivetrain.stop()
    towertrack.spin(FORWARD)
    wait(1, SECONDS)
    towertrack.stop()
    wait(0.2, SECONDS)
    drivetrain.drive(FORWARD)
    wait(0.8, SECONDS)
    drivetrain.stop()
    drivetrain.turn_for(45, DEGREES, LEFT)
    wait(0.2, SECONDS)
    drivetrain.drive(FORWARD)
    towermech.set(True)
    wait(1, SECONDS)    
    drivetrain.stop()
    intakemotor.spin(FORWARD)
    wait(1, SECONDS)
    intakemotor.stop()
    towermech.set(False)
    wait(0.2, SECONDS)
    drivetrain.drive(REVERSE)
    wait(0.75, SECONDS)
    drivetrain.stop()
    towertrack.spin(FORWARD)
    wait(1, SECONDS)
    towertrack.stop()

def user_control():
    brain.screen.clear_screen()
    brain.screen.print("driver control") 
    # place driver control in this while loop

# create competition instance
comp = Competition(user_control, autonomous)
pre_autonomous()

# actions to do when the program starts
brain.screen.clear_screen()
"""maze solver controller - Go-To-Goal with Obstacle Avoidance"""

from controller import Robot, DistanceSensor, Motor, Compass, GPS
import math

#-------------------------------------------------------
# Initialize variables

MAX_SPEED = 6.28  # e-puck physical limit [rad/s]
TARGET_X = 1.38
TARGET_Y = 0
GOAL_THRESHOLD = 0.1

robot = Robot()
timestep = int(robot.getBasicTimeStep())
delta_t  = robot.getBasicTimeStep() / 1000.0

states = ['GO_TO_GOAL', 'AVOIT_OBSTACLE', 'STOP']
current_state = states[0]

wl = 0.0
wr = 0.0
u  = 0.0
w  = 0.0

R = 0.0205
D = 0.0520

#-------------------------------------------------------
# Initialize devices

ps = []
psNames = ['ps0', 'ps1', 'ps2', 'ps3', 'ps4', 'ps5', 'ps6', 'ps7']
for i in range(8):
    ps.append(robot.getDevice(psNames[i]))
    ps[i].enable(timestep)

encoder = []
encoderNames = ['left wheel sensor', 'right wheel sensor']
for i in range(2):
    encoder.append(robot.getDevice(encoderNames[i]))
    encoder[i].enable(timestep)

oldEncoderValues = []

leftMotor  = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')
leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))
leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

gps = robot.getDevice('gps')
gps.enable(timestep)

compass = robot.getDevice('compass')
compass.enable(timestep)

#-------------------------- Functions ------------------------------------

def wheel_speed_commands(u_d, w_d, D, R):
    wr_d = (2 * u_d + w_d * D) / (2 * R)
    wl_d = (2 * u_d - w_d * D) / (2 * R)
    return wl_d, wr_d

def get_compass_heading(compass_values):
    return math.atan2(-compass_values[1], compass_values[0])

def normalize_angle(angle):
    while angle >  math.pi: angle -= 2.0 * math.pi
    while angle < -math.pi: angle += 2.0 * math.pi
    return angle

obstacle_active = False
spin_direction  = 0   # locked spin dir for GO_TO_GOAL; 0 = not spinning
locked_heading = 0.0

#---------------------------------------------------------------------------
# Main loop
while robot.step(timestep) != -1:

    ############################################
    #                   See                    #
    ############################################

    psValues = [sensor.getValue() for sensor in ps]

    encoderValues = [sensor.getValue() for sensor in encoder]
    if len(oldEncoderValues) < 2:
        oldEncoderValues = encoderValues[:]

    gps_values      = gps.getValues()
    current_x       = gps_values[0]
    current_y       = gps_values[1]

    compass_values  = compass.getValues()
    current_heading = get_compass_heading(compass_values)

    ############################################
    #                  Think                   #
    ############################################

    # 1. Calculate Go-To-Goal metrics
    distance_to_goal = math.sqrt((TARGET_X - current_x)**2 + (TARGET_Y - current_y)**2)
    angle_to_goal = math.atan2(TARGET_Y - current_y, TARGET_X - current_x)
    heading_error = normalize_angle(angle_to_goal - current_heading)

    # 2. Sensor Grouping (Simplified for Wall Following)
    front_val = max(psValues[0], psValues[7])
    right_val = max(psValues[1], psValues[2])

    # 3. Finite State Machine Transitions
    if distance_to_goal < GOAL_THRESHOLD:
        current_state = 'STOP'
        
    elif current_state == 'GO_TO_GOAL':
        # If a wall is blocking the path directly in front, switch to wall following
        if front_val > 90.0:
            current_state = 'AVOIT_OBSTACLE'
            
    elif current_state == 'AVOIT_OBSTACLE':
        # EXIT CONDITION: We only stop following the wall if we are pointing directly 
        # towards the goal (heading error is near 0) AND there is no wall in front of us.
        if abs(heading_error) < 0.3 and front_val < 60.0:
            current_state = 'GO_TO_GOAL'

    # 4. Calculate desired speeds based on state
    u_d = 0.0 
    w_d = 0.0 

    if current_state == 'STOP':
        u_d = 0.0
        w_d = 0.0
        
    elif current_state == 'GO_TO_GOAL':
        Kp = 2.0
        if abs(heading_error) > 0.5:
            SPIN_SPEED = 1.5 
            u_d = 0.0
            w_d = math.copysign(SPIN_SPEED, heading_error)
        else:
            u_d = 0.06
            w_d = Kp * heading_error
            
    elif current_state == 'AVOIT_OBSTACLE':
        # Right-Hand Wall Following Logic
        if front_val > 120.0:
            # 1. Wall in front: Pure pivot LEFT in place
            u_d = 0.0  # ZERO forward motion
            w_d = 2.5 
            
        elif right_val < 50.0:
            # 2. Outer Corner (Wall dropped off): Pure pivot RIGHT in place
            u_d = 0.0  # ZERO forward motion (This stops the circular sweeping!)
            w_d = -2.5 
            
        else:
            # 3. Parallel Wall Following: Driving straight along the wall
            u_d = 0.05 
            
            TARGET_WALL_DIST = 80.0 
            wall_error = right_val - TARGET_WALL_DIST
            Kw = 0.04 
            
            w_d = Kw * wall_error

    # (Keep your Act section exactly as it is!)
    ############################################
    #                   Act                    #
    ############################################

    leftSpeed, rightSpeed = wheel_speed_commands(u_d, w_d, D, R)
    leftSpeed  = max(min(leftSpeed,  MAX_SPEED), -MAX_SPEED)
    rightSpeed = max(min(rightSpeed, MAX_SPEED), -MAX_SPEED)

    leftMotor.setVelocity(leftSpeed)
    rightMotor.setVelocity(rightSpeed)

    oldEncoderValues = encoderValues[:]

    print(f'State: {current_state} | Dist: {distance_to_goal:.2f} | HeadErr: {heading_error:.2f} | ObstActive: {obstacle_active}')
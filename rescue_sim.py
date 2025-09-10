#============================================================================
#============                     RESCUE MAZE                     ===========
#============================================================================
from controller import Robot
from math import *
import cv2
import numpy as np
#============================================================================
#============                       CONFIGS                       ===========
#============================================================================
cell_enc = 6.02
debug_enable = True
turn_90 = 2.237
turn_180 = 4.465
speed_max = 6.28
speed_turn_max = 3
map_start = 40
turn_gyro = {'left':98127 , 'right':-98127 , 'back':196254}
color_wall = [(76,65,0),(105,255,255)]
color_black = [(0,0,0) , (10,10,28)]
color_kaf =  [
    [[0,10],[0,10],[0,60] , 'black']
]
#============================================================================
#============                        ROBOT                        ===========
#============================================================================
robot = Robot()
timeStep = 16
wheel = [robot.getDevice("wheel2 motor") , robot.getDevice("wheel1 motor")]
encoder = [wheel[0].getPositionSensor() , wheel[1].getPositionSensor()]
for i in range(2) : encoder[i].enable(timeStep)
camera = [robot.getDevice("camera1"), robot.getDevice("camera2"), robot.getDevice("camera3")]
for i in range(3) : camera[i].enable(timeStep)
gyro = robot.getDevice('gyro')
gyro.enable(timeStep)
emitter = robot.getDevice("emitter")
#============================================================================
#============                      VARIABLES                      ===========
#============================================================================
xz = [0] * 2
enc_last = 0
move_state = 'init'
move_state_next = 'init'
move_direction = 'x+'
cycle = 0
center = False
color = 'white'
wall = {'front':False,'right':False,'left':False}
directions = {'z-':0,'x+':1,'z+':2,'x-':3}
exception_first = True
exception_backward = False
turn_back = False
dir_list = []
start_heading = 'x+'
#============================================================================
#============                      FUNCTIONS                      ===========
#============================================================================
def debug(str):
    if debug_enable:
        print(cycle , str)
#============================================================================       
def motor_v_simple(left , right):
    left = max(min(left , 6.28) , -6.28)
    right = max(min(right , 6.28) , -6.28)
    wheel[0].setPosition(float('inf'))
    wheel[1].setPosition(float('inf'))
    wheel[0].setVelocity(left)
    wheel[1].setVelocity(right)
#============================================================================
def motor_p(speed,left,right):
    wheel[0].setPosition(encoder[0].getValue() + left)
    wheel[1].setPosition(encoder[1].getValue() + right)
    wheel[0].setVelocity(speed)
    wheel[1].setVelocity(speed)
#============================================================================
def motor_p_check():
    return True
#============================================================================
def direction_turn_finder(turn):
    if move_direction == 'unknown' : return 'unknown'
    temp = directions[move_direction]
    if turn == 'left': temp -= 1
    if turn == 'right': temp += 1
    if turn == 'back': temp += 2
    return list(directions.items())[temp][0]
#============================================================================
def move_init():
    global move_state
    global move_state_next
    global enc_last

    enc_last = encoder[0].getValue()
    move_state = 'forward'
    motor_v_simple(0,0)
#============================================================================
forward_dir = move_direction
def move_forward():
    global move_state
    global move_state_next
    global center
    global exception_first
    global forward_dir

    exception_first = False
    
    if ((center or move_direction != forward_dir) and (wall['front'] or (turn_back and not wall['left']))):
        forward_dir = move_direction
        motor_v_simple(0,0)
        move_state = 'turn'
        debug('forward turn')

    else:
        motor_v_simple(speed_max,speed_max)
#============================================================================
gs = 0
move_turn_state = 'init'
move_direction_next = 'unknown'
move_turn_turn = 'left'
def move_turn():
    global gs
    global move_state
    global move_state_next
    global move_turn_state
    global move_direction
    global move_direction_next
    global move_turn_turn
    global turn_back
    global dir_list

    if move_turn_state == 'init':
        d = dir_list.pop()
        a = (directions[d] - directions[move_direction])
        if a < 0 : a += 4

        #left
        if a == 3:
            turn_back = False
            move_turn_turn = 'left'
            move_direction_next = direction_turn_finder('left')
            motor_p(speed_turn_max , -turn_90 , turn_90)
            move_turn_state = 'wait'
            debug('turn left')

        #right
        if a == 1:
            turn_back = False
            move_turn_turn = 'right'
            move_direction_next = direction_turn_finder('right')
            motor_p(speed_turn_max , turn_90 , -turn_90)
            move_turn_state = 'wait'  
            debug('turn right')  

        #back
        if a == 2:
            turn_back = False
            move_turn_turn = 'back'
            move_direction_next = direction_turn_finder('back')
            motor_p(speed_turn_max , -turn_180 , turn_180)
            move_turn_state = 'wait'
            debug('turn back')

        #front
        if a == 0:
            turn_back = False
            motor_v_simple(0,0)
            move_state = 'forward'
            debug('turn skip')

        if len(dir_list) == 0:
            turn_back = True
            debug('$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$ BACK FLAG')




    elif move_turn_state == 'wait':
        if motor_p_check():
            move_turn_state = 'gyro'


#============================================================================
def move_finish():
    global move_state
    move_state = 'nowhere'
    debug('FINISH')
    emitter.send(bytes('E', "utf-8"))
#============================================================================
def move():
    if move_state == 'init':
        move_init()

    elif move_state == 'forward':
        move_forward()

    elif move_state == 'turn':
        move_turn()

    elif move_state == 'finish':
        move_finish()
#============================================================================
def positioning():
    global xz
    global enc_last
    global center
    global move_direction
    global start_heading
    global move_state

    if move_state != 'forward':
        enc_last = encoder[0].getValue()
        center = False

    if move_state == 'forward':
        if encoder[0].getValue() - enc_last > cell_enc:
            XZ = xz.copy()
            center = True
            enc_last = encoder[0].getValue()

            if move_direction == 'x+':
                xz[0] += 1
            elif move_direction == 'x-':
                xz[0] -= 1
            elif move_direction == 'z+':
                xz[1] += 1
            elif move_direction == 'z-':
                xz[1] -= 1


        else:
            center = False

        if exception_first : center = True

    if center:
        debug('**************************** {} {}'.format(move_direction, xz))
#============================================================================
def dist(a,b):
    return sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
#============================================================================
def check_front(img):
    img_hsv = cv2.cvtColor(img , cv2.COLOR_BGR2HSV)
    img_mask = cv2.inRange(img_hsv , color_wall[0] , color_wall[1])
    conts , _ret = cv2.findContours(img_mask , cv2.RETR_TREE , cv2.CHAIN_APPROX_SIMPLE)

    if len(conts) > 0 :
        cont = sorted(conts , key=cv2.contourArea , reverse=True)[0]
        mohit = cv2.arcLength(cont , True)
        konj = cv2.approxPolyDP(cont , mohit * 0.01 , True)
        pts = []
        for k in konj: pts.append([k[0][0],k[0][1]])
        d = []
        for p in pts: d.append(dist(p , [0,127]))
        p = np.argmin(d)

        if pts[p][0] != 0 or pts[p][1] != 127 or pts[p+1][0] != 127 or pts[p+1][1] != 127:
            return False

    return True
#============================================================================
wall_last = {'front':False,'right':False,'left':False}
last_direction = move_direction
def wall_update():
    global wall
    global wall_last
    global last_direction
    global exception_first
    global dir_list

    if center or last_direction != move_direction:
        img = camera[0].getImage()
        img = np.array(np.frombuffer(img, np.uint8).reshape((camera[0].getHeight(), camera[0].getWidth(), 4)))


        img = camera[1].getImage()
        img = np.array(np.frombuffer(img, np.uint8).reshape((camera[1].getHeight(), camera[1].getWidth(), 4)))


        img = camera[2].getImage()
        img = np.array(np.frombuffer(img, np.uint8).reshape((camera[2].getHeight(), camera[2].getWidth(), 4)))

        if last_direction != move_direction:
            a = (directions[move_direction] - directions[last_direction])

            #left
            if a == 3:
                wall['right'] = wall['front']


            #right
            if a == 1:
                wall['right'] = False

            
            last_direction = move_direction



        else:
            wall['left'] = wall_last['left']
            wall['right'] = wall_last['right']

            dir_list = []
            d = directions[move_direction] + 2
            dir_list.append(list(directions.items())[d])

            if not wall['right']:
                d = directions[move_direction] + 1
                dir_list.append(list(directions.items())[d])

            if not wall['front']:
                d = directions[move_direction]
                dir_list.append(list(directions.items())[d])

            if not wall['left']:
                d = directions[move_direction] - 1
                dir_list.append(list(directions.items())[d])

            # debug(dir_list)

        # debug(wall)
        # debug(wall_last)
#============================================================================

while robot.step(timeStep) != -1:
    positioning()
    wall_update()
    move()
    cycle += 1

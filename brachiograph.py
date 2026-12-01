from machine import Pin,PWM,ADC,RTC
import math
from time import sleep

# Hardware constants
S1=PWM(Pin(0)) # Shoulder
S2=PWM(Pin(1)) # Elbow
S3=PWM(Pin(2)) # Wrist
P1=ADC(Pin(27)) # Left potentiometer
P2=ADC(Pin(26)) # and right
B1=Pin(22) # Up/down toggle
B2=Pin(13) # Reset to 0,0
B3=Pin(12) # Shutdown

for wave in (S1,S2,S3):
    wave.freq(50)

wristup=180 # Wrist constants
wristdown=70

def translate(angle:float) -> int:
    '''Translate an angle to the duty factor required to assume it.'''
    MIN=1638
    MAX=8192
    deg=(MAX-MIN)/180
    angle=max(0,min(180,angle))
    return int(angle*deg+MIN)

def move(servo:PWM,deg:int) -> None:
    '''Set a servo (arg1) to an angle of arg2 degrees.'''
    servo.duty_u16(translate(deg))
    return

def gettarget() -> list:
    '''Turn the potentiometers' positions into useable xy coordinartes by filtering out noise.'''
    raw=[]
    for servo in (P1,P2):
        raw.append(servo.read_u16())
    # TODO: Filter out noise to eliminate jitter. Min is 288, max is 65535.
    return raw

def callibration_setup(txt):
    with open(txt, "r+") as file:
        data = file.read()
        data = data.split()
        
        x = 0 # initalize variable for index
        elbow_angles = {} # initalize dict for elbow where key is desired angle and value is actual angle
        shoulder_angles = {} # initalize dict for elbow where key is desired angle and value is actual angle
        
        for i in data:
            if data[x] == "E": # if set of angles is from elbow calibration...
                elbow_angles[int(data[x+1])] = int(data[x+2]) # add following angles to dict where key is desired angle and value is actual angle
                x+=1
            elif data[x] == "S": # if set of angles is from shoulder calibration...
                shoulder_angles[int(data[x+1])] = int(data[x+2]) # add following angles to dict where key is desired angle and value is actual angle
                x+=1
            else: # ignores actual angles 
                x+=1
                pass
    return (elbow_angles, shoulder_angles)

def send_compensated_angle(joint, desired_angle):
    elbow_angles = callibration_setup("calibration_data_2.txt")[0] # ensures that dict of angles is in proper variable (index 0 = elbow angles); reads calibration data
    shoulder_angles = callibration_setup("calibration_data_2.txt")[1] # ensures that dict of angles is in proper variable (index 1 = shoulder angles); reads calibration data
    
    lower_key = abs((desired_angle // 10)*10) # division by 10 as a whole number will give lower key, since table is in 10 degree increments
    upper_key = lower_key + 10 # adding 10 to lower key will result in the next key, since 10 degree increments
    
    if joint == "e": # if joint used is elbow...
        keys = elbow_angles.keys() # initializes list to make seeing whether or not desired angle is a multitple of 10 easier
        if desired_angle in keys: # if desired angle is a multiple of 10, less math needed since error is just difference of desired and actual angles from dict
            error = desired_angle - elbow_angles[desired_angle]
            calibrated_angle = desired_angle + error
        else: # interpolation formula
            calibrated_angle = float(elbow_angles[lower_key]) + ((desired_angle - lower_key)*(float(elbow_angles[upper_key]) - float(elbow_angles[lower_key]))/(upper_key - lower_key))
    elif joint == "s": # if joint used is shoulder...
        keys = shoulder_angles.keys() # initializes list to make seeing whether or not desired angle is a multitple of 10 easier
        if desired_angle in keys: # if desired angle is a multiple of 10, less math needed since error is just difference of desired and actual angles from dict
            error = desired_angle - shoulder_angles[desired_angle]
            calibrated_angle = desired_angle + error
        else: # interpolation formula          
            calibrated_angle = float(shoulder_angles[lower_key]) + ((desired_angle - lower_key)*(float(shoulder_angles[upper_key]) - float(shoulder_angles[lower_key]))/(upper_key - lower_key))
    return calibrated_angle

def calc(target:list) -> list:
    '''Calculate the servo angles required the reach the target (arg1).'''
    # Inverse kinematics to be done here
    La = 155 # length from shoulder to elblow = 155 mm
    Lb = 155 # length from elbow to wrist = 155 mm
    
    end_position_x = float(target[0])
    end_position_y = float(target[1])
    
    shoulder_position = [-50.0, 139.5]
    
    end_position = math.sqrt(((shoulder_position[0] - end_position_x)**2.0) + (shoulder_position[1] - end_position_y)**2.0)
    xaxis_end_position = math.sqrt(((shoulder_position[0] - end_position_x)**2.0) + (end_position_y)**2.0)

    # For the following angles... b = elbow; a = shoulder; c = wrist; y = y-axis
    cos_angle_bac = (La**2 + end_position**2 - Lb**2) / (2 * La * end_position)   # Calculate the cosine of angle BAC using the cosine rule
    cos_angle_bac = max(-1.0, min(1.0, cos_angle_bac)) # Keep the cosine value between -1 and 1 to avoid math domain errors
    angle_bac = math.acos(cos_angle_bac) # Calculate angle BAC in radians
    
    sin_angle_acb = (La * math.sin(angle_bac)) / Lb ## Calculate angle ACB using the sine rule
    sin_angle_acb = max(-1.0, min(1.0, sin_angle_acb))
    angle_acb = math.asin(sin_angle_acb)  # b = elbow; a = shoulder; c = wrist
    
    cos_angle_yac = (shoulder_position[1]**2 + end_position**2 - xaxis_end_position**2) / (2 * shoulder_position[1] * end_position) # Calculate angle YAC using the cosine rule
    cos_angle_yac = max(-1.0, min(1.0, cos_angle_yac)) # Keep the cosine value between -1 and 1
    angle_yac = math.acos(cos_angle_yac) # Calculate angle YAC in radians
    
    alpha = -65 + math.degrees(angle_bac) + math.degrees(angle_yac) # alpha = angle for shoulder; -65 accounts for offset
    beta = -85 + math.degrees(angle_bac) + math.degrees(angle_acb) # beta = angle for elbow; -85 accounts for offset
    
    resulting_angles = [send_compensated_angle("s", alpha), send_compensated_angle("e", beta)]
    
    return (resulting_angles)

move(S3,wristup)
def toggle_wrist() -> None:
    '''Toggle the wrist (servo 3).'''
    duty=S3.duty_u16()
    if abs(duty-translate(wristup))<abs(duty-translate(wristdown)):
        move(S3,wristdown) # If up, move down
    else:
        move(S3,wristup)   # If down, move up
    sleep(0.2)
    return

def reset() -> None:
    '''Reset arm to 0,0.'''
    move(S2,0)
    move(S1,0)
    sleep(0.2)
    return

def shutdown() -> None:
    '''Reset, deinit PWMs and exit.'''
    reset()
    print("Shutting down.")
    S3.deinit()
    S2.deinit()
    S1.deinit()
    exit()

rtc=RTC()
def gettime() -> str:
    tuple=rtc.datetime()
    return f"{tuple[4]:02d}:{tuple[5]:02d}:{tuple[6]:02d}" # return only mm:ss:ms

log=[]
def writelog(msg:str) -> None:
    log.append(f"{gettime()}: {msg}")
    if len(log)>10: log.pop(0)

def printstatus(pots:list) -> None:
    '''Print readings of all hardware inputs.'''
    print("\x1b[2J\x1b[H",end="") # clear screen
    print(f"\nPotentiometers: x{pots[0]} y{pots[1]}\n\
Toggle btn:   {B1.value()}\n\
Reset btn:    {B2.value()}\n\
Shutdown btn: {B3.value()}")
    print("\n".join(log))
    return

while True:
    if int(B1.value())==1:
        writelog("Toggle signal detected")
        toggle_wrist()
    elif int(B2.value())==1:
        writelog("Reset signal detected")
        reset()
    elif int(B3.value())==1:
        writelog("Shutdown signal detected")
        shutdown()
    target=gettarget() # Potentiometer positions list is taken to form the coordinates of the target
    printstatus(target)
    reqangles=calc(target)
    move(S1,reqangles[0]) # Move the arm to its target
    move(S2,reqangles[1])

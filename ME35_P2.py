import RPi.GPIO as GPIO
import time
import curses


# Assign GPIO pin numbers to variables

LED = 31
s0 = 13
s1 = 15
s2 = 16
s3 = 18
sig = 22 #labeled "out" on your board
cycles = 50
TopStep_Blue = 40
TopStep_Brown = 38
TopStep_Purple = 32
TopStep_Orange = 36

BottomStep_Red = 12 
BottonStep_Brown = 26
BottomStep_Yellow = 24
BottomStep_Green = 29

current_step = 3
bottom_current_step = 3
bottom_current_step_bwd = 3

# Setup GPIO and pins
GPIO.setmode(GPIO.BOARD)
GPIO.setup(s0, GPIO.OUT)
GPIO.setup(s1, GPIO.OUT)
GPIO.setup(s2, GPIO.OUT)
GPIO.setup(s3, GPIO.OUT)
GPIO.setup(LED, GPIO.OUT)
GPIO.setup(sig, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)

# Set frequency scaling
GPIO.output(s0, GPIO.HIGH)
GPIO.output(s1, GPIO.LOW)
GPIO.output(LED, GPIO.HIGH)

# Set the GPIO pins as output for top stepper motor
GPIO.setup(TopStep_Blue, GPIO.OUT)
GPIO.setup(TopStep_Brown, GPIO.OUT)
GPIO.setup(TopStep_Purple, GPIO.OUT)
GPIO.setup(TopStep_Orange, GPIO.OUT)

# Set initial state of pins to low
GPIO.output(TopStep_Blue,GPIO.LOW)
GPIO.output(TopStep_Brown,GPIO.LOW)
GPIO.output(TopStep_Purple,GPIO.LOW)
GPIO.output(TopStep_Orange,GPIO.LOW)

# Set the GPIO pins as output for bottom motor
GPIO.setup(BottomStep_Red, GPIO.OUT)
GPIO.setup(BottonStep_Brown, GPIO.OUT)
GPIO.setup(BottomStep_Yellow, GPIO.OUT)
GPIO.setup(BottomStep_Green, GPIO.OUT)

# Set initial state of bottom pins to low
GPIO.output(BottomStep_Red,GPIO.LOW)
GPIO.output(BottonStep_Brown,GPIO.LOW)
GPIO.output(BottomStep_Yellow,GPIO.LOW)
GPIO.output(BottomStep_Green,GPIO.LOW)


# Sets delay between steps
step_delay = 0.01

def moveTopStepperBy(num_steps):
    # Try-Except block asks program to complete try tasks until keyboard interrupt (CNTL-C)
    global current_step
    while True:   
        for x in range(num_steps):
            if current_step == 0:
                GPIO.output(TopStep_Blue,GPIO.HIGH)
                GPIO.output(TopStep_Brown,GPIO.LOW)
                GPIO.output(TopStep_Purple,GPIO.HIGH)
                GPIO.output(TopStep_Orange,GPIO.LOW)
                time.sleep(step_delay)
                #print("step 0")
            elif current_step == 1:
                GPIO.output(TopStep_Blue,GPIO.LOW)
                GPIO.output(TopStep_Brown,GPIO.HIGH)
                GPIO.output(TopStep_Purple,GPIO.HIGH)
                GPIO.output(TopStep_Orange,GPIO.LOW)
                time.sleep(step_delay)
                #print("step 1")
            elif current_step == 2:
                GPIO.output(TopStep_Blue,GPIO.LOW)
                GPIO.output(TopStep_Brown,GPIO.LOW)
                GPIO.output(TopStep_Purple,GPIO.HIGH)
                GPIO.output(TopStep_Orange,GPIO.HIGH)
                time.sleep(step_delay)
                #print("step 2")
            elif current_step == 3:
                GPIO.output(TopStep_Blue,GPIO.HIGH)
                GPIO.output(TopStep_Brown,GPIO.LOW)
                GPIO.output(TopStep_Purple,GPIO.LOW)
                GPIO.output(TopStep_Orange,GPIO.HIGH)
                time.sleep(step_delay)
            if current_step == 0:
                current_step = 3
                continue 
            current_step = current_step - 1
        break


def moveBottomStepperBy(num_steps):
    global bottom_current_step

    A1 = BottomStep_Green
    A2 = BottomStep_Yellow
    B1 = BottomStep_Red
    B2 = BottonStep_Brown
    for x in range(num_steps):

        if bottom_current_step == 0:
            GPIO.output(A1,GPIO.HIGH)
            GPIO.output(A2,GPIO.LOW)
            GPIO.output(B1,GPIO.HIGH)
            GPIO.output(B2,GPIO.LOW)
            time.sleep(step_delay)

        elif bottom_current_step == 1:
            GPIO.output(A1,GPIO.LOW)
            GPIO.output(A2,GPIO.HIGH)
            GPIO.output(B1,GPIO.HIGH)
            GPIO.output(B2,GPIO.LOW)
            time.sleep(step_delay)

        elif bottom_current_step == 2:
            GPIO.output(A1,GPIO.LOW)
            GPIO.output(A2,GPIO.LOW)
            GPIO.output(B1,GPIO.HIGH)
            GPIO.output(B2,GPIO.HIGH)
            time.sleep(step_delay)

        elif bottom_current_step == 3:
            GPIO.output(A1,GPIO.HIGH)
            GPIO.output(A2,GPIO.LOW)
            GPIO.output(B1,GPIO.LOW)
            GPIO.output(B2,GPIO.HIGH)
            time.sleep(step_delay)

        bottom_current_step = (bottom_current_step + 1) % 4


def moveBottomStepperBackward(num_steps):
    global bottom_current_step_bwd

    A1 = BottomStep_Red
    A2 = BottonStep_Brown
    B1 = BottomStep_Yellow
    B2 = BottomStep_Green

    for x in range(num_steps):

        if bottom_current_step_bwd == 0:
            GPIO.output(A1,GPIO.HIGH)
            GPIO.output(A2,GPIO.LOW)
            GPIO.output(B1,GPIO.HIGH)
            GPIO.output(B2,GPIO.LOW)
            time.sleep(step_delay)

        elif bottom_current_step_bwd == 1:
            GPIO.output(A1,GPIO.LOW)
            GPIO.output(A2,GPIO.HIGH)
            GPIO.output(B1,GPIO.HIGH)
            GPIO.output(B2,GPIO.LOW)
            time.sleep(step_delay)

        elif bottom_current_step_bwd == 2:
            GPIO.output(A1,GPIO.LOW)
            GPIO.output(A2,GPIO.LOW)
            GPIO.output(B1,GPIO.HIGH)
            GPIO.output(B2,GPIO.HIGH)
            time.sleep(step_delay)

        elif bottom_current_step_bwd == 3:
            GPIO.output(A1,GPIO.HIGH)
            GPIO.output(A2,GPIO.LOW)
            GPIO.output(B1,GPIO.LOW)
            GPIO.output(B2,GPIO.HIGH)
            time.sleep(step_delay)

        bottom_current_step_bwd = (bottom_current_step_bwd - 1) % 4

def colorDetect():
    sleep_amount = 0.005
    sumRed = 0
    sumBlue = 0
    sumGreen = 0
    for i in range(10):    
        # Detect red values
        GPIO.output(s2, GPIO.LOW)
        GPIO.output(s3, GPIO.LOW)
        time.sleep(sleep_amount)
        start_time = time.time()
        for count in range(cycles):
            GPIO.wait_for_edge(sig, GPIO.FALLING)
        duration = time.time() - start_time
        red = cycles / duration
        sumRed = sumRed + red

        # Detect blue values
        GPIO.output(s2, GPIO.LOW)
        GPIO.output(s3, GPIO.HIGH)
        time.sleep(sleep_amount)
        start_time = time.time()
        for count in range(cycles):
            GPIO.wait_for_edge(sig, GPIO.FALLING)
        duration = time.time() - start_time
        blue = cycles / duration
        sumBlue = sumBlue + blue

        # Detect green values
        GPIO.output(s2, GPIO.HIGH)
        GPIO.output(s3, GPIO.HIGH)
        time.sleep(sleep_amount)
        start_time = time.time()
        for count in range(cycles):
            GPIO.wait_for_edge(sig, GPIO.FALLING)
        duration = time.time() - start_time
        green = cycles / duration
        sumGreen = sumGreen + green
    averageRed = sumRed/10
    averageBlue = sumBlue/10
    averageGreen = sumGreen/10
    print("red value - ", averageRed)
    print("blue value - ", averageBlue)nt("green value - ", averageGreen)
    colorList = [averageRed, averageBlue, averageGreen]
    return colorList

def findVectorDistance(refVector, testVector):
    distance = ((refVector[0]-testVector[0])**2 + (refVector[1]-testVector[1])**2 + (refVector[2]-testVector[2])**2)**0.5
    return distance


def determineColor(distanceVector):
    minDistance = min(distanceVector)
    colorIndex = distanceVector.index(minDistance)
    identifiedColor = ""
    if colorIndex == 0:
        print("Color Detected: RED")
        identifiedColor = "RED"
    elif colorIndex == 1:
        print("Color Detected: BLUE")
        identifiedColor = "BLUE"
    elif colorIndex == 2:
        print("Color Detected: GREEN")
        identifiedColor = "GREEN"   
    elif colorIndex == 3:
        print("Color Detected: YELLOW")
        identifiedColor = "YELLOW"
    else:
        print("Color Detected: UNKNOWN")
        identifiedColor = "UNKNOWN"
    return identifiedColo

def rotateSlideToColor(identifiedColor):
    stepCount = 0
    if identifiedColor == "RED":
        stepCount = 0
    elif identifiedColor == "BLUE":
        stepCount = 20
    elif identifiedColor == "GREEN":
        stepCount = 40
    elif identifiedColor == "YELLOW":
        stepCount = 60  # Example value; adjust as needed
    else:
        print("No valid color identified; not moving slide.")
    moveBottomStepperBy(stepCount)
    time.sleep(1)  # Pause to allow slide to settle
    return stepCount


try:

    #calibrate top stepper 
    quarter = 50
   
    input("Calibrate red - press any key when ready")
    moveTopStepperBy(quarter)
    # The rest of your script will execute after Enter is pressed.
    print("Continuing with the program...")
    redRef = colorDetect()

    #blue detect
    moveTopStepperBy(quarter*3)
    input("Calibrate blue - press any key when ready")
    moveTopStepperBy(quarter)
    blueRef = colorDetect()

    #green detect
    moveTopStepperBy(quarter*3)
    input("Calibrate green - press any key when ready")
    moveTopStepperBy(quarter)
    greenRef = colorDetect()

    #yellow detect
    moveTopStepperBy(quarter*3)
    input("Calibrate yellow - press any key when ready")
    moveTopStepperBy(quarter)   
    yellowRef = colorDetect()

    #base no color detect
    moveTopStepperBy(quarter*3)
    input("Calibrate nothing - just light - press any key when ready. Program will start after")
    nothingRef = colorDetect()
    input("program beginning now... ready? press any key")
    
    
    # main loop
    for i in range(10): 

        #rotate to color detection position
        moveTopStepperBy(quarter)

        #check color   
        testColor = colorDetect()
        distanceRed = findVectorDistance(redRef, testColor)
        distanceBlue = findVectorDistance(blueRef, testColor)
        distanceGreen = findVectorDistance(greenRef, testColor)
        distanceYellow = findVectorDistance(yellowRef, testColor)
        distanceNothing = findVectorDistance(nothingRef, testColor)
        distanceVector = [distanceRed, distanceBlue, distanceGreen, distanceYellow, distanceNothing]
        identifiedColor = determineColor(distanceVector)
        time.sleep(0.1)

        #rotate to drop position
    
        backnum = rotateSlideToColor(identifiedColor)
        moveTopStepperBy(quarter*2) 
        time.sleep(0.75)
        moveBottomStepperBackward(backnum)
        
        #rotate slide based on identified color

        #return to start position
        moveTopStepperBy(quarter) 

except KeyboardInterrupt:
    print("\nExiting Program")
finally:
    GPIO.cleanup()

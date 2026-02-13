import RPi.GPIO as GPIO
import time

center_sensor = 31
sensor_right_1 = 29
sensor_right_2 = 11
sensor_left_1 = 36
sensor_left_2 = 37

ena = 32
in1 = 13
in2 = 15
in3 = 16
in4 = 18
enb = 33


GPIO.setmode(GPIO.BOARD)

GPIO.setup(center_sensor, GPIO.IN)
GPIO.setup(sensor_right_1, GPIO.IN)
GPIO.setup(sensor_right_2, GPIO.IN)
GPIO.setup(sensor_left_1, GPIO.IN)
GPIO.setup(sensor_left_2, GPIO.IN)

GPIO.setup(ena, GPIO.OUT)
GPIO.setup(in1, GPIO.OUT)
GPIO.setup(in2, GPIO.OUT)
GPIO.setup(enb, GPIO.OUT)
GPIO.setup(in3, GPIO.OUT)
GPIO.setup(in4, GPIO.OUT)

# Set all pins low to start to prevent rotation on run
GPIO.output(ena, GPIO.LOW)
GPIO.output(enb, GPIO.LOW)

GPIO.output(in1, GPIO.LOW)
GPIO.output(in2, GPIO.LOW)
GPIO.output(in3, GPIO.LOW)
GPIO.output(in4, GPIO.LOW)

# Create PWM instance on enable pin A at 50 Hz
motor1 = GPIO.PWM(ena, 50)
motor2 = GPIO.PWM(enb, 50)

try:
    motorCycle = 21
    # Set in1 high for counter-clockwise rotation
    GPIO.output(in1, GPIO.HIGH)
    GPIO.output(in2, GPIO.LOW)
    GPIO.output(in3, GPIO.LOW)
    GPIO.output(in4, GPIO.HIGH)

    motor1.start(motorCycle)
    motor2.start(motorCycle)
    time.sleep(0.1)
    error_old = 0 
    error_curr = 0
    error_der = 0
    kp = 7
    kd = 0.1
    ki = 0
    left_cmd = motorCycle
    right_cmd = motorCycle
    dampConstant = 1.0

    while True:
        ##sensor readings
        center_read = GPIO.input(center_sensor)
        right_1_read = GPIO.input(sensor_right_1)
        right_2_read = GPIO.input(sensor_right_2)
        left_1_read = GPIO.input(sensor_left_1)
        left_2_read = GPIO.input(sensor_left_2)

        error_old = error_curr

        error_curr = (right_2_read * 3.0) + (right_1_read * 1) - (left_1_read * 1) - (left_2_read * 3.0)
        error_der = (error_curr - error_old) / 0.05
        # #max error
        # max_der = (motorCycle-3*kp)/kd
        # if error_der >= max_der:
        #     error_der = max_der*0.99
        print("Error", error_curr, "Der", error_der, "Speed: ", motorCycle + (kp * error_curr), motorCycle - (kp * error_curr))
        if(abs(error_curr) > 1):
            dampConstant = 1.0
        
        if center_read == 0 and (left_1_read+ left_2_read + right_1_read + right_2_read == 0):
            print("Off black line. Errors are: ", error_old, error_curr, error_der)
            motor1.ChangeDutyCycle(motorCycle/4)
            motor2.ChangeDutyCycle(motorCycle/4)  
            error_curr = error_old
            time.sleep(0.05)
            motor1.ChangeDutyCycle(left_cmd)
            motor2.ChangeDutyCycle(right_cmd)
            time.sleep(0.05) 
            left_cmd  = (motorCycle + kp*error_curr + kd*error_der)/dampConstant
            right_cmd = (motorCycle - kp*error_curr - kd*error_der)/dampConstant
            continue
            

        left_cmd  = (motorCycle + kp*error_curr + kd*error_der)/dampConstant
        right_cmd = (motorCycle - kp*error_curr - kd*error_der)/dampConstant
        dampConstant = 1
        # Clamp between 0 and motorCycle
        left_cmd  = max(0, min(motorCycle*2, left_cmd))
        right_cmd = max(0, min(motorCycle*2, right_cmd))

        motor1.ChangeDutyCycle(left_cmd)
        motor2.ChangeDutyCycle(right_cmd)  
        time.sleep(0.05)


      
           
except KeyboardInterrupt:
    GPIO.cleanup()
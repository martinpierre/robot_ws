import time
import busio
from board import SCL, SDA
from adafruit_pca9685 import PCA9685
import RPi.GPIO as GPIO

# Initialisation I2C et PCA9685
i2c_bus = busio.I2C(SCL, SDA)
pwm = PCA9685(i2c_bus)

move_speed = 0x7FFF  # Demi-vitesse (sur max 0xFFFF)
pwm.frequency = 60

# Configuration GPIO
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

# Broches moteurs L298N
IN1_FRONT = 23  # AVANT Droit
IN2_FRONT = 24
IN3_FRONT = 27  # AVANT Gauche
IN4_FRONT = 22
ENA_FRONT = 0   # PCA9685 Canal 0
ENB_FRONT = 1   # PCA9685 Canal 1

IN1_REAR = 21   # ARRIÈRE Droit
IN2_REAR = 20
IN3_REAR = 16   # ARRIÈRE Gauche
IN4_REAR = 12
ENA_REAR = 2    # PCA9685 Canal 2
ENB_REAR = 3    # PCA9685 Canal 3

# Setup des broches en sortie
GPIO.setup(IN1_FRONT, GPIO.OUT)
GPIO.setup(IN2_FRONT, GPIO.OUT)
GPIO.setup(IN3_FRONT, GPIO.OUT)
GPIO.setup(IN4_FRONT, GPIO.OUT)
GPIO.setup(IN1_REAR, GPIO.OUT)
GPIO.setup(IN2_REAR, GPIO.OUT)
GPIO.setup(IN3_REAR, GPIO.OUT)
GPIO.setup(IN4_REAR, GPIO.OUT)

def changespeed(speed):
    pwm.channels[ENA_FRONT].duty_cycle = speed
    pwm.channels[ENB_FRONT].duty_cycle = speed
    pwm.channels[ENA_REAR].duty_cycle = speed
    pwm.channels[ENB_REAR].duty_cycle = speed

def stop_car():
    GPIO.output(IN1_FRONT, GPIO.LOW)
    GPIO.output(IN2_FRONT, GPIO.LOW)
    GPIO.output(IN3_FRONT, GPIO.LOW)
    GPIO.output(IN4_FRONT, GPIO.LOW)
    GPIO.output(IN1_REAR, GPIO.LOW)
    GPIO.output(IN2_REAR, GPIO.LOW)
    GPIO.output(IN3_REAR, GPIO.LOW)
    GPIO.output(IN4_REAR, GPIO.LOW)
    changespeed(0)

# Mouvements unitaires des roues
def rr_ahead():
    GPIO.output(IN1_REAR, GPIO.HIGH)
    GPIO.output(IN2_REAR, GPIO.LOW)

def rr_back():
    GPIO.output(IN1_REAR, GPIO.LOW)
    GPIO.output(IN2_REAR, GPIO.HIGH)

def rl_ahead():
    GPIO.output(IN3_REAR, GPIO.HIGH)
    GPIO.output(IN4_REAR, GPIO.LOW)

def rl_back():
    GPIO.output(IN3_REAR, GPIO.LOW)
    GPIO.output(IN4_REAR, GPIO.HIGH)

def fr_ahead():
    GPIO.output(IN1_FRONT, GPIO.HIGH)
    GPIO.output(IN2_FRONT, GPIO.LOW)

def fr_back():
    GPIO.output(IN1_FRONT, GPIO.LOW)
    GPIO.output(IN2_FRONT, GPIO.HIGH)

def fl_ahead():
    GPIO.output(IN3_FRONT, GPIO.HIGH)
    GPIO.output(IN4_FRONT, GPIO.LOW)

def fl_back():
    GPIO.output(IN3_FRONT, GPIO.LOW)
    GPIO.output(IN4_FRONT, GPIO.HIGH)

# Mouvements globaux
def go_ahead(speed):
    rl_ahead()
    rr_ahead()
    fl_ahead()
    fr_ahead()
    changespeed(speed)

def go_back(speed):
    rr_back()
    rl_back()
    fr_back()
    fl_back()
    changespeed(speed)

def turn_right(speed):
    rl_ahead()
    rr_back()
    fl_ahead()
    fr_back()
    changespeed(speed)

def turn_left(speed):
    rr_ahead()
    rl_back()
    fr_ahead()
    fl_back()
    changespeed(speed)

def shift_left(speed):
    fr_ahead()
    rr_back()
    rl_ahead()
    fl_back()
    changespeed(speed)

def shift_right(speed):
    fr_back()
    rr_ahead()
    rl_back()
    fl_ahead()
    changespeed(speed)

def upper_right(speed):
    rr_ahead()
    fl_ahead()
    changespeed(speed)

def lower_left(speed):
    rr_back()
    fl_back()
    changespeed(speed)

def upper_left(speed):
    fr_ahead()
    rl_ahead()
    changespeed(speed)

def lower_right(speed):
    fr_back()
    rl_back()
    changespeed(speed)

# Séquence de test (exécutée uniquement lors du lancement direct)
if __name__ == '__main__':
    try:
        print('ahead...')
        go_ahead(move_speed)
        time.sleep(1)
        stop_car()
        time.sleep(0.5)

        print('backward...')
        go_back(move_speed)
        time.sleep(1)
        stop_car()
        time.sleep(0.5)

        shift_left(move_speed)
        time.sleep(1)
        stop_car()
        time.sleep(0.5)

        shift_right(move_speed)
        time.sleep(1)
        stop_car()
        time.sleep(0.5)

        upper_left(move_speed)
        time.sleep(1)
        stop_car()
        time.sleep(0.5)

        lower_right(move_speed)
        time.sleep(1)
        stop_car()
        time.sleep(0.5)

        upper_right(move_speed)
        time.sleep(1)
        stop_car()
        time.sleep(0.5)

        lower_left(move_speed)
        time.sleep(1)
        stop_car()
        time.sleep(0.5)

        turn_left(move_speed)
        time.sleep(1)
        stop_car()

        turn_right(move_speed)
        time.sleep(1)
        stop_car()

    finally:
        GPIO.cleanup()
        print('Test terminé.')

COMMANDS = {
    'go_ahead': go_ahead,
    'go_back': go_back,
    'turn_left': turn_left,
    'turn_right': turn_right,
    'shift_left': shift_left,
    'shift_right': shift_right,
    'upper_left': upper_left,
    'upper_right': upper_right,
    'lower_left': lower_left,
    'lower_right': lower_right,
    'stop': lambda speed: stop_car(),
}


# ===== Ajout pour ROS 2 : commande roue par roue (à coller à la fin de ton fichier) =====
def _wheel(in_a, in_b, channel, v):
    """v dans [-1, 1] : signe = sens, valeur absolue = rapport cyclique PWM."""
    v = max(-1.0, min(1.0, v))
    if v > 0:
        GPIO.output(in_a, GPIO.HIGH)
        GPIO.output(in_b, GPIO.LOW)
    elif v < 0:
        GPIO.output(in_a, GPIO.LOW)
        GPIO.output(in_b, GPIO.HIGH)
    else:
        GPIO.output(in_a, GPIO.LOW)
        GPIO.output(in_b, GPIO.LOW)
    pwm.channels[channel].duty_cycle = int(abs(v) * 0xFFFF)


def drive_wheels(fl, fr, rl, rr):
    """Vitesse de chaque roue, dans [-1, 1] (positif = vers l'avant)."""
    _wheel(IN3_FRONT, IN4_FRONT, ENB_FRONT, fl)   # avant gauche
    _wheel(IN1_FRONT, IN2_FRONT, ENA_FRONT, fr)   # avant droit
    _wheel(IN3_REAR, IN4_REAR, ENB_REAR, rl)      # arrière gauche
    _wheel(IN1_REAR, IN2_REAR, ENA_REAR, rr)      # arrière droit

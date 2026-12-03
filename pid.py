#!/usr/bin/env python3
from ev3dev.ev3 import *
import time
silnikP= LargeMotor('outA')
silnikL= LargeMotor('outB')
color=ColorSensor('in1')
color.mode = "COL-REFLECT"
kp = 0.4
ki = 0.00
kd = 1.2
cel = 50

calka = 0
poprzedni_blad =0

def clamp(v, min_v=-100, max_v =100):
	return max(min_v, min(v, max_v))


while True :
	color.mode = "COL-COLOR"
	kolor = color.value()
	if kolor == 5:
		break
	color.mode = "COL-REFLECT"
	blad = cel - color.value()
	calka+=blad
	pochodna = blad-poprzedni_blad
	u = (kp* blad) + (ki* calka) + (kd * pochodna)
	poprzedni_blad = blad
	speed_L = int(clamp(25+u))
	speed_R = int(clamp(25-u))
	silnikL.run_direct(duty_cycle_sp = speed_L)
	silnikP.run_direct(duty_cycle_sp = speed_R)
	time.sleep(0.01)

#!/usr/bin/env python3
from ev3dev.ev3 import *

print("Siema")

silnikP = LargeMotor('outD')
silnikL = LargeMotor('outB')
cz=ColorSensor('in3')
cz.mode='COL-COLOR'
kolor = cz.value()
while cz.value()!=5:
	kolor = cz.value()
	print(kolor)

	if kolor==1:
		silnikL.run_direct(duty_cycle_sp = 30)
		silnikP.run_direct(duty_cycle_sp = 15)
	elif kolor != 1:
		silnikL.run_direct(duty_cycle_sp = 15)
		silnikP.run_direct(duty_cycle_sp = 30)


silnikL.stop(stop_action='brake')
silnikP.stop(stop_action='brake')
sys.exit()

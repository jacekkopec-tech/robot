#!/usr/bin/env python3
from ev3dev.ev3 import *
import math
#move tank #move steering


class Robot:
	def __init__(self,silnikL,silnikP, promien= 2.8, rozstaw= 11.8):
			self.silnikL = silnikL
			self.silnikP = silnikP
			self.r = promien
			self.l = rozstaw
			self.x = 0
			self.y = 0
			self.phi = 0

			self.current_angle_left = self.silnikL.motor.angle()
			self.current_angle_right = self.silnikP.motor.angle()

			self.previous_angle_left = 0
			self.previous_angle_right = 0

	def reset_encoders():
		self.silnikL.reset_angle(0)
		self.silnikP.reset_angle(0)

	
	def go_to_goal(target_x,target_y):
		return 

	def update_odometry():
		self.previous_angle_left = self.current_angle_left 
		self.previous_angle_right = self.current_angle_right
		self.current_angle_left = self.silnikL.motor.angle()
		self.current_angle_right = self.silnikP.motor.angle()
		# w razie jakby byly takie same break?
		delta_phi_left = (current_angle_left - previous_angle_left) * ( math.pi() / 180 )
		delta_phi_right = (current_angle_right - previous_angle_right) * ( math.pi() / 180 )

		dsl = self.r*delta_phi_left #przyrost
		dsr = self.r*delta_phi_right

		ds = (dsp - dsl)/2
		dsphi = (dsp - dsl)/self.l

		self.x = self.x +  (ds*math.cos(self.phi))
		self.y = self.y + (ds*math.sin(self.phi))
		self.phi =  self.phi + dsphi


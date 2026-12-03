#!/usr/bin/env
from ev3dev.ev3 import *
c = ColorSensor('in3')
c.mode = ColorSensor.MODE_COL_REFLECT

#!/usr/bin/env python3
from ev3dev.ev3 import *
from ev3dev2.motor import *
import math
import time
from robot_pid import pid


class Robot:
    def __init__(self, silnikL=OUTPUT_B, silnikP=OUTPUT_C, promien=2.8, rozstaw=11.8):
        # wersja stretch czyli MoveTank
        self.tank = MoveTank(silnikL, silnikP)
        self.silnikL = self.tank.left_motor
        self.silnikP = self.tank.right_motor

        # parametry robota 
        self.R = promien
        self.L = rozstaw
        self.N = 360.0  # liczba impulsów (stopni) na jeden pelny obrot ko;a EV3

        # pozycja i orientacja początkowa: (0, 0), phi = 0
        self.x = 0.0
        self.y = 0.0
        self.phi = 0.0

        # nastawy regulatora PID 
        self.kp = 25.0
        self.ki = 0.0
        self.kd = 0.0

        self.reset_encoders()

    def reset_encoders(self):
        self.silnikL.reset()
        self.silnikP.reset()
        self.n_left = 0.0
        self.n_right = 0.0

    def update_odometry(self):
        # zapisujemy poprzedni stan impulsów n
        prev_n_left = self.n_left
        prev_n_right = self.n_right

        # odczytujemy bieżący stan impulsów n'
        self.n_left = self.silnikL.position
        self.n_right = self.silnikP.position

        # przyrost impulsów: delta_n = n' - n
        dn_left = self.n_left - prev_n_left
        dn_right = self.n_right - prev_n_right

        # droga kol ze wzoru z instrukcji
        Dl = (2.0 * math.pi * self.R * dn_left) / self.N
        Dr = (2.0 * math.pi * self.R * dn_right) / self.N

        # droga srodka robota Dc
        Dc = (Dr + Dl) / 2.0

        # model robota unicycle w czasie dyskretnym
        self.x = self.x + (Dc * math.cos(self.phi))
        self.y = self.y + (Dc * math.sin(self.phi))
        self.phi = self.phi + ( (Dr - Dl) / self.L)

        # normalizacja kata phi do [-pi, pi]
        self.phi = math.atan2(math.sin(self.phi), math.cos(self.phi))

    def run(self, v, omega):
        # ograniczenie v oraz omega do [-100, 100]
        v = max(-100.0, min(100.0, float(v)))
        omega = max(-50.0, min(50.0, float(omega)))

        # wzory z modelu hybrydowego (unicycle + roznicowy) z instrukcji
        # skala katowa przeliczona tak aby v i omega miescily sie w sterowaniu silnikow
        omega_rad = omega * 0.1
        vr = (2.0 * v + omega_rad * self.L) / (2.0 * self.R)
        vl = (2.0 * v - omega_rad * self.L) / (2.0 * self.R)

        #v szybkosc robota [-100, 100] dla MoveTank
        max_v = max(abs(vr), abs(vl))
        if max_v > 100.0:
            vr = vr * 100.0 / max_v
            vl = vl * 100.0 / max_v

        self.tank.on(SpeedPercent(vl), SpeedPercent(vr))

    def stop(self):
        self.tank.off()

    def go_to_goal(self, goal):
        xg = goal[0]
        yg = goal[1]

        calka = 0.0
        poprzedni_blad = 0.0
        poprzedni_czas = time.time()

        while True:
            teraz = time.time()
            dt = teraz - poprzedni_czas
            if dt < 0.01:
                continue
            poprzedni_czas = teraz

            #obliczenie aktualnej pozycji (x, y, phi)
            self.update_odometry()
		
            #sprawdzenie odleoglosci od celu (do 3 cm)
            odleglosc = math.sqrt((xg - self.x) ** 2 + (yg - self.y) ** 2)
            if odleglosc < 3.0:
                break

            #wzory z instrukcji na kat do celu psi oraz uchyb epsilon
            psi = math.atan2(yg - self.y, xg - self.x)
            epsilon = psi - self.phi
            epsilon = math.atan2(math.sin(epsilon), math.cos(epsilon))

            # wywolanie funkcji PID: omega = PID(epsilon)
            omega, calka, poprzedni_blad = pid(
                epsilon, calka, poprzedni_blad, dt, self.kp, self.ki, self.kd
            )

            # zadanie ruchu robota (zwolnienie na ostrym zakrecie)
            if abs(epsilon) > 0.5:
                v = 15.0
            else:
                v = 80.0

            self.run(v, omega);print(self.x, self.y,self.phi, v, omega)


robot = Robot(silnikL=OUTPUT_A, silnikP=OUTPUT_D, promien=2.8, rozstaw=11.8)

# lista punktow
waypoints = [[200, 0], [125, 100], [125, 200]]

start_time = time.time()

for goal in waypoints:
    robot.go_to_goal(goal)

robot.stop()

elapsed_time = round(time.time() - start_time, 2)



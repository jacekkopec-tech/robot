def pid(blad, calka, poprzedni_blad, dt, kp=35.0, ki=0.0, kd=0.0):
    P = kp * blad
    calka = calka + blad * dt
    I = ki * calka
    pochodna = (blad - poprzedni_blad) / dt
    D = kd * pochodna
    omega = P + I + D
    omega = max(-100.0, min(100.0, omega))
    return omega, calka, blad

"""PSM - Robot typu line follower: rozwiazanie zadania 4.

Regulator PID sledzacy linie trzema czujnikami L/C/R, profil predkosci,
zwalnianie i zatrzymanie przed przeszkoda (HC-SR04) oraz poszukiwanie
zgubionej linii. Wszystkie nastawy sa w slowniku CFG.

Przed uruchomieniem:
  * uzupelnij drive() zgodnie z wynikami zadania 1 (tu: 1/0 = do przodu),
  * wpisz WHITE i BLACK - wyniki pomiarow z zadania 2,
  * zacznij od CFG['use_distance'] = False i KI = KD = 0 (strojenie P).
"""
from machine import Pin, PWM, ADC, time_pulse_us
import utime
from utime import ticks_ms, ticks_diff, ticks_add

# ================================================================
# Nastawy - wszystkie w jednym miejscu
# ================================================================
CFG = {
    'direction': 1,          # 1 lub -1 (zadanie 1)
    # predkosc bazowa i profil predkosci: b = b0 * (1 - a*|e|^beta)
    'b0': 42000,             # nominalne wypelnienie PWM
    'a': 0.65,               # stopien zwalniania na zakretach (0..1)
    'beta': 1.7,             # ksztalt zaleznosci od |e|
    'boost': 1.05,           # dodatkowe przyspieszenie na prostej
    'boost_e': 0.08,         # |e| ponizej tej wartosci = prosta
    # PID
    'KP': 0.7,
    'KI': 0.0,               # zwykle 0 lub bardzo male
    'KD': 0.2,
    'S_max': 5.0,            # anti-windup: |S| <= S_max
    # korekta wzgledna c = clip(g*u, -c_max, c_max)
    'g': 1.0,
    'c_max': 0.85,
    'gamma': 1.0,            # c = sgn(u)|u|^gamma (1 = liniowo)
    # czujniki linii
    'alpha': 0.45,           # wygladzanie wykladnicze odczytow
    'line_min': 0.35,        # s_L + s_C + s_R ponizej -> brak linii
    # przeszkody
    'use_distance': True,    # przy strojeniu PID ustaw False
    'd_stop': 20.0,          # [cm] zatrzymanie
    'd_slow': 30.0,          # [cm] poczatek zwalniania
    'd_resume': 25.0,        # [cm] wznowienie jazdy po zatrzymaniu
    'dist_period_ms': 100,   # okres pomiaru odleglosci
    'dist_max_age_ms': 300,  # starszy pomiar = nieprawidlowy
    # poszukiwanie zgubionej linii (czas od utraty linii)
    'arc1_ms': 300,          # lagodny luk
    'arc2_ms': 1200,         # ciasniejszy luk
    'spin_ms': 1500,         # obrot w miejscu (po arc2_ms)
    'search_b': 26000,       # predkosc bazowa podczas szukania
    'arc1_c': 0.45,          # korekta lagodnego luku
    'arc2_c': 0.85,          # korekta ciasniejszego luku
    'spin_pwm': 28000,       # PWM kol przy obrocie w miejscu
    # petla
    'loop_ms': 8,            # okres petli glownej
}

# ----------------------------------------------------------------
# KALIBRACJA - wpisz wyniki pomiarow z zadania 2 (read_u16) w kolejnosci L, C, R
WHITE = (0, 0, 0)    # biale tlo (W)
BLACK = (0, 0, 0)    # czarna linia (B)
# ----------------------------------------------------------------

# ================================================================
# Silniki (zadanie 1)
# ================================================================
# Right motor
ENA = PWM(Pin(21))
IN1 = Pin(20, Pin.OUT, value=0)
IN2 = Pin(19, Pin.OUT, value=0)
# Left motor
ENB = PWM(Pin(16))
IN3 = Pin(18, Pin.OUT, value=0)
IN4 = Pin(17, Pin.OUT, value=0)
ENA.freq(1000)
ENB.freq(1000)
ENA.duty_u16(0)
ENB.duty_u16(0)


def stop():
    ENA.duty_u16(0)
    ENB.duty_u16(0)
    IN1.value(0)
    IN2.value(0)
    IN3.value(0)
    IN4.value(0)


def drive(left, right, direction, t=0):
    left = direction * left
    right = direction * right
    # Disable PWM before changing direction
    ENA.duty_u16(0)
    ENB.duty_u16(0)
    if right >= 0:
        IN1.value(1)   # forward
        IN2.value(0)
    else:
        IN1.value(0)   # backwards
        IN2.value(1)
    if left >= 0:
        IN3.value(1)   # forward
        IN4.value(0)
    else:
        IN3.value(0)   # backwards
        IN4.value(1)
    # Set motor speeds in range 0..65535
    ENA.duty_u16(min(65535, abs(int(right))))
    ENB.duty_u16(min(65535, abs(int(left))))
    if t > 0:
        utime.sleep(t)

# ================================================================
# Czujniki linii (zadanie 2)
# ================================================================
IR_LEFT = ADC(26)
IR_CENTER = ADC(27)
IR_RIGHT = ADC(28)


def read_line():
    return (IR_LEFT.read_u16(), IR_CENTER.read_u16(), IR_RIGHT.read_u16())

# ================================================================
# Czujnik odleglosci (zadanie 3)
# ================================================================
trig = Pin(14, Pin.OUT, value=0)
echo = Pin(15, Pin.IN)


def read_distance():
    trig.value(0)
    utime.sleep_us(2)
    trig.value(1)
    utime.sleep_us(10)
    trig.value(0)
    try:
        duration = time_pulse_us(echo, 1, 30000)
    except OSError:
        return None
    if duration <= 0:
        return None
    return duration / 58.0

# ================================================================
# Funkcje pomocnicze
# ================================================================
def clip(x, a, b):
    return a if x < a else b if x > b else x


def sign(x):
    return 1 if x >= 0 else -1


def check_calibration(W, B):
    """Kazdy czujnik musi wyraznie odrozniac biel od czerni."""
    for i in range(3):
        if abs(W[i] - B[i]) < 2000:
            raise ValueError('Czujnik %s: W=%d i B=%d sa zbyt bliskie - '
                             'popraw WHITE/BLACK' % ('LCR'[i], W[i], B[i]))


def normalize(xf, W, B):
    """s_i = clip((W_i - x_i)/(W_i - B_i), 0, 1); 0 = biel, 1 = czern."""
    return [clip((W[i] - xf[i]) / (W[i] - B[i]), 0.0, 1.0) for i in range(3)]


def line_error(s):
    """Srednia wazona z wagami -1, 0, +1 albo None (brak linii)."""
    total = s[0] + s[1] + s[2]
    if total < CFG['line_min']:
        return None
    return (-s[0] + s[2]) / total


def base_speed(e):
    b = CFG['b0'] * (1 - CFG['a'] * abs(e) ** CFG['beta'])
    if abs(e) < CFG['boost_e']:
        b *= CFG['boost']
    return b


def distance_factor(d):
    """f(d) z punktu 6: 0 ponizej d_stop, liniowo do 1 przy d_slow."""
    if d <= CFG['d_stop']:
        return 0.0
    if d >= CFG['d_slow']:
        return 1.0
    return (d - CFG['d_stop']) / (CFG['d_slow'] - CFG['d_stop'])


def wheel_pwm(b, c):
    """Dodatnie c = skret w prawo: lewe kolo szybciej."""
    left = clip(b * (1 + c), 0, 65535)
    right = clip(b * (1 - c), 0, 65535)
    return left, right


class PID:
    def __init__(self):
        self.reset()

    def reset(self):
        self.S = 0.0           # suma bledow
        self.e_prev = None     # poprzedni blad

    def step(self, e):
        if self.e_prev is None:    # pierwszy krok: brak skoku czlonu D
            self.e_prev = e
        self.S = clip(self.S + e, -CFG['S_max'], CFG['S_max'])
        u = (CFG['KP'] * e + CFG['KI'] * self.S
             + CFG['KD'] * (e - self.e_prev))
        self.e_prev = e
        return u


def correction(u):
    v = CFG['g'] * u
    if CFG['gamma'] != 1.0:
        v = sign(v) * abs(v) ** CFG['gamma']
    return clip(v, -CFG['c_max'], CFG['c_max'])

# ================================================================
# Program glowny
# ================================================================
def main():
    direction = CFG['direction']
    W, B = WHITE, BLACK
    check_calibration(W, B)
    stop()
    pid = PID()
    xf = list(read_line())            # stan filtru wykladniczego
    last_e = 0.0                      # ostatni poprawny blad
    lost_since = None                 # chwila utraty linii (ms)
    f_dist = 1.0                      # wspolczynnik predkosci od odleglosci
    blocked = CFG['use_distance']     # zatrzymanie przez przeszkode
    last_dist_ms = ticks_add(ticks_ms(), -CFG['dist_period_ms'])
    last_valid_ms = None
    state = ''
    print('Start')
    next_loop = ticks_ms()
    while True:
        now = ticks_ms()

        # --- 5. pomiar odleglosci co dist_period_ms (priorytet) ---
        if CFG['use_distance']:
            if ticks_diff(now, last_dist_ms) >= CFG['dist_period_ms']:
                last_dist_ms = now
                d = read_distance()
                if d is not None:
                    last_valid_ms = ticks_ms()
                    f_dist = distance_factor(d)
                    if blocked and d >= CFG['d_resume']:
                        blocked = False
                    elif f_dist == 0.0:
                        blocked = True
                else:
                    f_dist = 0.0
                    blocked = True
            too_old = (last_valid_ms is None or
                       ticks_diff(ticks_ms(), last_valid_ms)
                       > CFG['dist_max_age_ms'])
            if too_old:
                blocked = True

        # --- 3. czujniki linii: wygladzanie, normalizacja, blad ---
        x = read_line()
        a = CFG['alpha']
        for i in range(3):
            xf[i] = a * x[i] + (1 - a) * xf[i]
        e = line_error(normalize(xf, W, B))

        if blocked:
            # przeszkoda, brak echa lub zbyt stary pomiar
            stop()
            pid.reset()
            new_state = 'STOP: przeszkoda'

        elif e is not None:
            # --- 4. i 7. normalna jazda z regulatorem PID ---
            if lost_since is not None:      # linia odnaleziona
                lost_since = None
                pid.reset()
            last_e = e
            u = pid.step(e)
            c = correction(u)
            b = base_speed(e) * f_dist
            left, right = wheel_pwm(b, c)
            drive(left, right, direction)
            new_state = 'LINIA'

        else:
            # --- 6. utrata linii: luk, ciasniejszy luk, obrot ---
            pid.reset()
            if lost_since is None:
                lost_since = now
            t_lost = ticks_diff(now, lost_since)
            turn = sign(last_e)             # +1 = linia byla po prawej
            b = CFG['search_b'] * f_dist
            if t_lost < CFG['arc1_ms']:
                left, right = wheel_pwm(b, turn * CFG['arc1_c'])
                drive(left, right, direction)
                new_state = 'SZUKANIE: luk'
            elif t_lost < CFG['arc2_ms']:
                left, right = wheel_pwm(b, turn * CFG['arc2_c'])
                drive(left, right, direction)
                new_state = 'SZUKANIE: ciasny luk'
            elif t_lost < CFG['arc2_ms'] + CFG['spin_ms']:
                p = CFG['spin_pwm'] * f_dist
                drive(turn * p, -turn * p, direction)   # obrot w miejscu
                new_state = 'SZUKANIE: obrot'
            else:
                stop()
                new_state = 'STOP: linia zgubiona'

        if new_state != state:
            state = new_state
            print(state)

        # --- 8. staly okres petli bez dlugich opoznien ---
        next_loop = ticks_add(next_loop, CFG['loop_ms'])
        wait = ticks_diff(next_loop, ticks_ms())
        if wait > 0:
            utime.sleep_ms(wait)
        else:
            next_loop = ticks_ms()


try:
    main()
finally:
    stop()

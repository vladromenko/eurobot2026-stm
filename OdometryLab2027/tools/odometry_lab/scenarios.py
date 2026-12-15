from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Segment:
    vx: float
    vy: float
    omega: float
    seconds: float

    @property
    def velocity(self):
        return self.vx, self.vy, self.omega


@dataclass(frozen=True)
class Scenario:
    key: str
    title: str
    segments: tuple = ()
    kind: str = "route"
    turns: int = 0
    angle_deg: float = 0.
    wheel: int = 0


def line(angle, distance, speed=.1):
    return Segment(speed*math.cos(angle), speed*math.sin(angle), 0, distance/speed)


def spin(deg, speed=.3):
    return Segment(0, 0, math.copysign(speed,deg), abs(math.radians(deg))/speed)


def arc(radius, deg, speed=.1):
    omega = math.copysign(speed/radius, deg)
    return Segment(speed, 0, omega, abs(math.radians(deg)/omega))


def pause(seconds):
    return Segment(0,0,0,seconds)


def catalog():
    tests = {}
    def add(key, title, segments=(), **params):
        tests[key] = Scenario(key, title, tuple(segments), **params)

    for seconds in (60, 600, 1800):
        add(f"B-idle-{seconds}", f"Неподвижность {seconds} с", (pause(seconds),), kind="idle")
    for axis, heading in (("xp",0),("xn",180),("yp",90),("yn",-90)):
        theta = math.radians(heading)
        for mm in (10,15,20,30,50,75,100,250,500,800,1000,1500):
            speed = .05 if mm < 100 else .1
            add(f"E-{axis}-{mm}", f"Прямая {axis} {mm} мм", (line(theta,mm/1000,speed),), kind="line")
        for mm in (500,1000):
            add(f"D-{axis}-{mm}", f"Протолкнуть {axis} на {mm} мм", kind="passive-line")
        for speed in (.05,.1,.2,.3,.4,.6):
            add(f"I-{axis}-{int(speed*1000)}", f"Прямая 1 м при {speed} м/с",
                (line(theta,1,speed),), kind="line")
    for sign, abbreviation in ((1,"p"),(-1,"n")):
        for deg in (5,15,30,45,90,180,360,720,1080,3600):
            angle = sign*deg
            add(f"F-{abbreviation}-{deg}", f"Вращение {angle}°", (spin(angle),), kind="spin", angle_deg=angle)
            if deg in (90,180,360):
                add(f"D-{abbreviation}-{deg}", f"Повернуть вручную на {angle}°", kind="passive-spin", angle_deg=angle)
        for speed in (.2,.5,1,1.5,2):
            add(f"I-spin-{abbreviation}-{int(speed*1000)}", f"Поворот 360° при {speed} рад/с",
                (spin(sign*360,speed),), kind="spin", angle_deg=sign*360)
        for side in (.5,.8):
            square = [line(sign*i*math.pi/2,side) for i in range(4)]
            add(f"H-square-{abbreviation}-{int(side*1000)}", "Квадрат с постоянным курсом", square)
            rotated = [part for _ in range(4) for part in (line(0,side), spin(sign*90))]
            add(f"H-square-turn-{abbreviation}-{int(side*1000)}", "Квадрат с поворотами", rotated)
        triangle = [line(sign*i*math.tau/3,.5) for i in range(3)]
        add(f"H-triangle-{abbreviation}", "Треугольник с постоянным курсом", triangle)
        add(f"H-triangle-turn-{abbreviation}", "Треугольник с поворотами",
            [part for _ in range(3) for part in (line(0,.5),spin(sign*120))])
        for radius in (.2,.3,.5):
            add(f"H-arc-{abbreviation}-{int(radius*1000)}", f"Окружность радиусом {radius} м",
                (arc(radius,sign*360),))
    for heading in sorted(set(range(0,360,15)) | {45,135,225,315}):
        for mm in ((500,1000) if heading % 90 == 45 else (500,)):
            add(f"G-{heading}-{mm}", f"Смещение под углом {heading}° на {mm} мм",
                (line(math.radians(heading),mm/1000),), kind="line")
    for wheel in (1,2,3):
        add(f"C-map-{wheel}", f"Повернуть физическое колесо {wheel}, определить канал", kind="encoder")
        for turns in (1,5,10,-1,-5,-10):
            add(f"C-w{wheel}-{turns:+}", f"Колесо {wheel}, оборотов {turns:+}", kind="encoder", turns=turns, wheel=wheel)
    add("C-tpm", "Знак и единица TPM, люфт, мёртвая зона", kind="wheel")
    add("D-free", "Произвольное ручное перемещение", kind="passive")
    add("D-return", "Протолкнуть на 1 м и вернуть на старт", kind="passive")
    add("H-return", "Метр вперёд и назад", (line(0,1),line(math.pi,1)))
    add("H-eight", "Восьмёрка", (arc(.3,360),arc(.3,-360)))
    add("H-snake", "Змейка", tuple(arc(.3, deg) for deg in (60,-120,120,-60)))
    add("H-diag-turn", "Диагональ с поворотом", (Segment(.07,.07,.3,5),))
    add("H-mixed", "Движение между поворотами на 45°, 90° и 135°",
        tuple(part for deg in (45,-90,135) for part in (line(0,.5), spin(deg))))
    add("J-100s", "Повторяемая траектория длиной 100 с", tuple(line(i*math.pi/2,.5) for i in range(20)))
    for meters in (5,10,20,50):
        parts = [(line(0,.5),line(math.pi,.5)) for _ in range(meters)]
        add(f"J-{meters}m", f"Туда-обратно, суммарно {meters} м", tuple(s for pair in parts for s in pair))
    return tests

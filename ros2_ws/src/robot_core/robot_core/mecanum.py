"""Cinematica mecanum pentru sasiul goBILDA (roti de 96 mm).

Conventii (ROS REP-103):
  - cadrul robotului: x inainte, y la STANGA, theta CCW pozitiv
  - vx, vy sunt in cadrul ROBOTULUI (body frame), nu in cel global
  - ordinea rotilor este mereu: FL, FR, RL, RR

Rolele mecanum sunt presupuse in configuratie "X" (rolele formeaza un X vazut
de sus). Daca robotul strafe-uieste in directia gresita, cel mai probabil ai
configuratie "O" - in acest caz inverseaza semnul coloanei vy in MATRICEA_IK.
"""

import numpy as np


class MecanumKinematics:
    """Conversii intre twist-ul corpului si vitezele unghiulare ale rotilor.

    Parameters
    ----------
    wheel_radius : float
        Raza rotii in metri. Pentru rotile goBILDA de 96 mm: 0.048.
    lx : float
        Jumatate din ampatament (distanta fata-spate intre axe), in metri.
    ly : float
        Jumatate din ecartament (distanta stanga-dreapta intre roti), in metri.
    """

    WHEEL_NAMES = ('front_left', 'front_right', 'rear_left', 'rear_right')

    def __init__(self, wheel_radius: float, lx: float, ly: float):
        if wheel_radius <= 0:
            raise ValueError("wheel_radius trebuie sa fie pozitiv")
        self.r = float(wheel_radius)
        self.lx = float(lx)
        self.ly = float(ly)
        self.k = self.lx + self.ly

        # omega_roata = (1/r) * M @ [vx, vy, wz]
        #
        # Verificare rapida a semnelor:
        #   rotatie pura CCW (wz > 0) -> rotile din stanga inapoi, dreapta inainte
        #   strafe la stanga (vy > 0) -> FL si RR inapoi, FR si RL inainte
        self.M = np.array([
            [1.0, -1.0, -self.k],   # FL
            [1.0,  1.0,  self.k],   # FR
            [1.0,  1.0, -self.k],   # RL
            [1.0, -1.0,  self.k],   # RR
        ]) / self.r

        # Pseudo-inversa. Mecanum are 4 roti pentru 3 grade de libertate, deci
        # sistemul e supra-actuat: exista o directie in spatiul nul al rotilor
        # care corespunde patinarii rolelor. Pseudo-inversa proiecteaza pe
        # subspatiul fizic realizabil si ignora componenta de patinare.
        self.M_pinv = np.linalg.pinv(self.M)

    # ------------------------------------------------------------------
    def inverse(self, vx: float, vy: float, wz: float) -> np.ndarray:
        """Twist al corpului -> vitezele celor 4 roti [rad/s], in ordinea FL, FR, RL, RR."""
        return self.M @ np.array([vx, vy, wz], dtype=float)

    def forward(self, wheel_speeds) -> np.ndarray:
        """Vitezele celor 4 roti [rad/s] -> twist al corpului [vx, vy, wz]."""
        return self.M_pinv @ np.asarray(wheel_speeds, dtype=float)

    # ------------------------------------------------------------------
    def max_twist(self, wheel_speed_max: float) -> dict:
        """Vitezele maxime pe fiecare axa, cand celelalte doua sunt zero.

        Utile doar ca ordin de marime pentru tuning - NU sunt limite
        independente. Miscarea combinata (de exemplu inainte + strafe) satureaza
        o roata mult mai devreme decat sugereaza aceste valori luate separat.
        Limita corecta se impune in MPC ca 4 constrangeri liniare pe roti,
        nu ca margini pe twist.
        """
        return {
            'vx': wheel_speed_max * self.r,
            'vy': wheel_speed_max * self.r,
            'wz': wheel_speed_max * self.r / self.k,
        }

    def scale_to_limits(self, wheel_speeds, wheel_speed_max: float) -> np.ndarray:
        """Scaleaza uniform toate rotile daca vreuna depaseste limita.

        Scalarea uniforma pastreaza DIRECTIA miscarii si sacrifica doar
        modulul. Saturarea individuala a fiecarei roti ar schimba directia -
        robotul ar pleca in alta parte decat i-ai cerut.
        """
        w = np.asarray(wheel_speeds, dtype=float)
        peak = np.max(np.abs(w))
        if peak > wheel_speed_max and peak > 0:
            w = w * (wheel_speed_max / peak)
        return w

"""Orientation initiale dans les axes Qorvo."""

import json
import math
from pathlib import Path
from statistics import median
import struct
from tempfile import NamedTemporaryFile
import time


FICHIER_REPERE = Path(__file__).with_name("repere_parcours.json")


def preparer_magnetometre(icm):
    icm.mag_write(0x31, 0x00)
    time.sleep(0.01)
    icm.mag_write(0x31, 0x08)
    time.sleep(0.02)


def champ_au_repos(icm):
    mesures = []
    for _ in range(15):
        donnees = icm.mag_read_bytes(0x11, 8)
        if len(donnees) == 8 and not donnees[7] & 0x08:
            _, my, mz = struct.unpack("<hhh", bytes(donnees[:6]))
            mesures.append((my * 0.15, mz * 0.15))
        time.sleep(0.02)
    if len(mesures) < 8:
        raise ValueError("Champ magnétique indisponible ou saturé pendant la mesure du cap.")
    return tuple(median(axe) for axe in zip(*mesures))


class RepereMagnetique:
    def __init__(self, mesures):
        if (not isinstance(mesures, (list, tuple)) or len(mesures) != 3
                or not all(isinstance(p, (list, tuple)) and len(p) == 2
                           and all(type(v) in (float, int) and math.isfinite(v) for v in p) for p in mesures)):
            raise ValueError("Références magnétiques invalides.")
        positif, negatif, lateral = mesures
        self.centre = tuple((p + n) / 2 for p, n in zip(positif, negatif))
        self.axe_x = tuple(p - c for p, c in zip(positif, self.centre))
        self.axe_y = tuple(p - c for p, c in zip(lateral, self.centre))
        a, b = self.axe_x
        c, d = self.axe_y
        self.det = a * d - b * c
        if (min(math.hypot(a, b), math.hypot(c, d)) < 2.0
                or abs(self.det) < 0.3 * math.hypot(a, b) * math.hypot(c, d)):
            raise ValueError("Axes magnétiques indiscernables. Vérifier les trois orientations.")

    def cap(self, champ):
        my, mz = (v - c for v, c in zip(champ, self.centre))
        a, b = self.axe_x
        c, d = self.axe_y
        cosinus = (d * my - c * mz) / self.det
        sinus = (a * mz - b * my) / self.det
        if not 0.5 <= math.hypot(cosinus, sinus) <= 1.5:
            raise ValueError("Champ local incompatible avec le repère. Vérifier ou relancer --etalonner-repere.")
        return math.degrees(math.atan2(sinus, cosinus)) % 360


def obtenir_repere(etalonner=False):
    if not etalonner and FICHIER_REPERE.exists():
        try:
            return RepereMagnetique(json.loads(FICHIER_REPERE.read_text(encoding="utf-8")))
        except ValueError as exc:
            raise ValueError("Repère illisible. Relancer --etalonner-repere.") from exc

    from icm20948 import ICM20948
    from smbus2 import SMBus

    print("Étalonnage du repère Qorvo.")
    mesures = []
    with SMBus(1) as bus:
        icm = ICM20948(i2c_bus=bus)
        preparer_magnetometre(icm)
        for axe in ("+X (x croissant)", "-X (x décroissant)", "+Y (y croissant)"):
            input(f"Orienter l’avant du robot vers {axe}, puis appuyer sur Entrée. ")
            mesures.append(champ_au_repos(icm))
    repere = RepereMagnetique(mesures)
    with NamedTemporaryFile("w", encoding="utf-8", dir=FICHIER_REPERE.parent, delete=False) as fichier:
        temporaire = Path(fichier.name)
        json.dump(mesures, fichier)
    try:
        temporaire.replace(FICHIER_REPERE)
    finally:
        temporaire.unlink(missing_ok=True)
    print("Repère enregistré dans repere_parcours.json.")
    if not etalonner:
        input("Placer le robot dans l’orientation voulue, puis appuyer sur Entrée. ")
    return repere

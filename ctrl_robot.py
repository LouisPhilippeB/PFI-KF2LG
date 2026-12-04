#!/usr/bin/env python3
"""Piloter le robot sur un rectangle ou vers quatre positions du GPS intérieur."""

import argparse
from contextlib import ExitStack
import math
import sys
import time

from gps import GPS
from materiel import Capteurs, creer_robot
from navigation import NavigationParcours, NavigationRectangle
import param
from repere import obtenir_repere


def surveiller(gps, capteurs, navigation=None):
    dernier_etat = None
    prochain_affichage = 0.0
    coins_affiches = False
    dernier_coin = 0
    parcours = isinstance(navigation, NavigationParcours)
    while True:
        mesure = gps.mesure()
        cap = capteurs.cap()
        libre = capteurs.voie_libre()
        erreur = gps.erreur or capteurs.erreur
        if erreur:
            raise RuntimeError(erreur)
        maintenant = time.monotonic()
        if navigation is None:
            if maintenant >= prochain_affichage:
                xy = "en attente" if mesure is None else f"({mesure[1]:.2f}, {mesure[2]:.2f}) m"
                angle = "en attente" if cap is None else f"{cap:+.1f}°"
                passage = capteurs.etat_lidar
                print(f"GPS {xy} | cap relatif {angle} | lidar {passage}", flush=True)
                prochain_affichage = maintenant + 0.5
        else:
            navigation.actualiser(maintenant, mesure, cap, libre)
            if navigation.cibles and not coins_affiches:
                points = navigation.cibles if parcours else navigation.sommets
                coins = " → ".join(f"({x:.2f}, {y:.2f})" for x, y in points)
                titre = "Points du parcours" if parcours else "Sommets du rectangle"
                print(f"{titre} en mètres — {coins}", flush=True)
                coins_affiches = True
            if navigation.cote > dernier_coin:
                precedent, coin = navigation.coins_mesures[-2:]
                cible = navigation.cibles[dernier_coin]
                debut = precedent if parcours else navigation.sommets[dernier_coin]
                longueur_voulue = math.dist(debut, cible)
                nom = "Point" if parcours else "Coin"
                print(f"{nom} {navigation.cote} confirmé | GPS ({coin[0]:.2f}, {coin[1]:.2f}) m "
                      f"| cible ({cible[0]:.2f}, {cible[1]:.2f}) m "
                      f"| entre arrets {math.dist(precedent, coin):.2f} m / {longueur_voulue:.2f} m",
                      flush=True)
                dernier_coin = navigation.cote
            detail = navigation.attente or navigation.etat.lower()
            if parcours:
                detail = detail.replace("du coin", "du point")
            if detail == "scan lidar indisponible":
                detail = f"lidar — {capteurs.etat_lidar}"
            etat = (navigation.etat, detail, navigation.cote)
            if etat != dernier_etat:
                if navigation.termine:
                    print("Parcours terminé. Robot arrêté au quatrième point." if parcours
                          else "Rectangle terminé. Robot arrêté au point de départ.", flush=True)
                    return
                angle = ""
                if navigation.etat == "ROTATION" and cap is not None:
                    angle = f" (cap {round(cap, 1) % 360:.1f} deg, cible {round(navigation.cap_cible, 1) % 360:.1f} deg)"
                nom = "Point" if parcours else "Côté"
                print(f"{nom} {navigation.cote + 1}/4 — {detail}{angle}", flush=True)
                dernier_etat = etat
        time.sleep(0.02)


def main(arguments=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--longueur", type=float, default=2.0, help="Premier côté en mètres.")
    p.add_argument("--largeur", type=float, default=1.2, help="Deuxième côté, à gauche, en mètres.")
    p.add_argument("--tolerance", type=float, default=0.15,
                   help="Tolérance GPS en mètres (0.15). En mode parcours, rayon d’arrivée à chaque point.")
    p.add_argument("--port-gps", default="/dev/ttyACM0")
    p.add_argument("--qualite-min", type=int, default=50, help="Qualité Qorvo minimale sur 100.")
    p.add_argument("--age-gps", type=float, default=1.0, help="Âge maximal d'une position en secondes.")
    p.add_argument("--port-lidar", default="/dev/ttyUSB0")
    p.add_argument("--modele-lidar", choices=("x2", "x4"), default="x4")
    p.add_argument("--avant-lidar", type=float, default=180, help="Angle du devant dans le repère lidar en degrés.")
    p.add_argument("--distance-obstacle", type=float, default=0.50, help="Profondeur surveillée depuis le lidar en mètres.")
    p.add_argument("--largeur-robot", type=float, default=0.24, help="Largeur du passage surveillé en mètres.")
    p.add_argument("--sens-gyro", type=int, choices=(-1, 1), default=1, help="Signe de l'axe X pour qu'un pivot gauche augmente le cap.")
    modes = p.add_mutually_exclusive_group()
    modes.add_argument("--diagnostic", action="store_true", help="Afficher les trois capteurs, moteurs désactivés.")
    modes.add_argument("--parcours", action="store_true", help="Visiter les quatre positions de PARCOURS dans param.py.")
    modes.add_argument("--etalonner-repere", action="store_true", help="Réétalonner les axes du parcours, moteurs désactivés.")
    options = p.parse_args(arguments)
    try:
        if options.etalonner_repere:
            obtenir_repere(etalonner=True)
            return 0
        gps = GPS(options.port_gps, options.qualite_min, options.age_gps)
        with ExitStack() as sorties:
            sorties.callback(gps.arreter)
            navigation = None
            repere = None
            if not options.diagnostic:
                robot = creer_robot()
                sorties.callback(robot.fermer)
                if options.parcours:
                    navigation = NavigationParcours(robot, param.PARCOURS, options.tolerance, options.age_gps)
                    repere = obtenir_repere()
                else:
                    navigation = NavigationRectangle(robot, options.longueur, options.largeur, options.tolerance, options.age_gps)
            capteurs = Capteurs(options.port_lidar, options.modele_lidar, options.avant_lidar,
                                options.distance_obstacle, options.sens_gyro, options.largeur_robot, repere)
            sorties.callback(capteurs.arreter)
            if navigation is not None:
                sorties.callback(robot.arreter)
            print("Le robot doit rester immobile pendant l’étalonnage du gyroscope.", flush=True)
            gps.demarrer()
            capteurs.demarrer()
            surveiller(gps, capteurs, navigation)
    except KeyboardInterrupt:
        print("Arrêt demandé.")
    except EOFError:
        print("Ouvrir un terminal interactif pour étalonner le repère du parcours.", file=sys.stderr)
        return 1
    except (OSError, RuntimeError, ValueError, ImportError) as erreur:
        print(f"Démarrage ou navigation interrompus — {erreur}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

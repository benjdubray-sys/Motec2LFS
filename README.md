# LFS → MoTeC i2

Convertit la télémétrie de **Live for Speed** en fichiers **MoTeC i2** (`.ld` + `.ldx`) : un fichier par session, avec temps au tour, carte du circuit, suspensions, forces, etc.

Python 3.6+ uniquement, **aucune dépendance** (Tkinter pour l'interface, inclus avec Python sous Windows).

## Fonctionnalités

- ~100 canaux à 100 Hz : vitesse, régime, rapport, pédales, volant, G, forces longitudinale/latérale, température, pression d'huile, turbo…
- Canaux par roue (pour l'onglet *Susp Histo* d'i2 Pro) : débattement, charge, forces, glissement, vitesse angulaire.
- Temps au tour et intermédiaires (via InSim), affichés comme tours dans i2.
- Carte du circuit dans i2 (canaux GPS générés à partir de la position OutSim) + `_carte.svg`.
- Interface graphique minimale : un bouton Démarrer / Arrêter.
- Fichiers générés par session : `.ld`, `.ldx`, `_tours.csv`, `_resume.txt` (diagnostic).

## Installation

1. Installer [Python 3](https://www.python.org/downloads/) en cochant **Add python.exe to PATH**.
2. Télécharger ce dépôt.

## Configuration de LFS

Dans `cfg.txt` de LFS (ou via les options) :

```
OutSim Mode 2
OutSim Delay 1
OutSim IP 127.0.0.1
OutSim Port 29997
OutSim ID 0
OutSim Opts 1ff
OutGauge Mode 2
OutGauge Delay 1
OutGauge IP 127.0.0.1
OutGauge Port 29998
OutGauge ID 0
```

Une fois en jeu, tape `/insim=29999` pour activer les temps au tour.

## Utilisation

1. Double-clic sur `LFS2MoTeC.pyw` (ou `Lancer_LFS2MoTeC.bat` pour voir les erreurs).
2. Choisir le dossier de sortie (défaut : `Documents/LFS_Telemetrie`), cliquer **DÉMARRER**.
3. Lancer LFS et rouler. Cliquer **ARRÊTER** à la fin : le fichier est écrit.
4. Ouvrir le `.ld` dans MoTeC i2.

Une session se termine aussi après 15 s sans données, au changement de voiture ou au redémarrage de la session LFS. Sauvegarde intermédiaire toutes les 60 s.

### Ligne de commande

```
python LFS2MoTeC.pyw --outdir C:\Telemetrie --driver "Ton Nom"
```

Options utiles : `--rate`, `--idle`, `--no-insim`, `--no-wheels`, `--flip-glat`, `--flip-glong`, `--outsim-opts`. Voir `--help`.

## Limites connues

- LFS n'envoie ni poids, ni empattement, ni rapports de boîte : ces champs restent vides dans *Tools | Details*.
- Les coordonnées GPS sont **fictives** (origine arbitraire 45°N 5°E) : elles servent uniquement à tracer la carte.
- L'ordre des roues et le sens de certains signes (G, angle volant) sont détectés automatiquement ; consulter `_resume.txt` en cas de doute.
- Le format `.ld` a été reconstitué à partir de fichiers existants et testé avec i2 Pro ; d'autres versions peuvent différer.
- *Section Times* peut nécessiter de définir les sections dans le Track Editor d'i2.

## Dépannage

- **Rien ne s'ouvre au double-clic** : utiliser `Lancer_LFS2MoTeC.bat`. Si `Failed to launch python.exe`, réinstaller Python avec *Add to PATH*.
- **Pas de temps au tour** : vérifier `/insim=29999` dans LFS (l'interface indique « InSim ok »).
- **Pas de données** : vérifier les ports 29997/29998 et `Opts 1ff`.

## Licence

MIT, voir [LICENSE](LICENSE). Projet non officiel, non affilié à Live for Speed ni à MoTeC.

---

### English summary

Converts Live for Speed OutGauge/OutSim/InSim telemetry into MoTeC i2 `.ld` files (one per session) with lap times, track map and per-wheel suspension data. Pure Python, no dependencies. Set up LFS as above, run `LFS2MoTeC.pyw`, click Start, drive, click Stop, open the `.ld` in i2.

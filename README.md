[README.md](https://github.com/user-attachments/files/35556187/README.md)
# LFS → MoTeC i2

Converts **Live for Speed** telemetry into **MoTeC i2** files (`.ld` + `.ldx`): one file per session, with lap times, track map, suspension data, forces and more.

Pure Python 3.6+, **no dependencies** (Tkinter is used for the GUI and ships with Python on Windows).

## Features

- ~100 channels at 100 Hz: speed, RPM, gear, pedals, steering, G forces, longitudinal/lateral force, temperatures, oil pressure, boost…
- Per-wheel channels (for i2 Pro's *Susp Histo* tab): deflection, vertical load, forces, slip, angular velocity.
- Lap times and split times (via InSim), shown as laps in i2.
- Track map in i2 (GPS channels generated from the OutSim position) plus a `_carte.svg` image.
- Minimal GUI: a single Start / Stop button.
- Files written per session: `.ld`, `.ldx`, `_tours.csv` (lap times), `_resume.txt` (diagnostics).

## Installation

1. Install [Python 3](https://www.python.org/downloads/) and tick **Add python.exe to PATH**.
2. Download this repository.

## LFS configuration

In LFS's `cfg.txt` (or through the options):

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

Once in the game, type `/insim=29999` to enable lap timing.

## Usage

1. Double-click `LFS2MoTeC.pyw` (or `Lancer_LFS2MoTeC.bat` to see error messages).
2. Pick the output folder (default: `Documents/LFS_Telemetrie`) and click **DEMARRER** (Start).
3. Launch LFS and drive. Click **ARRETER** (Stop) when done: the file is written.
4. Open the `.ld` file in MoTeC i2.

A session also ends after 15 s without data, when the car changes, or when the LFS session restarts. An intermediate save is made every 60 s.

### Command line

```
python LFS2MoTeC.pyw --outdir C:\Telemetry --driver "Your Name"
```

Useful options: `--rate`, `--idle`, `--no-insim`, `--no-wheels`, `--flip-glat`, `--flip-glong`, `--outsim-opts`. See `--help`.

## Known limitations

- LFS does not send vehicle weight, wheelbase or gear ratios: these fields stay empty in *Tools | Details*.
- GPS coordinates are **synthetic** (arbitrary origin 45°N 5°E), used only to draw the track map.
- Wheel order and the sign of some channels (G forces, steering angle) are auto-detected; check `_resume.txt` if in doubt.
- The `.ld` format was reverse-engineered from existing files and tested with i2 Pro; other versions may differ.
- *Section Times* may require defining sections in i2's Track Editor.

## Troubleshooting

- **Nothing happens on double-click**: use `Lancer_LFS2MoTeC.bat`. If you get `Failed to launch python.exe`, reinstall Python with *Add to PATH* ticked.
- **No lap times**: make sure `/insim=29999` was typed in LFS (the GUI shows "InSim ok").
- **No data**: check ports 29997/29998 and `Opts 1ff`.

## License

MIT, see [LICENSE](LICENSE). Unofficial project, not affiliated with Live for Speed or MoTeC.

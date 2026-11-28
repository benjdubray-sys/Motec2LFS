#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
lfs2motec.py - Live for Speed (OutGauge + OutSim) -> fichier MoTeC i2 (.ld)

Ecoute les deux flux UDP de LFS, echantillonne tout a frequence fixe (100 Hz par
defaut) et ecrit UN fichier .ld par session. Une session commence au premier
paquet recu et se termine quand LFS n'envoie plus rien pendant --idle secondes,
quand la voiture change, ou avec Ctrl+C.

Python 3.6+, bibliotheque standard uniquement.

cfg.txt de LFS attendu :
    OutSim Mode 2 / Delay 1 / IP 127.0.0.1 / Port 29997 / ID 0 / Opts 1ff
    OutGauge Mode 2 / Delay 1 / IP 127.0.0.1 / Port 29998 / ID 0

Utilisation :
    python lfs2motec.py
    python lfs2motec.py --outdir C:\\Telemetrie --driver "Ton Nom"
"""
import argparse
import datetime
import math
import os
import re
import select
import socket
import struct
import sys
import time
from array import array

# --------------------------------------------------------------------------
# Paquets LFS
# --------------------------------------------------------------------------
# OutGauge : 92 octets (96 si OutGauge ID != 0, l'ID est en fin de paquet)
GAUGE = struct.Struct('<I4sHBBfffffffIIfff16s16s')

OSO_HEADER, OSO_ID, OSO_TIME, OSO_MAIN = 0x01, 0x02, 0x04, 0x08
OSO_INPUTS, OSO_DRIVE, OSO_DISTANCE = 0x10, 0x20, 0x40
OSO_WHEELS, OSO_EXTRA1 = 0x80, 0x100

OS_MAIN = struct.Struct('<12f3i')      # angvel[3] hdg pitch roll accel[3] vel[3] pos[3](1/65536 m)
OS_INPUTS = struct.Struct('<5f')       # throttle brake steer clutch handbrake
OS_DRIVE = struct.Struct('<4Bff')      # gear sp1 sp2 sp3 engineAngVel maxTorqueAtVel
OS_DIST = struct.Struct('<2f')         # currentLapDist indexedDistance
OS_WHEEL = struct.Struct('<7f4Bff')    # susp steer xf yf load angvel lean | airT slipF touching sp3 | slipRatio tanSlip
OS_EXTRA = struct.Struct('<2f')        # steerTorque spare

WHEELS = ("RL", "RR", "FL", "FR")      # ordre suppose ; inverse automatiquement a l'enregistrement si besoin
G = 9.80665
# Origine GPS fictive : (0, 0) est souvent lu comme "pas de signal GPS" par les logiciels.
LAT0, LON0 = 45.0, 5.0
M_PER_DEG = 111320.0
M_PER_DEG_LON = M_PER_DEG * math.cos(math.radians(LAT0))
DOUBLE_KEYS = ("lat", "lon")           # canaux ecrits en 64 bits (precision GPS)

# --------------------------------------------------------------------------
# Canaux : (cle, nom, nom court (8 car. max), unite)
# --------------------------------------------------------------------------
SPEC = [
    ("speed", "Speed", "Speed", "km/h"),
    ("gspeed", "Ground Speed", "GndSpd", "km/h"),
    ("rpm", "Engine RPM", "RPM", "rpm"),
    ("gear", "Gear", "Gear", ""),
    ("throttle", "Throttle Pos", "Throttle", "%"),
    ("brake", "Brake Pos", "Brake", "%"),
    ("clutch", "Clutch Pos", "Clutch", "%"),
    ("thr_in", "Throttle Input", "ThrIn", "%"),
    ("brk_in", "Brake Input", "BrkIn", "%"),
    ("clu_in", "Clutch Input", "CluIn", "%"),
    ("handbrake", "Handbrake", "HBrake", "%"),
    ("steer", "Steer Input", "SteerIn", "deg"),
    ("steered", "Steered Angle", "Steered", "deg"),
    ("steertq", "Steer Torque", "SteerTq", "Nm"),
    ("fuel", "Fuel Level", "Fuel", "%"),
    ("engtemp", "Engine Temp", "EngTemp", "C"),
    ("oiltemp", "Oil Temp", "OilTemp", "C"),
    ("oilpress", "Oil Pressure", "OilPress", "bar"),
    ("turbo", "Turbo Boost", "Boost", "bar"),
    ("engtq", "Engine Max Torque", "MaxTorq", "Nm"),
    ("abs", "ABS Light", "ABS", ""),
    ("tc", "TC Light", "TC", ""),
    ("pitlim", "Pit Limiter", "PitLim", ""),
    ("shiftlt", "Shift Light", "ShiftLt", ""),
    ("glat", "G Lat", "G Lat", "g"),
    ("glong", "G Long", "G Long", "g"),
    ("gvert", "G Vert", "G Vert", "g"),
    ("latforce", "Total Lat Force", "TLatF", "N"),
    ("longforce", "Total Long Force", "TLongF", "N"),
    ("totload", "Total Vert Load", "TLoad", "N"),
    ("yawrate", "Yaw Rate", "YawRate", "deg/s"),
    ("pitchrate", "Pitch Rate", "PitchRt", "deg/s"),
    ("rollrate", "Roll Rate", "RollRt", "deg/s"),
    ("heading", "Heading", "Heading", "deg"),
    ("pitch", "Pitch", "Pitch", "deg"),
    ("roll", "Roll", "Roll", "deg"),
    ("posx", "Pos X", "PosX", "m"),
    ("posy", "Pos Y", "PosY", "m"),
    ("posz", "Pos Z", "PosZ", "m"),
    ("lat", "GPS Latitude", "GPS Lat", "deg"),
    ("lon", "GPS Longitude", "GPS Lon", "deg"),
    ("gpsspd", "GPS Speed", "GPSSpd", "km/h"),
    ("gpsalt", "GPS Altitude", "GPSAlt", "m"),
    ("gpsnsat", "GPS Nsat", "GPSNsat", ""),
    ("gpsacc", "GPS Pos Accuracy", "GPSAcc", "m"),
    ("gpshdg", "GPS Heading", "GPSHdg", "deg"),
    ("lapdist", "Lap Distance", "LapDist", "m"),
    ("trackdist", "Track Distance", "TrkDist", "m"),
]
WHEEL_SPEC = []
for _w in WHEELS:
    WHEEL_SPEC += [
        (_w + "_susp", _w + " Susp Deflect", _w + "Susp", "mm"),
        (_w + "_load", _w + " Vert Load", _w + "Load", "N"),
        (_w + "_latf", _w + " Lat Force", _w + "LatF", "N"),
        (_w + "_longf", _w + " Long Force", _w + "LongF", "N"),
        (_w + "_angvel", _w + " Ang Vel", _w + "AngV", "rad/s"),
        (_w + "_steer", _w + " Wheel Steer", _w + "Steer", "deg"),
        (_w + "_lean", _w + " Lean", _w + "Lean", "deg"),
        (_w + "_touch", _w + " Contact", _w + "Touch", ""),
        (_w + "_slipr", _w + " Slip Ratio", _w + "SlipR", ""),
        (_w + "_slipa", _w + " Slip Angle", _w + "SlipA", "deg"),
        (_w + "_airt", _w + " Air Temp", _w + "AirT", "C"),
    ]

# Amortisseurs, noms MoTeC (onglet "Susp Histo" de i2 Pro) : position (mm) et vitesse (mm/s, calculee a l'ecriture)
DAMPER_SPEC = [("damp_" + w, "Damper Pos " + w, "Damp" + w, "mm") for w in WHEELS]
GPSTIME_SPEC = [("gpstime", "GPS Time", "GPSTime", "s")]      # calcule a l'ecriture (heure du jour, 64 bits)
DAMPERV_SPEC = [("dampv_" + w, "Damper Velocity " + w, "DampV" + w, "mm/s") for w in WHEELS]

# canaux dont on signale l'absence de variation a la fin de la session
INTEREST = ("speed", "gspeed", "rpm", "gear", "throttle", "brake", "thr_in", "brk_in", "steer",
            "steered", "glat", "glong", "gvert", "latforce", "longforce", "engtq",
            "posx", "posy", "lapdist")

TYRE_NAMES = {0: "R1", 1: "R2", 2: "R3", 3: "R4", 4: "Road Super", 5: "Road Normal",
              6: "Hybrid", 7: "Knobbly", 255: "-"}
TRACKS = {"BL": "Blackwood", "SO": "South City", "FE": "Fern Bay", "AU": "Autocross", "KY": "Kyoto",
          "WE": "Westhill", "AS": "Aston", "RO": "Rockingham", "LA": "Layout Square"}


def track_name(code):
    base = TRACKS.get(code[:2].upper())
    return ("%s (%s)" % (base, code)) if base else code


# --------------------------------------------------------------------------
# Decodage des paquets
# --------------------------------------------------------------------------
def parse_gauge(data):
    """Retourne (nom_voiture, dict de valeurs, PLID) ou (None, None, None)."""
    if len(data) < GAUGE.size:
        return None, None, None
    (_t, car, _flags, gear, plid, speed, rpm, turbo, engtemp, fuel, oilp, oilt,
     _dash, show, thr, brk, clu, _d1, _d2) = GAUGE.unpack_from(data)
    car = car.split(b"\0")[0].decode("latin-1")
    return car, {
        "speed": speed * 3.6,
        "rpm": rpm,
        "gear": gear - 1,            # LFS : 0=R 1=N 2=1ere -> -1 / 0 / 1...
        "throttle": thr * 100.0,
        "brake": brk * 100.0,
        "clutch": clu * 100.0,
        "fuel": fuel * 100.0,
        "engtemp": engtemp,
        "oiltemp": oilt,
        "oilpress": oilp,
        "turbo": turbo,
        # voyants (DL_ : SHIFT=1, PITSPEED=8, TC=16, ABS=1024) ; TC/ABS = "actif ou desactive"
        "shiftlt": 1.0 if show & 1 else 0.0,
        "pitlim": 1.0 if show & 8 else 0.0,
        "tc": 1.0 if show & 16 else 0.0,
        "abs": 1.0 if show & 1024 else 0.0,
    }, plid


def parse_outsim(data, opts, flip_glat=False, flip_glong=False):
    """Retourne (dict, complet?) ou (None, False) si le paquet est invalide."""
    upd = {}
    off = 0
    if opts & OSO_HEADER:
        if data[:4] != b"LFST":
            return None, False
        off += 4
    if opts & OSO_ID:
        off += 4
    if opts & OSO_TIME:
        off += 4

    def take(st):
        nonlocal off
        if off + st.size > len(data):
            return None
        v = st.unpack_from(data, off)
        off += st.size
        return v

    if opts & OSO_MAIN:
        v = take(OS_MAIN)
        if v is None:
            return upd, False
        px, py, pz = v[12] / 65536.0, v[13] / 65536.0, v[14] / 65536.0
        sg_lat = -1.0 if flip_glat else 1.0
        sg_lon = -1.0 if flip_glong else 1.0
        gs = math.sqrt(v[9] * v[9] + v[10] * v[10] + v[11] * v[11]) * 3.6
        if math.hypot(v[9], v[10]) > 1.0:
            hdg = math.degrees(math.atan2(v[9], v[10])) % 360.0
        else:
            hdg = (-math.degrees(v[3])) % 360.0
        upd.update({
            "pitchrate": math.degrees(v[0]),
            "rollrate": math.degrees(v[1]),
            "yawrate": math.degrees(v[2]),
            "heading": math.degrees(v[3]),
            "pitch": math.degrees(v[4]),
            "roll": math.degrees(v[5]),
            "glat": sg_lat * v[6] / G,
            "glong": sg_lon * v[7] / G,
            "gvert": v[8] / G,
            "gspeed": gs,
            "gpsspd": gs, "gpsalt": pz, "gpsnsat": 12.0, "gpsacc": 0.05, "gpshdg": hdg,
            "posx": px, "posy": py, "posz": pz,
            "lat": LAT0 + py / M_PER_DEG,
            "lon": LON0 + px / M_PER_DEG_LON,
        })
    if opts & OSO_INPUTS:
        v = take(OS_INPUTS)
        if v is None:
            return upd, False
        upd["thr_in"] = v[0] * 100.0
        upd["brk_in"] = v[1] * 100.0
        upd["steer"] = math.degrees(v[2])
        upd["clu_in"] = v[3] * 100.0
        upd["handbrake"] = v[4] * 100.0
    if opts & OSO_DRIVE:
        v = take(OS_DRIVE)
        if v is None:
            return upd, False
        upd["engtq"] = v[5]
    if opts & OSO_DISTANCE:
        v = take(OS_DIST)
        if v is None:
            return upd, False
        upd["lapdist"], upd["trackdist"] = v
    if opts & OSO_WHEELS:
        lat_sum = long_sum = load_sum = 0.0
        for w in WHEELS:
            v = take(OS_WHEEL)
            if v is None:
                return upd, False
            upd[w + "_susp"] = v[0] * 1000.0
            upd["damp_" + w] = v[0] * 1000.0
            upd[w + "_steer"] = v[1]                 # brut : unite determinee a l'enregistrement
            upd[w + "_latf"] = v[2]                  # "force right"
            upd[w + "_longf"] = v[3]                 # "force forward"
            upd[w + "_load"] = v[4]
            upd[w + "_angvel"] = v[5]
            upd[w + "_lean"] = math.degrees(v[6])
            upd[w + "_airt"] = float(v[7])
            upd[w + "_touch"] = float(v[9])
            upd[w + "_slipr"] = v[11]
            upd[w + "_slipa"] = math.degrees(math.atan(v[12]))
            lat_sum += v[2]
            long_sum += v[3]
            load_sum += v[4]
        upd["latforce"], upd["longforce"], upd["totload"] = lat_sum, long_sum, load_sum
    if opts & OSO_EXTRA1:
        v = take(OS_EXTRA)
        if v is None:
            return upd, False
        upd["steertq"] = v[0]
    return upd, True


# --------------------------------------------------------------------------
# Ecriture du fichier .ld (structure decrite par le travail de retro-ingenierie
# de la communaute, ex. gotzl/ldparser)
# --------------------------------------------------------------------------
HEAD = struct.Struct("<" + (
    "I4x"       # marqueur 0x40
    "II"        # ptr meta canaux, ptr donnees
    "20x"
    "I"         # ptr evenement
    "24x"
    "HHH"       # constantes
    "I"         # n° de serie appareil
    "8s"        # type d'appareil
    "H"         # version
    "H"         # constante
    "I"         # nombre de canaux
    "4x"
    "16s"       # date
    "16x"
    "16s"       # heure
    "16x"
    "64s"       # pilote
    "64s"       # id vehicule
    "64x"
    "64s"       # lieu
    "64x"
    "1024x"
    "I"         # "pro logging"
    "66x"
    "64s"       # commentaire court
    "126x"
))
EVENT = struct.Struct("<64s64s1024sH")
VENUE = struct.Struct("<64s1034xH")
VEHICLE = struct.Struct("<64s128xI32s32s")
CHAN = struct.Struct("<" + (
    "IIII"      # prev, next, ptr donnees, nb d'echantillons
    "H"         # compteur
    "HHH"       # type, taille, frequence
    "hhhh"      # shift, mul, scale, dec
    "32s"       # nom
    "8s"        # nom court
    "12s"       # unite
    "40x"
))


def _s(text, size):
    return text.encode("ascii", "replace")[:size - 1]


def write_ld(path, chans, freq, when, driver, vehicle_id, venue, event, session, comment, details=""):
    """chans : liste de (nom, nom_court, unite, array('f'))."""
    n = len(chans)
    # Disposition des vrais fichiers i2 (blocs plus grands que les structures minimales,
    # le reste est rempli de zeros) : evite qu'i2 Pro lise des metadonnees de canaux a la place.
    event_ptr = HEAD.size            # 1762
    venue_ptr = 5078
    vehicle_ptr = 8098
    meta_ptr = 13384
    data_ptr = meta_ptr + n * CHAN.size

    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(HEAD.pack(
            0x40, meta_ptr, data_ptr, event_ptr,
            1, 0x4240, 0xF,
            0x1F44, b"ADL", 420, 0xADB0, n,
            when.strftime("%d/%m/%Y").encode(), when.strftime("%H:%M:%S").encode(),
            _s(driver, 64), _s(vehicle_id, 64), _s(venue, 64),
            0xC81A4, _s(comment, 64)))
        f.write(EVENT.pack(_s(event, 64), _s(session, 64), _s(details, 1024), venue_ptr))
        f.write(b"\0" * (venue_ptr - event_ptr - EVENT.size))
        f.write(VENUE.pack(_s(venue, 64), vehicle_ptr))
        f.write(b"\0" * (vehicle_ptr - venue_ptr - VENUE.size))
        f.write(VEHICLE.pack(_s(vehicle_id, 64), 0, _s("", 32), _s("", 32)))
        f.write(b"\0" * (meta_ptr - vehicle_ptr - VEHICLE.size))

        ptr = data_ptr
        for i, (name, short, unit, buf) in enumerate(chans):
            prev = meta_ptr + (i - 1) * CHAN.size if i else 0
            nxt = meta_ptr + (i + 1) * CHAN.size if i < n - 1 else 0
            ta, sz = (0x08, 8) if buf.typecode == "d" else (0x07, 4)     # float64 (GPS) ou float32
            f.write(CHAN.pack(prev, nxt, ptr, len(buf),
                              0x2EE1 + i, ta, sz, freq, 0, 1, 1, 0,
                              _s(name, 32), _s(short, 8), _s(unit, 12)))
            ptr += len(buf) * sz
        for _name, _short, _unit, buf in chans:
            if sys.byteorder == "big":
                buf = array("f", buf)
                buf.byteswap()
            f.write(buf.tobytes())
    os.replace(tmp, path)


# --------------------------------------------------------------------------
# InSim (TCP) : tours et temps intermediaires
# --------------------------------------------------------------------------
ISP_ISI, ISP_TINY, ISP_RST, ISP_NPL, ISP_LAP, ISP_SPX = 1, 3, 17, 21, 24, 25
TINY_NONE, TINY_NPL, TINY_RST = 0, 14, 19
ISI = struct.Struct("<BBBBHHBBH16s16s")     # 44 octets ; l'octet Size vaut 11 (= 44 / 4) sur le fil
LAP_PKT = struct.Struct("<BBBBIIHHBBBB")    # 20 octets
SPX_PKT = struct.Struct("<BBBBIIBBBB")      # 16 octets


def fmt_time(ms):
    ms = int(ms)
    m, r = divmod(ms, 60000)
    return "%d:%02d.%03d" % (m, r // 1000, r % 1000)


def lfs_text(raw):
    s = raw.split(b"\0")[0].decode("cp1252", "replace")
    return re.sub(r"\^[0-9A-Za-z]", "", s).strip()


class InSim:
    """Client InSim minimal : connexion TCP locale, reconnexion automatique."""

    def __init__(self, host, port, ver):
        self.host, self.port, self.ver = host, port, ver
        self.sock = None
        self.buf = b""
        self.next_try = 0.0
        self.t_conn = 0.0
        self.warned = False

    def poll_connect(self, now):
        if self.sock is not None or now < self.next_try:
            return
        self.next_try = now + 3.0
        try:
            s = socket.create_connection((self.host, self.port), timeout=0.2)
        except OSError:
            return
        s.setblocking(True)
        s.settimeout(1.0)
        try:
            s.sendall(ISI.pack(11, ISP_ISI, 1, 0, 0, 0, self.ver, 0, 0, b"", b"lfs2motec"))
            s.sendall(struct.pack("<BBBB", 1, ISP_TINY, 1, TINY_NPL))   # liste des pilotes (noms)
            s.sendall(struct.pack("<BBBB", 1, ISP_TINY, 2, TINY_RST))   # circuit
        except OSError:
            s.close()
            return
        s.setblocking(False)
        self.sock, self.buf, self.t_conn = s, b"", now
        print("\nInSim connecte (%s:%d)" % (self.host, self.port))

    def send(self, data):
        if self.sock is None:
            return
        try:
            self.sock.sendall(data)
        except (BlockingIOError, OSError):
            self.close()

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        quick = time.monotonic() - self.t_conn < 2.0
        self.sock = None
        self.next_try = time.monotonic() + 3.0
        if quick and not self.warned:
            self.warned = True
            print("\nInSim ferme aussitot par LFS : regarde le message affiche dans LFS. "
                  "Si c'est un probleme de version, essaie --insim-ver 9 (ou une autre valeur).")
        else:
            print("\nInSim deconnecte.")

    def read(self):
        """Retourne la liste des paquets complets recus."""
        if self.sock is None:
            return []
        try:
            data = self.sock.recv(4096)
        except BlockingIOError:
            return []
        except OSError:
            data = b""
        if not data:
            self.close()
            return []
        self.buf += data
        pkts = []
        while self.buf:
            size = self.buf[0] * 4
            if size < 4:                 # flux corrompu : on repart de zero
                self.buf = b""
                break
            if len(self.buf) < size:
                break
            pkts.append(self.buf[:size])
            self.buf = self.buf[size:]
        return pkts


def write_ldx(path, beacon_times_s):
    """Fichier .ldx (balises de tour lues par i2). Temps en microsecondes
    depuis le debut du .ld. Structure ecrite de memoire, non verifiee dans i2."""
    out = ['<?xml version="1.0"?>',
           '<LDXFile Locale="English_United Kingdom.1252" DefaultLocale="C" Version="1.6">',
           ' <Layers>',
           '  <Layer>',
           '   <MarkerBlock>',
           '    <MarkerGroup Name="Beacons" Index="2">']
    for i, t in enumerate(beacon_times_s, 1):
        out.append('     <Marker Version="100" ClassName="BCN" Name="Manual.%d" Flags="77" Time="%d"/>'
                   % (i, int(round(t * 1e6))))
    out += ['    </MarkerGroup>',
            '   </MarkerBlock>',
            '   <RangeBlock/>',
            '  </Layer>',
            ' </Layers>',
            '</LDXFile>', '']
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))


LAP_SPEC = [
    ("Lap Number", "LapNum", ""),
    ("Lap Time", "LapTime", "s"),
    ("Last Lap Time", "LastLap", "s"),
    ("Best Lap Time", "BestLap", "s"),
]


# --------------------------------------------------------------------------
# Session d'enregistrement
# --------------------------------------------------------------------------
def derivative(buf, rate):
    """Derivee centree d'un canal (unites/s)."""
    n = len(buf)
    out = array("f", [0.0]) * n
    if n >= 3:
        k = rate / 2.0
        for i in range(1, n - 1):
            out[i] = (buf[i + 1] - buf[i - 1]) * k
        out[0], out[n - 1] = out[1], out[n - 2]
    return out


class Session:
    def __init__(self, car, keys, rate):
        self.car = car
        self.keys = keys
        self.rate = rate
        self.started = datetime.datetime.now()
        self.buf = {k: array("d" if k in DOUBLE_KEYS else "f") for k in keys}
        self.n = 0
        self.path = None
        self.driver = ""
        self.venue = ""
        self.details = ""
        self.raw = {}
        self.swapped = False
        self.const = []
        self.map_path = ""
        self.t0 = time.monotonic()
        self.laps = []       # {"t": s dans le fichier, "ltime": ms, "etime": ms, "lapsdone": n}
        self.splits = []     # {"lap": n, "split": 1..3, "stime": ms}
        self.offset = None   # decalage entre le temps de LFS (ETime) et celui du fichier

    def sample(self, cur):
        for k, b in self.buf.items():
            b.append(cur[k])
        self.n += 1

    def refine(self, idx):
        """Affine l'instant de passage de ligne : cherche, dans la derniere seconde,
        le saut de 'Lap Distance' (retour vers 0). Sinon renvoie idx tel quel."""
        ld = self.buf.get("lapdist")
        if ld is None:
            return idx
        for i in range(min(idx, len(ld)) - 1, max(1, idx - self.rate) - 1, -1):
            if ld[i] < ld[i - 1] - 50.0:
                return i
        return idx

    def add_lap(self, ltime, etime, lapsdone):
        """Les balises sont placees a partir du temps ecoule exact fourni par LFS (ETime),
        ancre sur le premier passage de ligne : les temps au tour affiches par i2
        sont donc ceux de LFS a la milliseconde, pas ceux de l'horloge du PC."""
        measured = self.refine(self.n) / float(self.rate)
        if self.offset is None or abs(self.offset + etime / 1000.0 - measured) > 0.25:
            self.offset = measured - etime / 1000.0      # (re)ancrage : 1er tour, pause, redemarrage
        t = max(self.offset + etime / 1000.0, 0.0)
        self.laps.append({"t": t, "ltime": ltime, "etime": etime, "lapsdone": lapsdone})

    def add_split(self, split, stime):
        self.splits.append({"lap": len(self.laps) + 1, "split": split, "stime": stime})

    def lap_channels(self):
        n, rate = self.n, float(self.rate)
        num, cur, last, best = (array("f", [0.0]) * n for _ in range(4))
        laps = sorted(self.laps, key=lambda l: l["t"])
        k, start, lapno, lastv, bestv = 0, 0.0, 1, 0.0, 0.0
        for i in range(n):
            ts = i / rate
            while k < len(laps) and laps[k]["t"] <= ts + 1e-6:
                start = laps[k]["t"]
                lastv = laps[k]["ltime"] / 1000.0
                if lastv > 0 and (bestv == 0.0 or lastv < bestv):
                    bestv = lastv
                lapno += 1
                k += 1
            num[i], cur[i], last[i], best[i] = lapno, ts - start, lastv, bestv
        return [(LAP_SPEC[0][0], LAP_SPEC[0][1], LAP_SPEC[0][2], num),
                (LAP_SPEC[1][0], LAP_SPEC[1][1], LAP_SPEC[1][2], cur),
                (LAP_SPEC[2][0], LAP_SPEC[2][1], LAP_SPEC[2][2], last),
                (LAP_SPEC[3][0], LAP_SPEC[3][1], LAP_SPEC[3][2], best)]

    def write_csv(self, path):
        by_lap = {}
        for s in self.splits:
            by_lap.setdefault(s["lap"], {})[s["split"]] = s["stime"]
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write("tour;temps_ms;temps;temps_total_ms;split1_ms;split2_ms;split3_ms\n")
            for i, l in enumerate(sorted(self.laps, key=lambda l: l["t"]), 1):
                sp = by_lap.get(i, {})
                f.write("%d;%d;%s;%d;%s\n" % (
                    l["lapsdone"], l["ltime"], fmt_time(l["ltime"]), l["etime"],
                    ";".join(str(sp.get(j, "")) for j in (1, 2, 3))))

    def wheel_view(self):
        """Buffers a ecrire (copie), inversion avant/arriere detectee ?
        - l'angle brut des roues est en radians (verifie par sa plage) sinon en degres ;
        - les roues directrices sont celles dont l'angle varie le plus."""
        view = dict(self.buf)

        def mx(w):
            b = self.buf.get(w + "_steer")
            return max((abs(x) for x in b), default=0.0) if b else 0.0

        m = {w: mx(w) for w in WHEELS}
        unit = 57.29578 if max(m.values()) <= 2.0 else 1.0
        swap = (m["RL"] + m["RR"]) > 2.0 * (m["FL"] + m["FR"]) and (m["RL"] + m["RR"]) * unit > 2.0
        for w in WHEELS:
            b = self.buf.get(w + "_steer")
            if b:
                view[w + "_steer"] = array("f", (x * unit for x in b))
        front = ("RL", "RR") if swap else ("FL", "FR")
        if "steered" in view and all((f + "_steer") in view for f in front):
            p, q = view[front[0] + "_steer"], view[front[1] + "_steer"]
            view["steered"] = array("f", ((x + y) * 0.5 for x, y in zip(p, q)))
        return view, swap

    def write_resume(self, path, rows):
        end = self.n / float(self.rate)
        out = ["lfs2motec - resume de la session", "",
               "Voiture      : %s" % (self.car or "?"),
               "Circuit      : %s" % (self.venue or "?"),
               "Pilote       : %s" % (self.driver or "?"),
               "Details      : %s" % (self.details or "-"),
               "Duree        : %.1f s (%d echantillons a %d Hz)" % (end, self.n, self.rate),
               "Tours        : %d" % len(self.laps),
               "Roues inversees automatiquement : %s" % ("oui" if self.swapped else "non"),
               "Taille paquet OutGauge : %s octets" % (len(self.raw["gauge"]) if "gauge" in self.raw else "?"),
               "Taille paquet OutSim   : %s octets" % (len(self.raw["sim"]) if "sim" in self.raw else "?"),
               "", "%-24s %-6s %14s %14s %14s" % ("Canal", "Unite", "Min", "Max", "Moyenne")]
        for name, unit, lo, hi, avg in rows:
            out.append("%-24s %-6s %14.4f %14.4f %14.4f%s" % (name, unit, lo, hi, avg,
                                                            "   <- CONSTANT" if hi - lo < 1e-9 else ""))
        for k in ("gauge", "sim"):
            if k in self.raw:
                out += ["", "Premier paquet %s (hex) :" % ("OutGauge" if k == "gauge" else "OutSim")]
                h = self.raw[k].hex()
                out += [h[x:x + 96] for x in range(0, len(h), 96)]
        with open(path, "w", encoding="utf-8") as f:
            f.write("\n".join(out) + "\n")

    def write_map(self, path):
        """Carte du circuit (SVG, s'ouvre dans un navigateur) : tour le plus rapide, colore selon la vitesse."""
        from xml.sax.saxutils import escape
        px, py = self.buf.get("posx"), self.buf.get("posy")
        sp = self.buf.get("speed")
        if px is None or py is None or len(px) < 50:
            return False
        lo, hi, title = 0, len(px), "Session complete"
        if self.laps:
            laps = sorted(self.laps, key=lambda l: l["t"])
            best = None
            for k, l in enumerate(laps):
                start = laps[k - 1]["t"] if k else 0.0
                if l["ltime"] > 0 and l["t"] > start and (best is None or l["ltime"] < best[0]):
                    best = (l["ltime"], start, l["t"], l["lapsdone"])
            if best:
                lo = max(0, int(best[1] * self.rate))
                hi = min(len(px), int(best[2] * self.rate) + 1)
                title = "Tour %d - %s (le plus rapide)" % (best[3], fmt_time(best[0]))
        if hi - lo < 50:
            lo, hi, title = 0, len(px), "Session complete"
        while lo < hi - 1 and px[lo] == 0.0 and py[lo] == 0.0:     # echantillons avant l'arrivee d'OutSim
            lo += 1
        idx = list(range(lo, hi, max(1, (hi - lo) // 1500)))
        xs, ys = [px[i] for i in idx], [py[i] for i in idx]
        speeds = [sp[i] for i in idx] if sp is not None and len(sp) == len(px) else [0.0] * len(idx)
        vmax = max(speeds) or 1.0
        minx, maxx, miny, maxy = min(xs), max(xs), min(ys), max(ys)
        pad, top = 50.0, 40.0
        scale = (900.0 - 2 * pad) / max(maxx - minx, maxy - miny, 1.0)
        width = (maxx - minx) * scale + 2 * pad
        height = (maxy - miny) * scale + 2 * pad + top

        def pt(x, y):
            return pad + (x - minx) * scale, top + pad + (maxy - y) * scale

        bins = {}
        for j in range(len(idx) - 1):
            k = min(15, int(speeds[j] / vmax * 16))
            x1, y1 = pt(xs[j], ys[j])
            x2, y2 = pt(xs[j + 1], ys[j + 1])
            bins.setdefault(k, []).append("M%.1f %.1fL%.1f %.1f" % (x1, y1, x2, y2))
        sx, sy = pt(xs[0], ys[0])
        sub = " | ".join(x for x in (self.venue, self.car) if x)
        out = ['<?xml version="1.0" encoding="UTF-8"?>',
               '<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" '
               'font-family="Segoe UI, Arial, sans-serif">' % (width, height, width, height),
               '<rect width="100%" height="100%" fill="#14171c"/>',
               '<text x="%d" y="26" fill="#e8eaed" font-size="18" font-weight="bold">%s</text>' % (pad, escape(title)),
               '<text x="%d" y="44" fill="#9aa0a6" font-size="12">%s</text>' % (pad, escape(sub))]
        for k in sorted(bins):
            out.append('<path d="%s" fill="none" stroke="hsl(%d,85%%,50%%)" stroke-width="4" '
                       'stroke-linecap="round" stroke-linejoin="round"/>' % ("".join(bins[k]), int(240 * (1 - k / 15.0))))
        out.append('<circle cx="%.1f" cy="%.1f" r="7" fill="#ffffff" stroke="#000000" stroke-width="2"/>' % (sx, sy))
        out.append('<text x="%.1f" y="%.1f" fill="#ffffff" font-size="12">Depart</text>' % (sx + 11, sy - 9))
        out.append('<text x="%d" y="%d" fill="#9aa0a6" font-size="12">bleu = lent, rouge = rapide (max %d km/h)</text>'
                   % (pad, height - 14, vmax))
        out.append("</svg>")
        with open(path, "w", encoding="utf-8") as f:
            f.write("\n".join(out) + "\n")
        return True

    def save(self, outdir, driver, final=False):
        if self.path is None:
            car = "".join(c for c in (self.car or "car") if c.isalnum() or c in "-_") or "car"
            self.path = os.path.join(outdir, "LFS_%s_%s.ld" % (car, self.started.strftime("%Y%m%d_%H%M%S")))
        view, swap = self.wheel_view()
        self.swapped = swap
        tod0 = (self.started.hour * 3600 + self.started.minute * 60 + self.started.second
                + self.started.microsecond / 1e6)
        view["gpstime"] = array("d", (tod0 + i / float(self.rate) for i in range(self.n)))
        for w in WHEELS:
            d = view.get("damp_" + w)
            if d is not None:
                view["dampv_" + w] = derivative(d, self.rate)

        flip = {"RL": "FL", "RR": "FR", "FL": "RL", "FR": "RR"}

        def lab(key, text):
            if swap and key[:3] in ("RL_", "RR_", "FL_", "FR_"):
                return flip[key[:2]] + text[2:]
            if swap and key[:5] in ("damp_", "dampv") and text[-2:] in flip:
                return text[:-2] + flip[text[-2:]]
            return text

        chans = [(lab(key, name), lab(key, short), unit, view[key])
                 for key, name, short, unit in SPEC_ALL if key in view]
        if self.laps:
            chans += self.lap_channels()
        write_ld(self.path, chans, self.rate, self.started, driver or self.driver,
                 self.car or "LFS", self.venue or "Live for Speed", self.venue or "LFS", "Session",
                 (self.details or "lfs2motec")[:63], self.details)
        base = os.path.splitext(self.path)[0]
        if self.laps:
            end = self.n / float(self.rate)
            write_ldx(base + ".ldx", [min(l["t"], end) for l in sorted(self.laps, key=lambda l: l["t"])])
            self.write_csv(base + "_tours.csv")
        if final and self.n:
            rows, const = [], []
            for key, name, short, unit in SPEC_ALL:
                b = view.get(key)
                if not b:
                    continue
                lo, hi = min(b), max(b)
                rows.append((lab(key, name), unit, lo, hi, sum(b) / len(b)))
                if key in INTEREST and hi - lo < 1e-9:
                    const.append(lab(key, name))
            self.const = const
            self.write_resume(base + "_resume.txt", rows)
            self.map_path = base + "_carte.svg" if self.write_map(base + "_carte.svg") else ""
        return self.path


SPEC_ALL = SPEC + WHEEL_SPEC + DAMPER_SPEC + DAMPERV_SPEC + GPSTIME_SPEC


def udp_socket(host, port, label):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind((host, port))
    except OSError as e:
        sys.exit("Impossible d'ecouter %s sur %s:%d (%s). Un autre programme "
                 "(SimHub, Dash...) utilise peut-etre deja ce port." % (label, host, port, e))
    s.setblocking(False)
    return s


def main(argv=None, stop=None, state=None):
    ap = argparse.ArgumentParser(description="LFS OutGauge/OutSim -> MoTeC i2 (.ld)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--outsim-port", type=int, default=29997)
    ap.add_argument("--outgauge-port", type=int, default=29998)
    ap.add_argument("--outsim-opts", default="1ff", help="OutSim Opts de cfg.txt, en hexadecimal (defaut 1ff)")
    ap.add_argument("--rate", type=int, default=100, help="frequence d'echantillonnage en Hz (defaut 100)")
    ap.add_argument("--idle", type=float, default=15.0, help="secondes sans paquet avant de cloturer la session")
    ap.add_argument("--autosave", type=float, default=60.0, help="sauvegarde intermediaire toutes les N secondes (0 = off)")
    ap.add_argument("--outdir", default=".")
    ap.add_argument("--insim-port", type=int, default=29999,
                    help="port InSim (dans LFS : /insim=29999), necessaire pour les temps au tour")
    ap.add_argument("--insim-ver", type=int, default=9, help="version InSim annoncee a LFS (defaut 9)")
    ap.add_argument("--no-insim", action="store_true", help="ne pas utiliser InSim (donc pas de temps au tour)")
    ap.add_argument("--keep-on-restart", action="store_true",
                    help="ne pas couper la session quand LFS redemarre la course/le test")
    ap.add_argument("--driver", default="")
    ap.add_argument("--no-wheels", action="store_true", help="ne pas enregistrer les canaux par roue")
    ap.add_argument("--flip-glat", action="store_true", help="inverse le signe de G Lat")
    ap.add_argument("--flip-glong", action="store_true", help="inverse le signe de G Long")
    args = ap.parse_args(argv)

    opts = int(args.outsim_opts, 16)
    if opts == 0:
        sys.exit("OutSim Opts = 0 (ancien format) non gere : mets 'OutSim Opts 1ff' dans cfg.txt.")
    os.makedirs(args.outdir, exist_ok=True)

    keys = [k for k, _n, _s2, _u in SPEC]
    if not args.no_wheels and opts & OSO_WHEELS:
        keys += [k for k, _n, _s2, _u in WHEEL_SPEC + DAMPER_SPEC]
    cur = {k: 0.0 for k, _n, _s2, _u in SPEC_ALL}

    s_sim = udp_socket(args.host, args.outsim_port, "OutSim")
    s_gauge = udp_socket(args.host, args.outgauge_port, "OutGauge")
    print("En ecoute : OutSim %s:%d (opts %x) / OutGauge %s:%d" %
          (args.host, args.outsim_port, opts, args.host, args.outgauge_port))
    insim = None if args.no_insim else InSim(args.host, args.insim_port, args.insim_ver)
    if insim is not None:
        print("InSim : port %d. Dans LFS, tape  /insim=%d  (a refaire a chaque lancement de LFS)." %
              (args.insim_port, args.insim_port))
    else:
        print("InSim desactive : pas de temps au tour.")
    print("Lance LFS et roule." + ("" if stop is not None else " Ctrl+C pour terminer."))
    own_plid = 0
    names = {}
    info = {"track": ""}

    tick = 1.0 / args.rate
    sess = None
    next_tick = 0.0
    last_rx = 0.0
    last_save = 0.0
    last_status = 0.0
    cnt = {"sim": 0, "gauge": 0}
    rate_view = {"sim": 0, "gauge": 0}
    warned_size = False

    def do_save(final=False):
        npl = names.get(own_plid)
        parts = []
        if sess.car:
            parts.append("Car: %s" % sess.car)
        if npl:
            parts.append("Tyres RL/RR/FL/FR: %s" % ",".join(TYRE_NAMES.get(t, "?") for t in npl["tyres"]))
            parts.append("Added mass: %d kg" % npl["mass"])
            parts.append("Intake restriction: %d%%" % npl["tres"])
            parts.append("Start fuel: %d%%" % npl["fuel"])
            if not sess.driver:
                sess.driver = npl["name"]
        if info["track"]:
            parts.append("Track: %s" % info["track"])
            sess.venue = track_name(info["track"])
        sess.details = " | ".join(parts)
        return sess.save(args.outdir, args.driver, final)

    def finish(why):
        nonlocal sess
        if sess is None:
            return
        if sess.n < args.rate * 2:
            print("\nSession trop courte (%.1f s), ignoree." % (sess.n / args.rate))
        else:
            path = do_save(True)
            print("\nSession terminee (%s) : %s  [%.1f s, %d tours]" %
                  (why, path, sess.n / args.rate, len(sess.laps)))
            if insim is not None and not sess.laps:
                print("  Aucun tour recu : InSim connecte ? (/insim=%d dans LFS) Un tour complet est necessaire." %
                      args.insim_port)
            if sess.swapped:
                print("  Roues avant/arriere inversees automatiquement (d'apres l'angle de braquage).")
            if sess.const:
                print("  Canaux sans variation : %s  (details : %s_resume.txt)" %
                      (", ".join(sess.const), os.path.splitext(path)[0]))
            if sess.map_path:
                print("  Carte du circuit : %s" % sess.map_path)
        sess = None
        if state is not None:
            state["sess"] = None

    def start(car, now):
        nonlocal sess, next_tick, last_save
        for k in cur:
            cur[k] = 0.0
        sess = Session(car, keys, args.rate)
        next_tick = now
        last_save = now
        print("\nNouvelle session%s" % (" (voiture %s)" % car if car else ""))
        if state is not None:
            state["sess"] = sess

    def handle_insim(pkt):
        typ = pkt[1]
        if typ == ISP_TINY and len(pkt) >= 4 and pkt[3] == TINY_NONE:
            insim.send(struct.pack("<BBBB", 1, ISP_TINY, 0, TINY_NONE))      # reponse au keep-alive
        elif typ == ISP_NPL and len(pkt) >= 76:
            names[pkt[3]] = {"name": lfs_text(pkt[8:32]),
                             "car": pkt[40:44].split(b"\0")[0].decode("latin-1"),
                             "tyres": tuple(pkt[60:64]), "mass": pkt[64], "tres": pkt[65], "fuel": pkt[75]}
        elif typ == ISP_RST and len(pkt) >= 14:
            if pkt[2] == 0 and sess is not None and not args.keep_on_restart:   # ReqI 0 = vrai redemarrage
                finish("redemarrage LFS")
            info["track"] = lfs_text(pkt[8:14])
        elif typ == ISP_LAP and len(pkt) >= LAP_PKT.size and sess is not None:
            (_sz, _ty, _rq, plid, ltime, etime, laps, _fl, _z, _pen, _stops, _fuel) = LAP_PKT.unpack_from(pkt)
            if own_plid and plid != own_plid:
                return
            sess.add_lap(ltime, etime, laps)
            print("\nTour %d : %s" % (laps, fmt_time(ltime)))
        elif typ == ISP_SPX and len(pkt) >= SPX_PKT.size and sess is not None:
            (_sz, _ty, _rq, plid, stime, _etime, split, _pen, _stops, _fuel) = SPX_PKT.unpack_from(pkt)
            if own_plid and plid != own_plid:
                return
            sess.add_split(split, stime)

    try:
        while stop is None or not stop.is_set():
            now = time.monotonic()
            timeout = max(0.0, min(0.25, next_tick - now)) if sess else 0.25
            socks = [s_sim, s_gauge]
            if insim is not None:
                insim.poll_connect(now)
                if insim.sock is not None:
                    socks.append(insim.sock)
            readable, _, _ = select.select(socks, [], [], timeout)
            now = time.monotonic()

            for s in readable:
                if insim is not None and s is insim.sock:
                    for pkt in insim.read():
                        handle_insim(pkt)
                    continue
                while True:
                    try:
                        data, _addr = s.recvfrom(2048)
                    except BlockingIOError:
                        break
                    except ConnectionResetError:
                        continue
                    if s is s_gauge:
                        car, upd, plid = parse_gauge(data)
                        if upd is None:
                            continue
                        if sess is not None and sess.car and car and car != sess.car:
                            finish("changement de voiture")
                        if sess is None:
                            start(car, now)
                        elif not sess.car:
                            sess.car = car
                        cnt["gauge"] += 1
                        if plid:
                            own_plid = plid
                        sess.raw.setdefault("gauge", bytes(data))
                    else:
                        upd, complete = parse_outsim(data, opts, args.flip_glat, args.flip_glong)
                        if upd is None:
                            continue
                        if not complete and not warned_size:
                            warned_size = True
                            print("\nAttention : paquet OutSim de %d octets, plus court que prevu pour "
                                  "Opts %x. Verifie 'OutSim Opts' dans cfg.txt." % (len(data), opts))
                        if sess is None:
                            start("", now)
                        cnt["sim"] += 1
                        sess.raw.setdefault("sim", bytes(data))
                    cur.update(upd)
                    last_rx = now

            if sess is not None:
                if now - last_rx > args.idle:
                    finish("plus de donnees")
                elif now - last_rx > 0.5:
                    next_tick = now          # flux en pause : on ne remplit pas
                elif not (("sim" in sess.raw and "gauge" in sess.raw) or now - sess.t0 > 1.0):
                    next_tick = now          # on attend d'avoir recu OutGauge ET OutSim (sinon zeros parasites)
                else:
                    k = 0
                    while now >= next_tick and k < 20:
                        sess.sample(cur)
                        next_tick += tick
                        k += 1
                    if now >= next_tick:
                        next_tick = now + tick
                    if args.autosave > 0 and now - last_save >= args.autosave and sess.n:
                        do_save()
                        last_save = now

            if now - last_status >= 1.0:
                rate_view = dict(cnt)
                cnt["sim"] = cnt["gauge"] = 0
                last_status = now
                if sess is not None:
                    st = "off" if insim is None else ("ok" if insim.sock else "NON CONNECTE")
                    sys.stdout.write("\r[REC] %6.1f s | OutGauge %3d/s | OutSim %3d/s | InSim %s | tours %d   " %
                                     (sess.n / args.rate, rate_view["gauge"], rate_view["sim"], st, len(sess.laps)))
                else:
                    sys.stdout.write("\r[attente de LFS...]                                  ")
                sys.stdout.flush()
        finish("arret")
    except KeyboardInterrupt:
        finish("Ctrl+C")
    finally:
        for sk in (s_sim, s_gauge):
            sk.close()
        if insim is not None and insim.sock is not None:
            insim.sock.close()


# --------------------------------------------------------------------------
# Interface graphique (double-clic sur le fichier .pyw, sans argument)
# --------------------------------------------------------------------------
def _alert(title, text):
    """Affiche un message meme sans console (double-clic sur le .pyw)."""
    try:
        if sys.platform.startswith("win"):
            import ctypes
            ctypes.windll.user32.MessageBoxW(0, text, title, 0x10)
            return
    except Exception:
        pass
    sys.stderr.write("%s\n%s\n" % (title, text) if sys.stderr else "")


def gui():
    import json
    import queue
    import subprocess
    import threading
    import traceback
    try:
        import tkinter as tk
        from tkinter import filedialog, messagebox
    except ImportError:
        raise RuntimeError("Tkinter n'est pas installe avec ce Python.\n"
                           "Reinstalle Python depuis python.org (installation standard, avec tcl/tk).")

    cfg_path = os.path.join(os.path.expanduser("~"), ".lfs2motec.json")
    cfg = {"outdir": os.path.join(os.path.expanduser("~"), "Documents", "LFS_Telemetrie"),
           "driver": "", "auto": False}
    try:
        with open(cfg_path, encoding="utf-8") as f:
            cfg.update(json.load(f))
    except (OSError, ValueError):
        pass

    q = queue.Queue()
    run = {"thread": None, "stop": None, "state": {}}
    drawn = {"sess": None, "n": 0}

    class Out:
        """Remplace sys.stdout pendant l'enregistrement : les messages vont dans la fenetre."""
        def write(self, text):
            if "\r" in text:
                q.put(("status", text.split("\r")[-1].strip()))
            elif text.strip():
                q.put(("log", text.strip("\n")))
            return len(text)

        def flush(self):
            pass

    root = tk.Tk()
    root.title("LFS -> MoTeC")
    root.geometry("560x680")
    root.minsize(480, 600)

    tk.Label(root, text="Live for Speed  ->  MoTeC i2", font=("Segoe UI", 15, "bold")).pack(pady=(12, 0))
    tk.Label(root, text="Une fois dans LFS, tape  /insim=29999  pour avoir les temps au tour.",
             fg="#555555").pack(pady=(0, 6))

    frm = tk.Frame(root)
    frm.pack(fill="x", padx=12, pady=4)
    frm.columnconfigure(0, weight=1)
    tk.Label(frm, text="Dossier des fichiers :").grid(row=0, column=0, sticky="w")
    v_dir = tk.StringVar(value=cfg["outdir"])
    tk.Entry(frm, textvariable=v_dir).grid(row=1, column=0, sticky="ew")
    tk.Label(frm, text="Nom du pilote (facultatif) :").grid(row=2, column=0, sticky="w", pady=(8, 0))
    v_drv = tk.StringVar(value=cfg["driver"])
    tk.Entry(frm, textvariable=v_drv).grid(row=3, column=0, sticky="ew")
    v_auto = tk.BooleanVar(value=bool(cfg["auto"]))
    tk.Checkbutton(root, text="Demarrer automatiquement a l'ouverture", variable=v_auto).pack(anchor="w", padx=12)

    btn = tk.Button(root, text="DEMARRER", font=("Segoe UI", 13, "bold"), bg="#2e8b57", fg="white",
                    height=2, command=lambda: toggle())
    btn.pack(fill="x", padx=12, pady=8)
    v_status = tk.StringVar(value="Arrete")
    tk.Label(root, textvariable=v_status, font=("Consolas", 10, "bold"), wraplength=530,
             justify="left").pack(fill="x", padx=12)
    canvas = tk.Canvas(root, width=300, height=220, bg="#1e1e1e", highlightthickness=0)
    canvas.pack(pady=6)
    log = tk.Text(root, height=9, state="disabled", wrap="word")
    log.pack(fill="both", expand=True, padx=12, pady=(0, 4))
    tk.Button(root, text="Ouvrir le dossier des fichiers", command=lambda: open_dir()).pack(pady=(0, 10))

    def add_log(text):
        log.config(state="normal")
        log.insert("end", text + "\n")
        log.see("end")
        log.config(state="disabled")

    def save_cfg():
        try:
            with open(cfg_path, "w", encoding="utf-8") as f:
                json.dump({"outdir": v_dir.get().strip(), "driver": v_drv.get().strip(),
                           "auto": bool(v_auto.get())}, f)
        except OSError:
            pass

    def browse():
        d = filedialog.askdirectory(initialdir=v_dir.get() or ".")
        if d:
            v_dir.set(d)

    tk.Button(frm, text="Parcourir...", command=browse).grid(row=1, column=1, padx=(6, 0))

    def open_dir():
        d = v_dir.get().strip() or "."
        try:
            os.makedirs(d, exist_ok=True)
            if sys.platform.startswith("win"):
                os.startfile(d)
            elif sys.platform == "darwin":
                subprocess.Popen(["open", d])
            else:
                subprocess.Popen(["xdg-open", d])
        except Exception as e:
            messagebox.showerror("LFS -> MoTeC", str(e))

    def worker(argv, stop, state):
        old = sys.stdout
        sys.stdout = Out()
        try:
            main(argv, stop, state)
        except SystemExit as e:
            q.put(("error", str(e.code) if e.code not in (None, 0) else ""))
        except Exception:
            q.put(("error", traceback.format_exc()))
        finally:
            sys.stdout = old
            q.put(("done", ""))

    def do_start():
        argv = ["--outdir", v_dir.get().strip() or ".", "--driver", v_drv.get().strip()]
        stop = threading.Event()
        run["stop"], run["state"] = stop, {}
        t = threading.Thread(target=worker, args=(argv, stop, run["state"]), daemon=True)
        run["thread"] = t
        t.start()
        btn.config(text="ARRETER", bg="#b22222")
        v_status.set("En attente de LFS...")
        save_cfg()

    def toggle():
        if run["thread"] is None:
            do_start()
        else:
            run["stop"].set()
            btn.config(text="Ecriture du fichier...", state="disabled")

    def on_done():
        run["thread"] = None
        btn.config(text="DEMARRER", bg="#2e8b57", state="normal")
        v_status.set("Arrete")

    def draw_map():
        sess = run["state"].get("sess")
        if sess is None:
            return
        px, py = sess.buf.get("posx"), sess.buf.get("posy")
        n = min(len(px), len(py)) if px is not None and py is not None else 0
        if n < 20 or (drawn["sess"] is sess and n - drawn["n"] < 50):
            return
        drawn["sess"], drawn["n"] = sess, n
        step = max(1, n // 800)
        xs, ys = list(px[0:n:step]), list(py[0:n:step])
        minx, maxx, miny, maxy = min(xs), max(xs), min(ys), max(ys)
        w, h, pad = 300.0, 220.0, 12.0
        scale = min((w - 2 * pad) / max(maxx - minx, 1.0), (h - 2 * pad) / max(maxy - miny, 1.0))
        ox = (w - (maxx - minx) * scale) / 2.0
        oy = (h - (maxy - miny) * scale) / 2.0
        pts = []
        for x, y in zip(xs, ys):
            pts += [ox + (x - minx) * scale, h - (oy + (y - miny) * scale)]
        canvas.delete("all")
        if len(pts) >= 4:
            canvas.create_line(*pts, fill="#4fc3f7", width=2)
        canvas.create_oval(pts[-2] - 4, pts[-1] - 4, pts[-2] + 4, pts[-1] + 4, fill="#ff5252", outline="")

    def poll():
        try:
            while True:
                kind, text = q.get_nowait()
                if kind == "status":
                    v_status.set(text)
                elif kind == "log":
                    add_log(text)
                elif kind == "error":
                    if text:
                        add_log("ERREUR : " + text)
                        messagebox.showerror("LFS -> MoTeC", text[-600:])
                elif kind == "done":
                    on_done()
        except queue.Empty:
            pass
        try:
            draw_map()
        except Exception:
            pass
        root.after(300, poll)

    def on_close():
        save_cfg()
        if run["thread"] is not None:
            run["stop"].set()
            run["thread"].join(timeout=8)
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    add_log("Pret. Clique sur DEMARRER puis lance LFS et roule.")
    root.after(300, poll)
    if cfg.get("auto"):
        root.after(600, do_start)
    root.mainloop()


if __name__ == "__main__":
    if len(sys.argv) > 1:
        main()
    else:
        try:
            gui()
        except Exception:
            import traceback
            err = traceback.format_exc()
            log_path = os.path.join(os.path.expanduser("~"), "lfs2motec_erreur.txt")
            try:
                with open(log_path, "w", encoding="utf-8") as f:
                    f.write("Python %s\n\n%s" % (sys.version, err))
            except OSError:
                log_path = "(impossible d'ecrire le fichier d'erreur)"
            _alert("LFS -> MoTeC : erreur au demarrage",
                   "%s\n\nDetails enregistres dans :\n%s" % (err.strip().splitlines()[-1], log_path))

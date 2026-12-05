#!/usr/bin/env python3
"""Etkileşimli izleme: MuJoCo penceresinde hazır denetleyiciyi gerçek zamanlı izle (ekran gerekir).
Fareyle döndür/yakınlaştır; çift tıkla bir cismi seç, Ctrl+sağ sürükle ile it (küpü banttan düşürmeyi dene).

  python3 ornekler/izle.py
"""
import os
import sys
import time
from pathlib import Path

os.environ["MUJOCO_GL"] = "glfw"   # pencere (GLFW) açılacak: robot kamerası da aynı altyapıyla çizilmeli, EGL ile karışmaz
sys.path.insert(0, str(Path(__file__).resolve().parent))
import mujoco.viewer  # noqa: E402

import kosu  # noqa: E402

gorunum = {}


def kare(tw):
    if "v" not in gorunum:
        gorunum["v"] = mujoco.viewer.launch_passive(tw.m, tw.d)
        gorunum["t0"] = time.time() - tw.t
    v = gorunum["v"]
    if not v.is_running():
        raise SystemExit
    gecikme = tw.t - (time.time() - gorunum["t0"])   # gerçek zamana kilitle
    if gecikme > 0:
        time.sleep(gecikme)
        v.sync()


r = kosu.bolum(seed=0, sure=120, kare_cb=kare)
print(f"teslim {r['teslim']} / {r['kup']}")

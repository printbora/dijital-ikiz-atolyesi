"""Ortak koşu yardımcısı: ikizi kur, denetleyiciyi bir bölüm (episode) boyunca çalıştır, sonucu say."""
from __future__ import annotations

import collections
import os
import sys
from pathlib import Path

KOK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KOK))
if sys.platform.startswith("linux"):                # Linux: ekransız GPU çizimi (Windows/macOS kendi varsayılanını kullanır)
    os.environ.setdefault("MUJOCO_GL", "egl")

from cell.api import SimCell, camera_extrinsic  # noqa: E402
from dobot_twin.params import TwinParams  # noqa: E402
from dobot_twin.sim import DobotTwin  # noqa: E402


def bolum(params: TwinParams | None = None, seed: int = 0, sure: float = 60.0, kup: int = 6,
          denetleyici=None, kare_cb=None, ikiz_ayar=None):
    """Bir bölüm koşar. Dönen sözlük: olay sayıları + ilk teslim süresi + olay listesi."""
    if denetleyici is None:
        from cell import controller_baseline as denetleyici
    tw = DobotTwin(params or TwinParams.fablab())
    tw.reset(seed)
    T_nominal = camera_extrinsic(tw)                # denetleyicinin "bildiği" kamera konumu (kalibrasyon sonucu)
    if ikiz_ayar is not None:                       # modeli kurduktan sonra değiştir (sürtünme, GERÇEK kamera kayması...)
        ikiz_ayar(tw)
        tw.reset(seed)
    tw.schedule_parts(n=kup)
    hucre = SimCell(tw, T_nominal)
    if kare_cb is not None:                         # her adımda çağrılır (video için)
        eski = tw.step

        def step(dt=None):
            eski(dt)
            kare_cb(tw)
        tw.step = step
    try:
        denetleyici.run(hucre, sure)
    finally:
        tw.close()                                  # EGL çizicisini düzgün kapat
    say = collections.Counter(e.kind for e in tw.events)
    teslim = [e.t for e in tw.events if e.kind == "delivered"]
    return {"say": dict(say), "teslim": say.get("delivered", 0), "kup": kup, "sure": round(tw.t, 1),
            "ilk_teslim_s": round(teslim[0], 1) if teslim else None, "alarm": tw.alarm,
            "olaylar": [(round(e.t, 2), e.kind, e.part, e.info) for e in tw.events]}

#!/usr/bin/env python3
"""deneyler/*.json sonuçlarından OZET.md üretir ve IKIZ_REHBERI.md'deki özet tabloyu günceller.

  python3 deneyler/ozet.py
"""
import json
from pathlib import Path

BURASI = Path(__file__).resolve().parent
KOK = BURASI.parent
KAYIP = ("ezilen", "vakum tutmadı", "banttan düşen", "düşürülen", "yanlış kutu", "çarpılan", "kol alarmı")


def ana_kayip(s):
    k = {a: s[a] for a in KAYIP if s.get(a)}
    return ", ".join(f"{a} {v}" for a, v in sorted(k.items(), key=lambda x: -x[1])[:2]) or "—"


def main():
    liste = json.loads((BURASI / "hazir.json").read_text())
    ozet = ["# Deney sonuçları: neyi değiştirirsen ne olur?", "",
            "`python3 ornekler/deney.py --hazir` ile üretildi. Her değer 5 tohum (farklı rastgele senaryo) × 6 küp × 80 s simülasyon zamanı = 30 küp; 1-2 küplük fark gürültüdür.",
            "Denetleyici her yerde aynı: `cell/controller_baseline.py` (dur-kalk, kameradan algılama).",
            "\"vakum tutmadı\" sayısı **deneme** sayısıdır: vantuz küpe değip tutamadığında saniyede bir kaydedilir.",
            "\"sim hızı\" paralel koşuda ölçüldü, yalnız değerler arasında karşılaştırma içindir.", ""]
    satirlar_rehber = ["| Değiştirilen | Değerler → teslim % | Baskın kayıp (en kötü değerde) | Ders |", "|---|---|---|---|"]
    for d in liste:
        ad = d["ayar"].replace(".", "_")
        j = BURASI / f"{ad}.json"
        if not j.exists():
            continue
        r = json.loads(j.read_text())
        ss = r["satirlar"]
        md = (BURASI / f"{ad}.md").read_text()
        if d.get("ne") and not md.startswith("**"):
            md = f"**{d['ne']}**\n\n" + md
            (BURASI / f"{ad}.md").write_text(md)
        ozet += [f"## `{d['ayar']}`", "", md.strip(), "", f"![{d['ayar']}]({ad}.png)", ""]
        if d.get("yorum"):
            ozet += [f"**Yorum:** {d['yorum']}", ""]
        dizi = " · ".join(f"{s['deger']:g}→{100 * s['teslim_orani']:.0f}" for s in ss)
        kotu = min(ss, key=lambda s: s["teslim_orani"])
        satirlar_rehber.append(f"| `{d['ayar']}` | {dizi} | {ana_kayip(kotu)} | {d.get('ders', '')} |")
    (BURASI / "OZET.md").write_text("\n".join(ozet) + "\n")
    tablo = "\n".join(satirlar_rehber)
    rehber = KOK / "IKIZ_REHBERI.md"
    s = rehber.read_text()
    bas, son = "<!-- OZET_TABLO -->", "<!-- /OZET_TABLO -->"
    if son in s:
        s = s[:s.index(bas)] + bas + "\n" + tablo + "\n" + s[s.index(son):]
    else:
        s = s.replace(bas, bas + "\n" + tablo + "\n" + son)
    rehber.write_text(s)
    print(tablo)


if __name__ == "__main__":
    main()

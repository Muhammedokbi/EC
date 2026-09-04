#!/usr/bin/env python3
"""
Canli arayuz kapanirken rota videosu/fotografi olusturulamamissa (ör. cift
Ctrl+C ile kesintiye ugramissa), sonradan log_tam/*.csv dosyasindan ayni
foto/video ciktisini uretmek icin. arayuz.py'deki HaritaPaneli.veri_ekle,
Arayuz._rota_kaydi_ekle ve Arayuz._rota_disa_aktar ile ayni matematik/cizim
mantigini CSV uzerinden tekrar oynatir.

Kullanim:
    python3 rota_csv_ile_olustur.py log_tam/telemetri_2026-09-04_12-00-49.csv
"""
import csv
import math
import os
import sys

import numpy as np
import cv2
from PIL import Image, ImageDraw

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_ROTA_KLASORU = os.path.join(BASE_DIR, "log_rota")

OLCEK_PIKSEL_METRE = 8.0
DINGIL_MESAFESI = 1.70
HIZLANMA_ESIGI = 5.0
SICAKLIK_ALARM_ESIGI = 60
SICAKLIK_ALANLARI = ("kabin", "bagajt", "sagmotor", "solmotor",
                      "sagmotors", "solmotors", "bat1", "bat2", "bat3")


def sayi(deger, varsayilan=0.0):
    try:
        return float(deger)
    except (TypeError, ValueError):
        return varsayilan


def rota_kaydi_olustur(csv_yol):
    x = y = yon = toplam_mesafe = 0.0
    harita_son_zaman_ms = None

    onceki_hiz = 0.0
    onceki_zaman_ms = None
    ilk_zaman_ms = None

    rota_kayit = []

    with open(csv_yol, "r", encoding="utf-8") as f:
        okuyucu = csv.DictReader(f, delimiter=";")
        for satir in okuyucu:
            zaman_ms = int(sayi(satir.get("zaman_ms"), 0))
            if ilk_zaman_ms is None:
                ilk_zaman_ms = zaman_ms

            # ---- HaritaPaneli.veri_ekle ile ayni bisiklet modeli ----
            if harita_son_zaman_ms is not None and zaman_ms > harita_son_zaman_ms:
                dt = (zaman_ms - harita_son_zaman_ms) / 1000.0
            else:
                dt = 0.15
            harita_son_zaman_ms = zaman_ms
            dt = min(dt, 0.5)

            hiz_ms = sayi(satir.get("aracHiz")) / 3.6
            direksiyon = sayi(satir.get("direksiyon"), 100.0)
            saga_aci = max(-40.0, min(40.0, (100.0 - direksiyon) * 0.4))

            if hiz_ms > 0.01:
                yon_hizi = (hiz_ms / DINGIL_MESAFESI) * math.tan(math.radians(saga_aci))
                yon += yon_hizi * dt
                x += hiz_ms * math.sin(yon) * dt
                y -= hiz_ms * math.cos(yon) * dt
                toplam_mesafe += hiz_ms * dt

            # ---- Arayuz._rota_kaydi_ekle ile ayni esikler ----
            hiz = sayi(satir.get("aracHiz"))
            if onceki_zaman_ms is not None and zaman_ms > onceki_zaman_ms:
                dt2 = (zaman_ms - onceki_zaman_ms) / 1000.0
            else:
                dt2 = 0.1
            onceki_zaman_ms = zaman_ms

            hizlanma = dt2 > 0 and ((hiz - onceki_hiz) / dt2) > HIZLANMA_ESIGI
            onceki_hiz = hiz

            fren = satir.get("frenKontrol") == "1"

            sicaklik_alarm = (satir.get("asiriSicaklikKapatma") == "1"
                               or satir.get("izoleAlarm") == "1")
            if not sicaklik_alarm:
                for alan in SICAKLIK_ALANLARI:
                    if sayi(satir.get(alan)) >= SICAKLIK_ALARM_ESIGI:
                        sicaklik_alarm = True
                        break

            gecen_s = (zaman_ms - ilk_zaman_ms) / 1000.0
            rota_kayit.append((x, y, gecen_s, fren, hizlanma, sicaklik_alarm, hiz))

    return rota_kayit, toplam_mesafe


def rota_disa_aktar(rota_kayit, toplam_mesafe, damga):
    if len(rota_kayit) < 2:
        print("Rota kaydi yetersiz, foto/video olusturulmadi.")
        return

    os.makedirs(LOG_ROTA_KLASORU, exist_ok=True)
    xs = [p[0] for p in rota_kayit]
    ys = [p[1] for p in rota_kayit]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    genislik_m = max(max_x - min_x, 5.0)
    yukseklik_m = max(max_y - min_y, 5.0)

    kenar_px = 900
    pay_px = 70
    olcek = (kenar_px - 2 * pay_px) / max(genislik_m, yukseklik_m)
    resim_genislik = max(int(genislik_m * olcek + 2 * pay_px), 400)
    resim_yukseklik = max(int(yukseklik_m * olcek + 2 * pay_px), 400)

    def eksene(px, py):
        return (pay_px + (px - min_x) * olcek, pay_px + (py - min_y) * olcek)

    def segment_rengi(fren, hizlanma):
        if fren:
            return "#c0392b"
        if hizlanma:
            return "#f39c12"
        return "#66d9ef"

    n = len(rota_kayit)
    fps = 30
    toplam_sure_s = rota_kayit[-1][2]
    hedef_video_s = min(max(toplam_sure_s / 20.0, 4.0), 25.0)
    toplam_kare = max(int(fps * hedef_video_s), 10)

    video_yol = os.path.join(LOG_ROTA_KLASORU, f"rota_video_{damga}.mp4")
    yazici = cv2.VideoWriter(video_yol, cv2.VideoWriter_fourcc(*"mp4v"), fps,
                              (resim_genislik, resim_yukseklik))

    taban = Image.new("RGB", (resim_genislik, resim_yukseklik), "#1e1e1e")
    taban_cizim = ImageDraw.Draw(taban)
    onceki_index = 0
    video_calisiyor = yazici.isOpened()

    for kare_no in range(toplam_kare):
        hedef_index = min(n - 1, max(1, round((kare_no + 1) / toplam_kare * (n - 1))))
        for i in range(onceki_index + 1, hedef_index + 1):
            x0, y0 = rota_kayit[i - 1][:2]
            x1, y1, _, fren1, hiz1, _, _ = rota_kayit[i]
            taban_cizim.line([eksene(x0, y0), eksene(x1, y1)],
                              fill=segment_rengi(fren1, hiz1), width=3)
        onceki_index = hedef_index

        if video_calisiyor:
            kare_img = taban.copy()
            kare_cizim = ImageDraw.Draw(kare_img)
            cx, cy = eksene(*rota_kayit[min(hedef_index, n - 1)][:2])
            r = 7
            kare_cizim.ellipse([cx - r, cy - r, cx + r, cy + r], fill="#e10600",
                                outline="#ffffff")
            gecen = rota_kayit[min(hedef_index, n - 1)][2]
            kare_cizim.text((10, 10), f"{gecen:5.1f} s", fill="#ffffff")
            yazici.write(cv2.cvtColor(np.array(kare_img), cv2.COLOR_RGB2BGR))

    if video_calisiyor:
        yazici.release()
        print(f"Rota videosu: {video_yol}")
    else:
        print("Video yazici acilamadi, video atlandi (foto yine olusturulacak).")

    foto = taban.copy()
    foto_cizim = ImageDraw.Draw(foto)
    for (px, py, _, _, _, alarm, _) in rota_kayit:
        if alarm:
            ax, ay = eksene(px, py)
            r = 4
            foto_cizim.ellipse([ax - r, ay - r, ax + r, ay + r],
                                fill="#ff0033", outline="#ffffff")

    px0, py0 = eksene(*rota_kayit[0][:2])
    foto_cizim.ellipse([px0 - 6, py0 - 6, px0 + 6, py0 + 6], fill="#2ecc71", outline="#ffffff")
    pxs, pys = eksene(*rota_kayit[-1][:2])
    foto_cizim.ellipse([pxs - 7, pys - 7, pxs + 7, pys + 7], fill="#e10600", outline="#ffffff")

    lejant = [("#66d9ef", "Normal"), ("#c0392b", "Fren"),
              ("#f39c12", "Hizlanma"), ("#ff0033", "Sicaklik/Izole Alarm"),
              ("#2ecc71", "Baslangic"), ("#e10600", "Bitis")]
    ly = 8
    for renk, etiket in lejant:
        foto_cizim.rectangle([8, ly, 22, ly + 12], fill=renk)
        foto_cizim.text((28, ly), etiket, fill="#ffffff")
        ly += 16

    max_hiz = max(p[6] for p in rota_kayit)
    baslik = (f"Mesafe: {toplam_mesafe:.1f} m | "
              f"Max hiz: {max_hiz:.1f} km/h | Sure: {toplam_sure_s:.0f} s")
    foto_cizim.text((8, resim_yukseklik - 16), baslik, fill="#ffffff")

    foto_yol = os.path.join(LOG_ROTA_KLASORU, f"rota_{damga}.png")
    foto.save(foto_yol)
    print(f"Rota fotografi: {foto_yol}")


def main():
    if len(sys.argv) < 2:
        print("Kullanim: python3 rota_csv_ile_olustur.py <log_tam/telemetri_...csv>")
        sys.exit(1)

    csv_yol = sys.argv[1]
    dosya_adi = os.path.splitext(os.path.basename(csv_yol))[0]
    damga = dosya_adi.replace("telemetri_", "")

    rota_kayit, toplam_mesafe = rota_kaydi_olustur(csv_yol)
    print(f"{len(rota_kayit)} nokta okundu.")
    rota_disa_aktar(rota_kayit, toplam_mesafe, damga)


if __name__ == "__main__":
    main()

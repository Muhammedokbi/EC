#!/usr/bin/env python3
"""
Arac kontrol (Teensy) telemetrisini USB seri porttan okuyup canli bir
grafik arayuzde (tkinter) gosterir.

Kullanim:
    python3 arayuz.py                  # portu otomatik bulmaya calisir
    python3 arayuz.py /dev/ttyACM0     # portu elle belirt
"""
import os
import sys
import glob
import math
import time
import queue
import threading
from datetime import datetime
import tkinter as tk
from tkinter import ttk

import serial
import serial.tools.list_ports

# Rota fotografi/videosu opsiyonel: bu kutuphaneler yoksa telemetri/log
# islevleri yine calisir, sadece kapanista rota disa aktarilmaz.
try:
    import numpy as np
    import cv2
    from PIL import Image, ImageDraw
    _ROTA_DISA_AKTARIM_VAR = True
except ImportError:
    _ROTA_DISA_AKTARIM_VAR = False

BAUD = 115200

# ---- CSV kaydi (iki ayri dosya) ----
# Her calistirmada essiz isimli iki dosya acilir, gelen HER telemetri
# paketi ikisine de birer satir olarak eklenir:
#   log_istenilen/ -> sartnamenin (madde 9.2.f) istedigi 5 alan
#   log_tam/       -> telemetride bulunan TUM alanlar (~54 alan)
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_ISTENILEN_KLASORU = os.path.join(BASE_DIR, "log_istenilen")
LOG_TAM_KLASORU = os.path.join(BASE_DIR, "log_tam")
LOG_ROTA_KLASORU = os.path.join(BASE_DIR, "log_rota")
LOG_EXCEL_KLASORU = os.path.join(BASE_DIR, "log_excel")
WH_PAKET_KAPASITE = 6900  # batarya paketinin gercek toplam enerji kapasitesi (Wh)

# AnaBeyinTEENSY.ino -> telemetri_yaz() ile AYNI SIRADA olmali
# (EDiferansiyel/direksiyon/hiz alanlari firmware'de hala gonderiliyor,
# bu yuzden burada da bulunmak zorunda - yoksa len(parcalar) != len(ALANLAR)
# olur ve TUM paketler sessizce atilir.)
ALANLAR = [
    "zaman_ms", "aracHiz", "bpaketi", "BatVolt", "BatCap",
    "gazPedalHam", "dAci", "BatAkim",
    "SolPWM", "SolRPM", "mappedSol",
    "SagPWM", "SagRPM", "mappedSag",
    "kabin", "bagajt", "direksiyonHam",
    "sagmotor", "solmotor", "sagmotors", "solmotors", "KK",
    "duman", "izolasyon", "paketNo",
    "frenKontrol", "cruiseActive", "cruisePWM", "targetRPM", "mevcutRPM",
    "EDiferansiyel",
    "sagKapi", "solKapi", "bagajKapi", "kaput",
    "voltLimit", "capLimit", "akimLimit", "hizLimit", "isiLimit",
    "gazLimit", "izLimit",
    "izoleVoltaj", "izoleDirencKOhm", "izoleOK", "izoleAlarm",
    "asiriSicaklikKapatma",
    "direksiyon", "hiz",
    "bat1", "bat2", "bat3", "mappedBat", "ibreHiz",
]

BOOL_ALANLAR = {
    "frenKontrol", "cruiseActive",
    "sagKapi", "solKapi", "bagajKapi", "kaput",
    "izoleOK", "izoleAlarm", "asiriSicaklikKapatma",
}


def portu_bul():
    adaylar = glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    if adaylar:
        return adaylar[0]
    portlar = list(serial.tools.list_ports.comports())
    if portlar:
        return portlar[0].device
    return None


class SeriOkuyucu(threading.Thread):
    def __init__(self, port: str, kuyruk: queue.Queue):
        super().__init__(daemon=True)
        self.port = port
        self.kuyruk = kuyruk
        self.durdur = threading.Event()

    def run(self):
        try:
            ser = serial.Serial(self.port, BAUD, timeout=1)
        except serial.SerialException as e:
            self.kuyruk.put(("hata", f"Port acilamadi: {e}"))
            return

        self.kuyruk.put(("durum", f"Baglandi: {self.port}"))
        with ser:
            while not self.durdur.is_set():
                try:
                    satir = ser.readline().decode("utf-8", errors="ignore").strip()
                except serial.SerialException as e:
                    self.kuyruk.put(("hata", f"Baglanti koptu: {e}"))
                    return
                if satir.startswith("#") and satir.endswith("*"):
                    parcalar = satir[1:-1].split(";")
                    if len(parcalar) == len(ALANLAR):
                        veri = dict(zip(ALANLAR, parcalar))
                        self.kuyruk.put(("veri", veri))


class HaritaPaneli(tk.Canvas):
    """
    Araci merkezde tutan, hiz + direksiyon acisindan (bisiklet modeli ile)
    canli konum/rota kestirimi yapan mini harita. GPS yok; sadece aracHiz
    (encoder tabanli) ve direksiyon acisindan turetilen bir tahmindir.
    """
    OLCEK = 8.0             # piksel / metre
    DINGIL_MESAFESI = 1.70  # m - firmware'deki arabaUzunlugu ile ayni

    def __init__(self, master, genislik=260, yukseklik=260, **kw):
        super().__init__(master, width=genislik, height=yukseklik, bg="#111114",
                          highlightthickness=0, **kw)
        self.genislik = genislik
        self.yukseklik = yukseklik
        self.cx = genislik / 2
        self.cy = yukseklik / 2

        self.x = 0.0
        self.y = 0.0
        self.yon = 0.0  # radyan, 0 = yukari (kuzey), pozitif = saga donus
        self.toplam_mesafe = 0.0
        self.iz = [(0.0, 0.0)]
        self._son_zaman_ms = None

        self._izgara_ciz()
        self.iz_cizgisi = self.create_line(0, 0, 0, 0, fill="#66d9ef", width=2, smooth=True)
        self.araba = self.create_polygon(0, 0, 0, 0, 0, 0, 0, 0, fill="#c0392b",
                                          outline="#ffffff", width=1)
        self.baslik = self.create_text(6, 6, anchor="nw", text="MESAFE: 0.0 m",
                                        fill="#aaaaaa", font=("Consolas", 8))

    def _izgara_ciz(self):
        adim = self.OLCEK * 5  # 5 metrede bir cizgi
        x = self.cx % adim
        while x < self.genislik:
            self.create_line(x, 0, x, self.yukseklik, fill="#1c1c20")
            x += adim
        y = self.cy % adim
        while y < self.yukseklik:
            self.create_line(0, y, self.genislik, y, fill="#1c1c20")
            y += adim

    def veri_ekle(self, aracHiz_kmh, direksiyon_0_200, zaman_ms):
        try:
            zaman_ms = int(float(zaman_ms))
        except (TypeError, ValueError):
            zaman_ms = None

        if self._son_zaman_ms is not None and zaman_ms is not None and zaman_ms > self._son_zaman_ms:
            dt = (zaman_ms - self._son_zaman_ms) / 1000.0
        else:
            dt = 0.15  # ilk paket / paket kaybi: telemetri periyoduna yakin varsayilan
        self._son_zaman_ms = zaman_ms if zaman_ms is not None else self._son_zaman_ms
        dt = min(dt, 0.5)  # uzun kopukluk sonrasi tek adimda mesafe patlamasin

        try:
            hiz_ms = float(aracHiz_kmh) / 3.6
        except (TypeError, ValueError):
            hiz_ms = 0.0
        try:
            direksiyon = float(direksiyon_0_200)
        except (TypeError, ValueError):
            direksiyon = 100.0

        # firmware: direksiyon 0=sag son, 200=sol son, 100=orta (bkz. diferansiyel_hesapla).
        # Pozitif aci = saga donus olacak sekilde ters cevrilir.
        saga_aci = max(-40.0, min(40.0, (100.0 - direksiyon) * 0.4))

        if hiz_ms > 0.01:
            yon_hizi = (hiz_ms / self.DINGIL_MESAFESI) * math.tan(math.radians(saga_aci))
            self.yon += yon_hizi * dt
            self.x += hiz_ms * math.sin(self.yon) * dt
            self.y -= hiz_ms * math.cos(self.yon) * dt
            self.toplam_mesafe += hiz_ms * dt
            self.iz.append((self.x, self.y))
            if len(self.iz) > 2000:
                self.iz = self.iz[-2000:]

    def kare_guncelle(self):
        pts = []
        for (px, py) in self.iz[-500:]:
            sx = self.cx + (px - self.x) * self.OLCEK
            sy = self.cy + (py - self.y) * self.OLCEK
            pts.extend((sx, sy))
        if len(pts) >= 4:
            self.coords(self.iz_cizgisi, *pts)

        uzunluk, genislik = 16, 9
        kose = [(-genislik / 2, uzunluk / 2), (genislik / 2, uzunluk / 2),
                (genislik * 0.2, -uzunluk / 2), (-genislik * 0.2, -uzunluk / 2)]
        s, c = math.sin(self.yon), math.cos(self.yon)
        donmus = []
        for (kx, ky) in kose:
            rx = kx * c - ky * s
            ry = kx * s + ky * c
            donmus.extend((self.cx + rx, self.cy + ry))
        self.coords(self.araba, *donmus)
        self.itemconfig(self.baslik, text=f"MESAFE: {self.toplam_mesafe:.1f} m")


class Arayuz(tk.Tk):
    # rota kaydi (fotograf/video) icin esikler
    HIZLANMA_ESIGI = 5.0       # km/h/s uzerinde ivme "hizlaniyor" sayilir
    SICAKLIK_ALARM_ESIGI = 60  # firmware SICAKLIK_FLASOR_ESIK ile ayni
    BAGLANTI_KOPUK_ESIK_S = 2.0  # bu sureden fazla paket gelmezse "koptu" uyarisi

    def __init__(self, port: str):
        super().__init__()
        self.title("Arac Kontrol - Telemetri Arayuzu")
        self.geometry("980x820")
        self.configure(bg="#1e1e1e")

        self.port = port
        self.kuyruk = queue.Queue()
        self.deger_etiketleri = {}
        self.paket_sayisi = 0
        self.son_paket_zamani = None
        self._baglanti_kopuk = False

        # rota kaydi (fotograf/video icin, capsiz - kapanista disa aktarilir)
        self.rota_kayit = []
        self._onceki_hiz = 0.0
        self._onceki_zaman_ms = None
        self._rota_baslangic = time.time()

        self.log_istenilen, self.log_tam = self._log_dosyasi_ac()

        self._durum_cubugu_olustur()
        self._panel_olustur()

        self.okuyucu = SeriOkuyucu(port, self.kuyruk)
        self.okuyucu.start()
        self.after(100, self._kuyruk_isle)
        self.after(500, self._baglanti_izle)

    # ---- arayuz kurulumu ----
    def _durum_cubugu_olustur(self):
        cubuk = tk.Frame(self, bg="#111111")
        cubuk.pack(fill="x", side="top")
        self.durum_lbl = tk.Label(
            cubuk, text="Baglaniyor...", fg="#dddddd", bg="#111111",
            font=("Sans", 11, "bold"), anchor="w", padx=10, pady=6
        )
        self.durum_lbl.pack(side="left")
        self.paket_lbl = tk.Label(
            cubuk, text="Paket: 0", fg="#888888", bg="#111111",
            font=("Sans", 10), anchor="e", padx=10
        )
        self.paket_lbl.pack(side="right")

        # ---- PIL (20S LiFePO4) - ayri, goze carpan gosterge ----
        self.pil_cerceve = tk.Frame(cubuk, bg="#2d2d30", padx=12, pady=2)
        self.pil_cerceve.pack(side="right", padx=16)
        tk.Label(self.pil_cerceve, text="PIL (20S LiFePO4)", fg="#888888", bg="#2d2d30",
                 font=("Sans", 8)).pack(anchor="w")
        self.pil_yuzde_lbl = tk.Label(
            self.pil_cerceve, text="--%", fg="#ffffff", bg="#2d2d30",
            font=("Consolas", 16, "bold")
        )
        self.pil_yuzde_lbl.pack(side="left")
        self.pil_volt_lbl = tk.Label(
            self.pil_cerceve, text="(-- V)", fg="#aaaaaa", bg="#2d2d30",
            font=("Consolas", 10)
        )
        self.pil_volt_lbl.pack(side="left", padx=(8, 0))

    def _pil_gostergesini_guncelle(self, veri: dict):
        try:
            yuzde = int(float(veri.get("BatCap", "0") or 0))
        except ValueError:
            yuzde = 0
        volt = veri.get("BatVolt", "--")

        if yuzde >= 50:
            renk = "#2e7d32"   # yesil
        elif yuzde >= 20:
            renk = "#f39c12"   # turuncu
        else:
            renk = "#c0392b"   # kirmizi

        self.pil_yuzde_lbl.config(text=f"%{yuzde}", fg=renk)
        self.pil_volt_lbl.config(text=f"({volt} V)")

    def _bolum_ekle(self, ust, baslik, alanlar, satir, sutun, genislik=1):
        cerceve = tk.LabelFrame(
            ust, text=baslik, fg="#66d9ef", bg="#252526",
            font=("Sans", 10, "bold"), labelanchor="n", padx=8, pady=6
        )
        cerceve.grid(row=satir, column=sutun, columnspan=genislik,
                     padx=6, pady=6, sticky="nsew")
        for i, (etiket, alan) in enumerate(alanlar):
            tk.Label(cerceve, text=etiket, fg="#cccccc", bg="#252526",
                     font=("Sans", 9), anchor="w").grid(row=i, column=0, sticky="w", padx=4, pady=2)
            deger = tk.Label(cerceve, text="--", fg="#ffffff", bg="#2d2d30",
                              font=("Consolas", 10, "bold"), width=12, anchor="e")
            deger.grid(row=i, column=1, sticky="e", padx=4, pady=2)
            self.deger_etiketleri[alan] = deger
        return cerceve

    def _panel_olustur(self):
        ana = tk.Frame(self, bg="#1e1e1e")
        ana.pack(fill="both", expand=True, padx=6, pady=6)
        for c in range(4):
            ana.columnconfigure(c, weight=1)

        self._bolum_ekle(ana, "HIZ / MOTOR", [
            ("Arac Hizi", "aracHiz"), ("Ibre Hiz", "ibreHiz"),
            ("Sol PWM", "SolPWM"), ("Sol RPM", "SolRPM"), ("Sol Akim", "mappedSol"),
            ("Sag PWM", "SagPWM"), ("Sag RPM", "SagRPM"), ("Sag Akim", "mappedSag"),
            ("Mevcut RPM", "mevcutRPM"), ("Hedef RPM", "targetRPM"),
        ], 0, 0)

        self._bolum_ekle(ana, "DIREKSIYON / PEDAL", [
            ("Direksiyon Ibre", "dAci"), ("Direksiyon Ham", "direksiyonHam"),
            ("Gaz Pedal Ham", "gazPedalHam"),
        ], 0, 1)

        self._bolum_ekle(ana, "BATARYA", [
            ("Voltaj", "BatVolt"), ("Kapasite", "BatCap"), ("Akim", "BatAkim"),
            ("Ana Akim", "mappedBat"), ("Paket Sicaklik", "bpaketi"),
            ("Bat1", "bat1"), ("Bat2", "bat2"), ("Bat3", "bat3"),
        ], 0, 2)

        self._bolum_ekle(ana, "IZOLASYON", [
            ("Voltaj", "izoleVoltaj"), ("Direnc (KOhm)", "izoleDirencKOhm"),
            ("Izole OK", "izoleOK"), ("Alarm", "izoleAlarm"),
        ], 0, 3)

        self._bolum_ekle(ana, "SICAKLIKLAR", [
            ("Kabin", "kabin"), ("Bagaj", "bagajt"),
            ("Sag Motor", "sagmotor"), ("Sol Motor", "solmotor"),
            ("Sag Surucu", "sagmotors"), ("Sol Surucu", "solmotors"),
            ("KK", "KK"), ("Asiri Sicaklik Kapatma", "asiriSicaklikKapatma"),
        ], 1, 0)

        self._bolum_ekle(ana, "DURUMLAR", [
            ("Fren", "frenKontrol"), ("Cruise Aktif", "cruiseActive"),
            ("Cruise PWM", "cruisePWM"), ("Duman", "duman"),
        ], 1, 1)

        self._bolum_ekle(ana, "KAPILAR", [
            ("Sag Kapi", "sagKapi"), ("Sol Kapi", "solKapi"),
            ("Bagaj Kapi", "bagajKapi"), ("Kaput", "kaput"),
        ], 1, 2)

        self._bolum_ekle(ana, "LIMITLER", [
            ("Volt Limit", "voltLimit"), ("Kapasite Limit", "capLimit"),
            ("Akim Limit", "akimLimit"), ("Hiz Limit", "hizLimit"),
            ("Isi Limit", "isiLimit"), ("Gaz Limit", "gazLimit"),
            ("Izolasyon Limit", "izLimit"),
        ], 1, 3)

        # ---- ROTA (yeni): araci merkezde tutan, hiz+direksiyondan tahmini konum haritasi ----
        harita_cercevesi = tk.LabelFrame(
            ana, text="ROTA (TAHMINI)", fg="#66d9ef", bg="#252526",
            font=("Sans", 10, "bold"), labelanchor="n", padx=8, pady=6
        )
        harita_cercevesi.grid(row=2, column=0, columnspan=4, padx=6, pady=6, sticky="nsew")
        self.harita = HaritaPaneli(harita_cercevesi, genislik=920, yukseklik=240)
        self.harita.pack()

    # ---- CSV kaydi (sartname 9.2.f/g/h) ----
    def _log_dosyasi_ac(self):
        os.makedirs(LOG_ISTENILEN_KLASORU, exist_ok=True)
        os.makedirs(LOG_TAM_KLASORU, exist_ok=True)
        # Okunur zaman damgasi: "2026-09-01_13-28-11" gibi - saat/dk/sn ayraclarla
        # net gorunur (Windows dosya adinda ":" gecmedigi icin "-" kullanildi).
        damga = f"{datetime.now():%Y-%m-%d_%H-%M-%S}"

        istenilen_yol = os.path.join(LOG_ISTENILEN_KLASORU, f"telemetri_{damga}.csv")
        istenilen = open(istenilen_yol, "w", encoding="utf-8")
        istenilen.write("zaman_damgasi;hiz_kmh;batarya_sicaklik;V_bat;kalan_enerji_Wh\n")
        istenilen.flush()

        tam_yol = os.path.join(LOG_TAM_KLASORU, f"telemetri_{damga}.csv")
        tam = open(tam_yol, "w", encoding="utf-8")
        tam.write(";".join(ALANLAR) + "\n")
        tam.flush()

        print(f"Log (istenilen): {istenilen_yol}")
        print(f"Log (tam)      : {tam_yol}")
        self._damga = damga
        self._istenilen_yol = istenilen_yol
        self._tam_yol = tam_yol
        return istenilen, tam

    def _log_satiri_yaz(self, veri: dict):
        try:
            # zaman_damgasi: firmware'in millis() tabanli zaman_ms alani yerine,
            # paketin ground station'a ULASTIGI ANDAKI gercek saat (HH:MM:SS) -
            # boylece satirlar "kart acilalidan beri gecen sure" degil, okunur
            # bir saat gosteriyor.
            zaman_damgasi = datetime.now().strftime("%H:%M:%S")
            hiz_kmh = veri.get("aracHiz", "0")
            batarya_sicaklik = veri.get("bpaketi", "0")
            v_bat = veri.get("BatVolt", "0")
            bat_cap = float(veri.get("BatCap", "0") or 0)
            kalan_enerji_wh = WH_PAKET_KAPASITE * (bat_cap / 100.0)
            self.log_istenilen.write(
                f"{zaman_damgasi};{hiz_kmh};{batarya_sicaklik};{v_bat};{kalan_enerji_wh:.1f}\n"
            )
            self.log_istenilen.flush()

            self.log_tam.write(";".join(veri.get(alan, "") for alan in ALANLAR) + "\n")
            self.log_tam.flush()
        except (ValueError, OSError) as e:
            print(f"Log yazma hatasi: {e}")

    # ---- rota kaydi (kapanista fotograf/video icin) ----
    def _rota_kaydi_ekle(self, veri: dict):
        if not _ROTA_DISA_AKTARIM_VAR:
            return
        try:
            hiz = float(veri.get("aracHiz", "0") or 0)
        except ValueError:
            hiz = 0.0

        try:
            zaman_ms = int(float(veri.get("zaman_ms", "0") or 0))
        except ValueError:
            zaman_ms = None
        if self._onceki_zaman_ms is not None and zaman_ms is not None and zaman_ms > self._onceki_zaman_ms:
            dt = (zaman_ms - self._onceki_zaman_ms) / 1000.0
        else:
            dt = 0.1
        self._onceki_zaman_ms = zaman_ms if zaman_ms is not None else self._onceki_zaman_ms

        hizlanma = dt > 0 and ((hiz - self._onceki_hiz) / dt) > self.HIZLANMA_ESIGI
        self._onceki_hiz = hiz

        fren = veri.get("frenKontrol") == "1"

        sicaklik_alarm = veri.get("asiriSicaklikKapatma") == "1" or veri.get("izoleAlarm") == "1"
        if not sicaklik_alarm:
            for alan in ("kabin", "bagajt", "sagmotor", "solmotor", "sagmotors", "solmotors",
                         "bat1", "bat2", "bat3"):
                try:
                    if float(veri.get(alan, "0") or 0) >= self.SICAKLIK_ALARM_ESIGI:
                        sicaklik_alarm = True
                        break
                except ValueError:
                    pass

        gecen_s = time.time() - self._rota_baslangic
        self.rota_kayit.append((self.harita.x, self.harita.y, gecen_s, fren, hizlanma,
                                 sicaklik_alarm, hiz))

    # ---- canli guncelleme ----
    def _kuyruk_isle(self):
        try:
            while True:
                tur, veri = self.kuyruk.get_nowait()
                if tur == "durum":
                    self.durum_lbl.config(text=veri, fg="#4ec9b0")
                elif tur == "hata":
                    self.durum_lbl.config(text=veri, fg="#f14c4c")
                elif tur == "veri":
                    self.son_paket_zamani = time.time()
                    if self._baglanti_kopuk:
                        self._baglanti_kopuk = False
                        self.durum_lbl.config(text=f"Baglandi: {self.port}", fg="#4ec9b0")
                    self._degerleri_guncelle(veri)
                    self._pil_gostergesini_guncelle(veri)
                    self._log_satiri_yaz(veri)
                    self.harita.veri_ekle(veri.get("aracHiz", "0"), veri.get("direksiyon", "100"),
                                           veri.get("zaman_ms", "0"))
                    self.harita.kare_guncelle()
                    self._rota_kaydi_ekle(veri)
                    self.paket_sayisi += 1
                    self.paket_lbl.config(text=f"Paket: {self.paket_sayisi}")
        except queue.Empty:
            pass
        self.after(100, self._kuyruk_isle)

    def _baglanti_izle(self):
        if self.son_paket_zamani is not None:
            gecen = time.time() - self.son_paket_zamani
            if gecen >= self.BAGLANTI_KOPUK_ESIK_S:
                self._baglanti_kopuk = True
                self.durum_lbl.config(
                    text=f"BAGLANTI KOPTU! Son paket {gecen:.0f} sn once",
                    fg="#f14c4c",
                )
        self.after(500, self._baglanti_izle)

    def _degerleri_guncelle(self, veri: dict):
        for alan, etiket in self.deger_etiketleri.items():
            deger = veri.get(alan, "--")
            if alan in BOOL_ALANLAR:
                acik = deger == "1"
                etiket.config(
                    text="EVET" if acik else "hayir",
                    bg="#c0392b" if (acik and alan in ("izoleAlarm", "asiriSicaklikKapatma", "frenKontrol")) else
                       ("#2e7d32" if acik else "#2d2d30"),
                )
            else:
                etiket.config(text=deger, bg="#2d2d30")

    # ---- kapanista: rota fotografi + hizlandirilmis rota videosu ----
    def _rota_disa_aktar(self):
        if not _ROTA_DISA_AKTARIM_VAR:
            return
        if len(self.rota_kayit) < 2:
            print("Rota kaydi yetersiz, foto/video olusturulmadi.")
            return

        try:
            os.makedirs(LOG_ROTA_KLASORU, exist_ok=True)
            xs = [p[0] for p in self.rota_kayit]
            ys = [p[1] for p in self.rota_kayit]
            min_x, max_x = min(xs), max(xs)
            min_y, max_y = min(ys), max(ys)
            genislik_m = max(max_x - min_x, 5.0)
            yukseklik_m = max(max_y - min_y, 5.0)

            kenar_px = 900
            pay_px = 70
            olcek = (kenar_px - 2 * pay_px) / max(genislik_m, yukseklik_m)
            resim_genislik = max(int(genislik_m * olcek + 2 * pay_px), 400)
            resim_yukseklik = max(int(yukseklik_m * olcek + 2 * pay_px), 400)

            def eksene(x, y):
                return (pay_px + (x - min_x) * olcek, pay_px + (y - min_y) * olcek)

            def segment_rengi(fren, hizlanma):
                if fren:
                    return "#c0392b"
                if hizlanma:
                    return "#f39c12"
                return "#66d9ef"

            n = len(self.rota_kayit)
            fps = 30
            toplam_sure_s = self.rota_kayit[-1][2]
            hedef_video_s = min(max(toplam_sure_s / 20.0, 4.0), 25.0)
            toplam_kare = max(int(fps * hedef_video_s), 10)

            video_yol = os.path.join(LOG_ROTA_KLASORU, f"rota_video_{self._damga}.mp4")
            yazici = cv2.VideoWriter(video_yol, cv2.VideoWriter_fourcc(*"mp4v"), fps,
                                      (resim_genislik, resim_yukseklik))

            taban = Image.new("RGB", (resim_genislik, resim_yukseklik), "#1e1e1e")
            taban_cizim = ImageDraw.Draw(taban)
            onceki_index = 0
            video_calisiyor = yazici.isOpened()

            for kare_no in range(toplam_kare):
                hedef_index = min(n - 1, max(1, round((kare_no + 1) / toplam_kare * (n - 1))))
                for i in range(onceki_index + 1, hedef_index + 1):
                    x0, y0 = self.rota_kayit[i - 1][:2]
                    x1, y1, _, fren1, hiz1, _, _ = self.rota_kayit[i]
                    taban_cizim.line([eksene(x0, y0), eksene(x1, y1)],
                                      fill=segment_rengi(fren1, hiz1), width=3)
                onceki_index = hedef_index

                if video_calisiyor:
                    kare_img = taban.copy()
                    kare_cizim = ImageDraw.Draw(kare_img)
                    cx, cy = eksene(*self.rota_kayit[min(hedef_index, n - 1)][:2])
                    r = 7
                    kare_cizim.ellipse([cx - r, cy - r, cx + r, cy + r], fill="#e10600",
                                        outline="#ffffff")
                    gecen = self.rota_kayit[min(hedef_index, n - 1)][2]
                    kare_cizim.text((10, 10), f"{gecen:5.1f} s", fill="#ffffff")
                    yazici.write(cv2.cvtColor(np.array(kare_img), cv2.COLOR_RGB2BGR))

            if video_calisiyor:
                yazici.release()
                print(f"Rota videosu: {video_yol}")
            else:
                print("Video yazici acilamadi, video atlandi (foto yine olusturulacak).")

            # ---- tam rota fotografi: biriken taban + alarm/baslangic/bitis + lejant ----
            foto = taban.copy()
            foto_cizim = ImageDraw.Draw(foto)
            for (x, y, _, _, _, alarm, _) in self.rota_kayit:
                if alarm:
                    px, py = eksene(x, y)
                    r = 4
                    foto_cizim.ellipse([px - r, py - r, px + r, py + r],
                                        fill="#ff0033", outline="#ffffff")

            px0, py0 = eksene(*self.rota_kayit[0][:2])
            foto_cizim.ellipse([px0 - 6, py0 - 6, px0 + 6, py0 + 6], fill="#2ecc71", outline="#ffffff")
            pxs, pys = eksene(*self.rota_kayit[-1][:2])
            foto_cizim.ellipse([pxs - 7, pys - 7, pxs + 7, pys + 7], fill="#e10600", outline="#ffffff")

            lejant = [("#66d9ef", "Normal"), ("#c0392b", "Fren"),
                      ("#f39c12", "Hizlanma"), ("#ff0033", "Sicaklik/Izole Alarm"),
                      ("#2ecc71", "Baslangic"), ("#e10600", "Bitis")]
            ly = 8
            for renk, etiket in lejant:
                foto_cizim.rectangle([8, ly, 22, ly + 12], fill=renk)
                foto_cizim.text((28, ly), etiket, fill="#ffffff")
                ly += 16

            max_hiz = max(p[6] for p in self.rota_kayit)
            baslik = (f"Mesafe: {self.harita.toplam_mesafe:.1f} m | "
                      f"Max hiz: {max_hiz:.1f} km/h | Sure: {toplam_sure_s:.0f} s")
            foto_cizim.text((8, resim_yukseklik - 16), baslik, fill="#ffffff")

            foto_yol = os.path.join(LOG_ROTA_KLASORU, f"rota_{self._damga}.png")
            foto.save(foto_yol)
            print(f"Rota fotografi: {foto_yol}")
        except Exception as e:
            print(f"Rota disa aktarma hatasi: {e}")

    # ---- Excel (.xlsx) disa aktarma ----
    # Canli akista her paket icin xlsx yeniden yazmak (openpyxl tum dosyayi
    # bellekte tutup save()'de yeniden yazar) 200ms periyotta performans
    # sorunu yaratirdi. Bunun yerine CSV'ler (guvenilir, canli kaynak)
    # kapanista tek seferde xlsx'e donusturulur - istenilen ve tam, ayni
    # workbook icinde iki ayri sayfa olarak.
    def _excel_disa_aktar(self):
        try:
            import openpyxl
        except ImportError:
            print("openpyxl yuklu degil, Excel disa aktarimi atlandi (pip install openpyxl)")
            return
        try:
            os.makedirs(LOG_EXCEL_KLASORU, exist_ok=True)
            wb = openpyxl.Workbook()
            wb.remove(wb.active)
            for ad, yol in (("Istenilen", self._istenilen_yol), ("Tam", self._tam_yol)):
                sayfa = wb.create_sheet(ad)
                with open(yol, "r", encoding="utf-8") as f:
                    for satir in f:
                        sayfa.append(satir.rstrip("\n").split(";"))
            excel_yol = os.path.join(LOG_EXCEL_KLASORU, f"telemetri_{self._damga}.xlsx")
            wb.save(excel_yol)
            print(f"Log (excel)    : {excel_yol}")
        except OSError as e:
            print(f"Excel disa aktarma hatasi: {e}")

    def kapat(self):
        self.okuyucu.durdur.set()
        self.log_istenilen.close()
        self.log_tam.close()
        # Excel disa aktarimi sirasinda (2. Ctrl+C gibi) bir hata/kesme olsa
        # bile rota fotografi/videosu yine de olusturulsun diye ayri try'lar.
        try:
            self._excel_disa_aktar()
        except BaseException as e:
            print(f"Excel disa aktarma sirasinda hata/kesme: {e}")
        try:
            self._rota_disa_aktar()
        except BaseException as e:
            print(f"Rota disa aktarma sirasinda hata/kesme: {e}")
        self.destroy()


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else portu_bul()
    if not port:
        print("Seri port bulunamadi. Teensy USB ile bagli mi?")
        print("Elle belirtmek icin: python3 arayuz.py /dev/ttyACM0")
        sys.exit(1)

    uygulama = Arayuz(port)
    uygulama.protocol("WM_DELETE_WINDOW", uygulama.kapat)
    try:
        uygulama.mainloop()
    except KeyboardInterrupt:
        # Terminalden Ctrl+C ile kapatilirsa da rota kaydi (foto/video) alinsin -
        # WM_DELETE_WINDOW (pencere X'i) sadece fare ile kapatinca tetikleniyordu.
        uygulama.kapat()


if __name__ == "__main__":
    main()

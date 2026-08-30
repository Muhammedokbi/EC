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
import queue
import threading
from datetime import datetime
import tkinter as tk
from tkinter import ttk

import serial
import serial.tools.list_ports

BAUD = 115200

# ---- CSV kaydi (iki ayri dosya) ----
# Her calistirmada essiz isimli iki dosya acilir, gelen HER telemetri
# paketi ikisine de birer satir olarak eklenir:
#   log_istenilen/ -> sartnamenin (madde 9.2.f) istedigi 5 alan
#   log_tam/       -> telemetride bulunan TUM alanlar (~54 alan)
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_ISTENILEN_KLASORU = os.path.join(BASE_DIR, "log_istenilen")
LOG_TAM_KLASORU = os.path.join(BASE_DIR, "log_tam")
WH_PAKET_KAPASITE = 0  # TODO: batarya paketinin toplam kapasitesi (Wh) - ogrenince buraya gir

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


class Arayuz(tk.Tk):
    def __init__(self, port: str):
        super().__init__()
        self.title("Arac Kontrol - Telemetri Arayuzu")
        self.geometry("980x640")
        self.configure(bg="#1e1e1e")

        self.kuyruk = queue.Queue()
        self.deger_etiketleri = {}
        self.paket_sayisi = 0

        self.log_istenilen, self.log_tam = self._log_dosyasi_ac()

        self._durum_cubugu_olustur()
        self._panel_olustur()

        self.okuyucu = SeriOkuyucu(port, self.kuyruk)
        self.okuyucu.start()
        self.after(100, self._kuyruk_isle)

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

    # ---- CSV kaydi (sartname 9.2.f/g/h) ----
    def _log_dosyasi_ac(self):
        os.makedirs(LOG_ISTENILEN_KLASORU, exist_ok=True)
        os.makedirs(LOG_TAM_KLASORU, exist_ok=True)
        damga = f"{datetime.now():%Y%m%d_%H%M%S}"

        istenilen_yol = os.path.join(LOG_ISTENILEN_KLASORU, f"telemetri_{damga}.csv")
        istenilen = open(istenilen_yol, "w", encoding="utf-8")
        istenilen.write("zaman_ms;hiz_kmh;T_bat_C;V_bat;kalan_enerji_Wh\n")
        istenilen.flush()

        tam_yol = os.path.join(LOG_TAM_KLASORU, f"telemetri_{damga}.csv")
        tam = open(tam_yol, "w", encoding="utf-8")
        tam.write(";".join(ALANLAR) + "\n")
        tam.flush()

        print(f"Log (istenilen): {istenilen_yol}")
        print(f"Log (tam)      : {tam_yol}")
        return istenilen, tam

    def _log_satiri_yaz(self, veri: dict):
        try:
            zaman_ms = veri.get("zaman_ms", "0")
            hiz_kmh = veri.get("aracHiz", "0")
            t_bat_c = veri.get("bpaketi", "0")
            v_bat = veri.get("BatVolt", "0")
            bat_cap = float(veri.get("BatCap", "0") or 0)
            kalan_enerji_wh = WH_PAKET_KAPASITE * (bat_cap / 100.0)
            self.log_istenilen.write(
                f"{zaman_ms};{hiz_kmh};{t_bat_c};{v_bat};{kalan_enerji_wh:.1f}\n"
            )
            self.log_istenilen.flush()

            self.log_tam.write(";".join(veri.get(alan, "") for alan in ALANLAR) + "\n")
            self.log_tam.flush()
        except (ValueError, OSError) as e:
            print(f"Log yazma hatasi: {e}")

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
                    self._degerleri_guncelle(veri)
                    self._pil_gostergesini_guncelle(veri)
                    self._log_satiri_yaz(veri)
                    self.paket_sayisi += 1
                    self.paket_lbl.config(text=f"Paket: {self.paket_sayisi}")
        except queue.Empty:
            pass
        self.after(100, self._kuyruk_isle)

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

    def kapat(self):
        self.okuyucu.durdur.set()
        self.log_istenilen.close()
        self.log_tam.close()
        self.destroy()


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else portu_bul()
    if not port:
        print("Seri port bulunamadi. Teensy USB ile bagli mi?")
        print("Elle belirtmek icin: python3 arayuz.py /dev/ttyACM0")
        sys.exit(1)

    uygulama = Arayuz(port)
    uygulama.protocol("WM_DELETE_WINDOW", uygulama.kapat)
    uygulama.mainloop()


if __name__ == "__main__":
    main()

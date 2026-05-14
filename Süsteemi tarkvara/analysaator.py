import gnuradio.gr as gr
import numpy as np
from scipy.signal import welch
import json
import threading
import math
import serial
import pynmea2
import zmq
import time
import os

# Käesolevas lähtekoodis on kasutatud Claude Sonnet 4.6 keelemudelit funktsionaalsuse loomiseks, vigade parandamiseks ja koodi vormistamiseks.
# Vastavalt on märgistatud keelemudeliga loodud kood järgmiselt:
# CI - Keelemudeli poolt algselt loodud, kuid autori poolt rohkelt muudetud
# CT - Täielikult keelemudeli abil loodud, minimaalsete muudatustega

# Klass GNSS andmete lugemiseks sidemoodulilt
class GNSS_lugeja:
    # Meetod muutujate algväärtustamiseks ja protsessi alustamiseks - CI
    def __init__(self, port='/dev/ttyUSB1', baud=115200):
        # Laiuse, pikkuse, suuna, eelnenud pikkuse ja eelnenud laiuse muutujate initsialiseerimine
        self.laius = None 
        self.pikkus = None
        self.suund = None
        self.eelmine_laius = None
        self.eelmine_pikkus = None

        # Elutsükli muutuja initsialiseerimine
        self.elus = True

        # Lõime initsialiseerimine - CT
        self.lock = threading.Lock()
        self.loim = threading.Thread(target=self.lugeja, args=(port, baud))
        self.loim.daemon = True
        self.loim.start()

    # Meetod suuna arvutamiseks - CT
    def arvuta_suund(self, l1, p1, l2, p2):
        # Pikkuste vahe
        dpikkus = math.radians(p2-p1)
        # Laiused radiaanidesse
        l1r = math.radians(l1)
        l2r = math.radians(l2)
        # 
        x = math.sin(dpikkus) * math.cos(l2r)
        y = (math.cos(l1r) * math.sin(l2r) -
             math.sin(l1r) * math.cos(l2r) * math.cos(dpikkus))
        return (math.degrees(math.atan2(x, y)) + 360) % 360
    
    # Meetod andmete lugemise töötsükli jaoks
    def lugeja(self, port, baud):
        ser = None
        try:
            # Pordi jada ettevalmistamine - CI
            ser = serial.Serial(port, baud, timeout=2)
            print("[GNSS] Lugeja, port: " + port)
            
            # GPS mooduli sisselülitamine AT käsuga
            ser.write(b'AT+CGPS=1,1\r\n')
            time.sleep(2)
            print("[GNSS] GPS lubatud")

            # Lugeja töötsükkel
            while self.elus:
                try:
                    # Jada rea lugemine
                    line = ser.readline().decode('ascii', errors='replace').strip()
                    if not line.startswith('$'):
                        continue
                    
                    # Rea parsimine pynmea2 abil
                    rida = pynmea2.parse(line)
                    
                    # Kontroll kas sõnumil on mittetühi laiuskraadi väli
                    if hasattr(rida, 'latitude') and rida.latitude:
                        # pynmea2 sõnumist laiuse ja pikkuse väärtustamine
                        uus_laius = float(rida.latitude)
                        uus_pikkus = float(rida.longitude)

                        # Lõime lukustamine vältimaks get() kasutamist väärtuste muutmise ajal - CT
                        with self.lock:
                            # Kui on olemas eelmine laius (ehk ka pikkus) toimub kauguse arvutamine - CT
                            if self.eelmine_laius is not None:
                                # Koordinaatide teisendamine
                                dlaius = (uus_laius - self.eelmine_laius) * 111000
                                dpikkus = (uus_pikkus - self.eelmine_pikkus) * 111000 * math.cos(math.radians(uus_laius))
                                # Pythagorase teoreemi järgi liigutud kauguse saamine
                                kaugus = math.sqrt(dlaius**2 + dpikkus**2)
                                # Kui liigutud kaugus on rohkem kui 0.5 meetrit toimub suuna arvutamine
                                if kaugus > 0.5:
                                    self.suund = self.arvuta_suund(self.eelmine_laius, self.eelmine_pikkus, uus_laius, uus_pikkus)
                                    self.eelmine_laius = uus_laius
                                    self.eelmine_pikkus = uus_pikkus
                            # Kui eelmine laius pole määratud, ehk tegemist on lugemise algusega
                            else:
                                self.eelmine_laius = uus_laius
                                self.eelmine_pikkus = uus_pikkus
                            # Laiuse ja pikkuse väärtustamine
                            self.laius = uus_laius
                            self.pikkus = uus_pikkus
                except Exception:
                    pass
        except Exception as e:
            print("[GNSS] error: " + str(e))
        # GNSS lugemise lõpetamine - CT
        finally:
            if ser is not None:
                try:
                    ser.write(b'AT+CGPS=0\r\n')
                    time.sleep(1)
                except Exception:
                    pass
                ser.close()
                print("[GNSS] GPS peatatud, port suletud")

    # Klassi väärtuste getter - CT
    def get(self):
        # Lõime lukustamine vältimaks väärtuste muutmist getteri täitmise ajal
        with self.lock:
            return self.laius, self.pikkus, self.suund

    # Funktsioon töötsükli peatamiseks - CT
    def stop(self):
        self.elus = False
        self.loim.join(timeout=2.0)

# Klass GNU Radio ahela sisendi töötlemiseks, saatjate tuvastamiseks, 
# tunnuste eraldamiseks ja sõnumite saatmiseks kaardistajale
class Analysaator(gr.sync_block):
    # Meetod sisendi põhjal muutujate algväärtustamiseks, GNSS lugemise alustamiseks, PyZMQ ühenduse loomiseks ja logifaili avamiseks.
    def __init__(self,
                 vektor_suurus=1024, # Sisendvektori suurus
                 disk_sagedus=20000000, # Diskreetimissagedus
                 kesk_sagedus=2441000000, # Sagedusvahemiku keskväärtus, tarkvararaadio vaatab +- 10 Mhz sellest sagedusest
                 antennide_vahe=0.0625, # Antennide vahe väärtus saabumise nurga arvutamiseks (käesolevas töös 6,25 cm)
                 gain_db=65.0): # Tarkvaralise võimenduse muutuja, kasutatakse RSSI korrektseks arvutamiseks
        # GNU Radio ahela mooduli deklareerimine
        gr.sync_block.__init__(
            self,
            name="Analüsaator",
            in_sig=[
                (np.complex64, vektor_suurus),
                (np.complex64, vektor_suurus),
            ],
            out_sig=[]
        )
        self.faas_kalibratsioon = -2.18 # Kalibreerimise tulemusena arvutatud faasierinevus kahe antenni vahel
        self.fft_suurus = vektor_suurus
        self.disk_sagedus = disk_sagedus
        self.antennide_vahe = antennide_vahe
        self.gain_db        = gain_db
        self.lainepikkus    = 3e8 / float(kesk_sagedus) # Lainepikkuse arvutamine keskmise sageduse põhjal - CT
        self.viimane = None # Viimase tuvastatud kaadri muutuja

        # GNSS isendi loomine
        try:
            self.gnss = GNSS_lugeja(port='/dev/ttyUSB1', baud=115200) # port on riistvarapõhine, tuleb välja selgitada millisel pordil sidemoodul GNSS andmeid edastab.
            print("GNSS alustatud")
        except Exception as e:
            self.gnss = None
            print("GNSS error: " + str(e))

        # PyZMQ ühenduse loomine - CT
        self._zmq_ctx  = zmq.Context()
        self._zmq_sock = self._zmq_ctx.socket(zmq.PUSH) # Sõnumite saatmise režiim PUSH
        self._zmq_sock.setsockopt(zmq.LINGER, 0) # Kui ühendus katkeb, ei oodata sõnumite saatmise järele 
        self._zmq_sock.setsockopt(zmq.SNDHWM, 10) # Kuni 10 sõnumit saavad korraga olla saatmise järjekorras.
        self._zmq_sock.connect("tcp://SINU_TAILSCALE_IP:5558") # Ühendus kaardistaja Tailscale ip aadressiga

        # Logifaili loomine ja avamine - CT
        log_nimi = os.path.join(os.path.dirname(os.path.abspath(__file__)), f"sdr_log_{time.strftime('%Y%m%d_%H%M%S')}.jsonl")
        self._log = open(log_nimi, 'a', buffering=1)
        print(f"BLK - logi fail: {log_nimi}")

    # Kaadri tunnused - CI
    def kaadri_tunnused(self, rx1, rx2):
        # Konstant välitmaks väikeste arvudega arvutamisest tulenevaid arvutusvigu
        eps = np.finfo(float).eps
        # Welchi meetodi abil sageduste ja võimsuste spektraaltiheduse leidmine - CT
        sagedused, psd = welch(rx1, self.disk_sagedus, nperseg=self.fft_suurus//2) # nperseg väärtus on segmendi pikkus Welchi meetodi arvutamisel
        # Tulemuste nihutamine eesmärgiga nihutada nullsagedus spektri keskele peale welchi meetodi kasutamist, mis järjestab tulemused alates nullsagedusest - CT
        psd = np.fft.fftshift(psd)
        sagedused = np.fft.fftshift(sagedused)
        # Mürapõhja arvutamine psd 10% kõige madalamate väärtuste mediaanina - CI
        myra_voim = float(np.median(np.sort(psd)[:len(psd) // 10]) + eps)
        # Maksimaalse psd väärtuse leidmine - CT
        max_voim = float(np.max(psd))
        # SNR leidmine detsibellides - CT
        snr = float(10 * np.log10(max_voim / myra_voim))
        # Madala SNR väärtuse korral jäetakse kaader vahele
        if snr < 10:
            return None
        # Võimsusest eemaldatakse müra ning summeeritakse muutujaks - CT
        psd_signal = np.maximum(psd - myra_voim, 0)
        psd_sum = np.sum(psd_signal) + eps
        # Kumulatiivne võimsuste osakaal sageduste järgi - CT
        k = np.cumsum(psd_signal) / psd_sum

        # Hõivatud ribalaiuse (Occupied Bandwith) arvutamine - CT
        hrl = float(abs(sagedused[np.searchsorted(k, 0.995)] - sagedused[np.searchsorted(k, 0.005)]))

        # Spektraalse lameduse arvutamine - CI
        geo_kesk  = float(np.exp(np.mean(np.log(psd + eps))))
        arit_kesk = float(np.mean(psd) + eps)
        lamedus   = geo_kesk / arit_kesk

        # Tunnuste põhjal liigitus, vastavad väärtused on kujunenud testimise korras.
        if hrl > 5_000_000:
            liigitus = "lairiba"
        elif hrl > 800_000:
            liigitus = "peenriba"
        else: return None

        # Mõlema kanali Fourier kiirteisendus (FFT), tulemuse nihutamine - CT
        aken = np.hamming(len(rx1))
        X1 = np.fft.fftshift(np.fft.fft(rx1 * aken))
        X2 = np.fft.fftshift(np.fft.fft(rx2 * aken))
        
        # Sageduspiirkonna ristspekter, millest saab eraldada kanalite faasierinevuse - CT
        rist  = X1 * np.conj(X2)
        # Amplituudide korrutis, mida kasutatakse tipu leidmisel - CT
        voims = np.abs(X1) * np.abs(X2)
        tipp = int(np.argmax(voims))

        nurk = None

        # Tipule puhvri lisamine - CT
        aken_algus = max(0, tipp - 2)
        aken_lopp  = min(len(voims), tipp + 3)

        # Tipule vastavate ristspektri väärtuste eraldamine - CT
        tipp_rist   = rist[aken_algus:aken_lopp]

        # Faasierinevuse arvutamine - CT
        faas = float(np.angle(np.sum(tipp_rist)))
        # Faasierinevusest kalibreerimise tulemuse lahutamine
        faas = faas - self.faas_kalibratsioon
        # Saabumise nurga arvutamine - CT
        arg  = np.clip(
            (faas * self.lainepikkus) / (2.0 * np.pi * self.antennide_vahe),
            -1.0, 1.0
        )
        nurk = float(np.degrees(np.arcsin(arg)))

        # Mõlema kanali RSSI väärtuste arvutamine - CT
        rssi_rx1 = float(10 * np.log10(
            np.mean(np.abs(rx1) ** 2) + eps) - self.gain_db)
        rssi_rx2 = float(10 * np.log10(
            np.mean(np.abs(rx2) ** 2) + eps) - self.gain_db)

        # Ümardatud tulemuste tagastamine
        return {
            "snr": round(snr, 2),
            "hrl": round(hrl, 0),
            "lamedus": round(lamedus,2),
            "liigitus": liigitus,
            "nurk": round(nurk,1) if nurk is not None else None,
            "rx1_rssi": round(rssi_rx1, 1),
            "rx2_rssi": round(rssi_rx2, 1)
        }

    # Meetod tulemuste saatmiseks
    def saada(self, tunnused):
        gnss_andmed = None

        if self.gnss is not None:
            laius, pikkus, suund = self.gnss.get()
            if laius is not None and pikkus is not None:
                print("GNSS OK")
                gnss_andmed = {
                    "laius":     round(laius, 7),
                    "pikkus":     round(pikkus, 7),
                    "suund": round(suund, 1) if suund is not None else None,
                }
        try:
            sonum = json.dumps({
                "tunnused": tunnused,
                "gnss":      gnss_andmed,
                "aeg":       time.time()
            })
            self._log.write(sonum + '\n') # Sõnumi kirjutamine logidesse
            self._zmq_sock.send_string(sonum, zmq.NOBLOCK) # Sõnumi saatmine PyZMQ abil - CT
        except Exception as e:
            print("ZMQ error: " + str(e))

    # Meetod peamise töövoo jaoks. Väljund on toodud parameetrina, sest ilma selleta tekib GNU Radio jooksutamisel viga.
    def work(self, sisend, valjund):
        rx1 = sisend[0][0] # Esimese kanali sisend ühe kaadrina
        rx2 = sisend[1][0] # Teise kanali sisend ühe kaadrina

        # Tunnuste eraldamine kaadrist
        tunnused = self.kaadri_tunnused(rx1, rx2)

        # Väärtuste kontrollimine
        if tunnused is None:
            return 1
        if tunnused["nurk"] is None:
            return 1
        if tunnused["liigitus"] == "lairiba": # Testimise korras eraldati lairiba liigitustega kaadrid
            return 1
        # Kuna üks signaali esinemine võib olla mitme kaadri pikkune, kontrollitakse sarnasust viimasele kaadrile. Testimise kõigus vähendas see samast signaalist tulenenud dubleeritud sõnumite arvu.
        viimane = self.viimane
        if viimane is not None:
            snr_muutus  = abs(tunnused["snr"]-viimane["snr"]) # SNR muutuse vahe absoluutväärtus
            nurk_muutus = abs((tunnused["nurk"] or 0)-(viimane["nurk"] or 0)) # Nurga muutuse vahe absoluutväärtus
            rssi_muutus = abs(tunnused["rx1_rssi"]-viimane["rx1_rssi"]) # RSSI vastuvõtjakanalil 1 muutuse vahe absoluutväärtus
            if snr_muutus < 5.0 and nurk_muutus < 5.0 and rssi_muutus < 5.0: # Väärtused 5 on testimise käigus kasutatud vaikeväärtused
                return 1
        self.viimane = tunnused
        #Tulemuse saatmine
        self.saada(tunnused) 
        return 1

    # Meetod mis kutsutakse välja programmi sulgemisel. See lõpetab GNSS lugeja isendi, sulgeb logifaili ja PyZMQ ühenduse.
    def stop(self):
        if self.gnss is not None:
            self.gnss.stop()
        self._log.close()
        self._zmq_sock.setsockopt(zmq.LINGER, 0) # CT
        self._zmq_sock.close() # CT
        self._zmq_ctx.term() # CT
        return True

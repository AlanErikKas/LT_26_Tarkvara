import asyncio
asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy()) # CT
from collections import deque
import csv
import functools
import http.server
import json
import math
import os
import threading
import numpy as np
import zmq
import websockets
from pathlib import Path
import random

# Käesolevas lähtekoodis on kasutatud Claude Sonnet 4.6 keelemudelit funktsionaalsuse loomiseks, vigade parandamiseks ja koodi vormistamiseks.
# Vastavalt on märgistatud keelemudeliga loodud kood järgmiselt:
# CI - Keelemudeli poolt algselt loodud, kuid autori poolt rohkelt muudetud
# CT - Täielikult keelemudeli abil loodud, minimaalsete muudatustega

DISTANTS_TRAJEKTOORIST = 80 # Muutuja mis määrab ristumiste leidmisel minimaalse distantsi süsteemi asukoha väärtustest
SAATJA_OLEK_PIKKUS = 50 # Saatja klassis salvestatud Saatja_olek järjekorra pikkus
SALVESTISED_KAUST = Path("./salvestised") # Kaust kuhu luuakse salvestuste failid
WS_PORT = 8765 # Websockets port - CT
MIN_OLEKUID = 3 # Minimaalne Saatja_olekute arv enne positsioneerimist
PARALLEELSELT = True # Paralleeli meetodi muutuja, True korral arvutatakse nurk paralleelimeetodi järgi, False korral diagonaalimeetodi järgi
RANSAC_ITERATSIOONID = 100 # RANSAC algoritmi iteratsioonide arv, hetkel vaikeväärtus 100
RANSAC_LAHEDUS_M = 20 # Toetava ristumise maksimaalne kaugus kandidaadi asukohast
HRL_BIN = 1 # Muutuja Hõivatud ribalaiuse grupeerimiseks. 1 = ei grupeerita, 200 = grupeeritakse 200 kHz kaupa 

# Websocketsi seadistamine - CT
_ws_clients: set = set()
_ws_loop: asyncio.AbstractEventLoop | None = None

# Klass süsteemi asukoha salvestamiseks
class Asukoht:
    def __init__(self):
        self.pikkus = None
        self.laius = None
        self.suund = None

# Klass tuvastatud signaali tunnuste salvestamiseks
class Saatja_olek:
    def __init__(self, laius, pikkus, asukoht_suund, nurk, suund1, suund2, snr, rx1_rssi, rx2_rssi, aeg):
        self.laius = laius
        self.pikkus = pikkus
        self.asukoht_suund = asukoht_suund
        self.nurk = nurk
        self.suund1 = suund1
        self.suund2 = suund2
        self.snr = snr
        self.rx1_rssi = rx1_rssi
        self.rx2_rssi = rx2_rssi
        self.aeg = aeg

# HRL põhjal eraldatud saatja klass antud HRL väärtusega seotud Saatja_olek isendite hoidmiseks ja nende CSV faili salvestamiseks.
class Saatja:
    def __init__(self, hrl, liigitus):
        self.hrl = hrl
        self.liigitus = liigitus
        self.olekud = deque(maxlen=SAATJA_OLEK_PIKKUS) # Olekute järjekord pikkusega vastavalt muutujale SAATJA_OLEK_PIKKUS
        self.positsioneeritud = None # Positsioneerimise tulemuste hoidmise muutuja
        self.csv_asukoht = None # CSV faili asukoha väärtustamine
        self.init_csv() # CSV faili abimeetodi kutsumine

    # Abimeetod CSV faili loomiseks ja avamiseks - CT
    def init_csv(self):
        self.csv_asukoht = SALVESTISED_KAUST / f"saatja_{str(int(float(self.hrl)))}.csv"
        if not self.csv_asukoht.exists():
            with open(self.csv_asukoht, 'w', newline='') as f:
                csv.writer(f).writerow([
                    'aeg', 'hrl', 'laius', 'pikkus', 'asukoht_suund', 'nurk',
                    'suund1', 'suund2', 'snr', 'rx1_rssi', 'rx2_rssi'
                ])
    # Abimeetod oleku salvestamiseks CSV faili - CT
    def csv_olek(self, olek: Saatja_olek):
        with open(self.csv_asukoht, 'a', newline='') as f:
            csv.writer(f).writerow([
                olek.aeg, self.hrl, olek.laius, olek.pikkus, olek.asukoht_suund, olek.nurk,
                olek.suund1, olek.suund2, olek.snr, olek.rx1_rssi, olek.rx2_rssi
            ])
    # Abimeetod Saatja_olek isendi lisamiseks järjekorda, CSV faili ja positsioneerimise väljakutsumiseks - CT
    def lisa_olek(self, olek: Saatja_olek):
        self.olekud.append(olek)
        self.csv_olek(olek)
        self.positsioneeritud = positsioneeri(list(self.olekud))

# Funktsioon ristumise leidmiseks kahe oleku vahel, kus GNSS andmed teisendatakse kohalikku koordinaatsüsteemi - CT
def leia_ristumine(a1, a2) -> tuple | None:
    # nullpunkti arvutamine olekute laius ja pikkuskraadide keskmisena
    laius0 = (a1[0] + a2[0]) / 2
    pikkus0 = (a1[1] + a2[1]) / 2

    # Abimeetod kraadide teisendamiseks kauguseks nullpunktist (meetrites)
    def to_xy(laius, pikkus):
        x = (pikkus - pikkus0) * math.cos(math.radians(laius0)) * 111319.9
        y = (laius - laius0) * 111319.9
        return x, y
    # Mõlema oleku teisendamine kaugusteks nullpunktist
    x1, y1 = to_xy(a1[0], a1[1])
    x2, y2 = to_xy(a2[0], a2[1])

    # Suundade teisendamine radiaanidesse ja siinus ning koosinusväärtuste arvutamine
    t1, t2 = math.radians(a1[2]), math.radians(a2[2])
    ct1, st1 = math.cos(t1), math.sin(t1)
    ct2, st2 = math.cos(t2), math.sin(t2)

    # Lineaarvõrrandisüsteemi koostamine
    A = np.array([[ct1, -st1], [ct2, -st2]])
    b = np.array([ct1 * x1 - st1 * y1, ct2 * x2 - st2 * y2])

    # Koostatud lineaarvõrrandisüsteemi lahendamine
    try:
        x_est, y_est = np.linalg.solve(A,b)
        # Kuna lineaarvõrrandisüsteem ei arvesta saatja asukohta, kontrollitakse ristumise asukohta seoses olekute suundadega
        t_1 = (x_est - x1) * st1 + (y_est - y1) * ct1
        t_2 = (x_est - x2) * st2 + (y_est - y2) * ct2
        # Välistamaks ristumised mis on teisel pool olekute suundasid
        if t_1 < 0 or t_2 < 0:
            return None
        # Kohalike koordinaatide teisendamine tagasi pikkuse ja laiuse kraadidesse
        laius_est = laius0 + y_est / 111319.9
        pikkus_est = pikkus0 + x_est / (111319.9 * math.cos(math.radians(laius0)))
        return (laius_est, pikkus_est)
    except Exception:
        return None

# Kahe punkti vaheline kaugus meetrites
def kaugus(a, b):
    dlat = (a[0] - b[0]) * 111319.9
    dlon = (a[1] - b[1]) * 111319.9 * math.cos(math.radians((a[0] + b[0]) / 2))
    return math.sqrt(dlat**2 + dlon**2)
# Funktsioon positsioneerimiste tulemuste parandamiseks - CT
def silumine(vaatlused: list) -> tuple | None:
    if len(vaatlused) < 2:
        return None
    # Keskmise laiuse ja pikkuse arvutamine nullpunktina
    laius0 = sum(v[0] for v in vaatlused) / len(vaatlused)
    pikkus0 = sum(v[1] for v in vaatlused) / len(vaatlused)

    # Abimeetod kraadide teisendamiseks kauguseks nullpunktist (meetrites)
    def to_xy(laius, pikkus):
        x = (pikkus - pikkus0) * math.cos(math.radians(laius0)) * 111319.9
        y = (laius - laius0) * 111319.9
        return x, y

    # Lineaarvõrrandisüsteemi koostamine kõigist olekutest
    A, b = [], []
    for laius, pikkus, suund in vaatlused:
        # Laiuse ja pikkuse teisendamine kohalikku koordinaatsüsteemi
        xi, yi = to_xy(laius, pikkus)
        # Suuna arvutamine radiaanidesse ja koosinuse ning siinuse väärtustamine
        t = math.radians(suund)
        ct, st = math.cos(t), math.sin(t)
        # Teisendatud väärtuste lisamine lineaarvõrrandisüsteemi
        A.append([ct, -st])
        b.append(ct * xi - st * yi)
    try:
        # Vähimruutude meetodil süsteemi lahendamine 
        res, _, _, _ = np.linalg.lstsq(
            np.array(A, dtype=float), np.array(b, dtype=float), rcond=None
        )
        x_est, y_est = res

        # Väärtuste teisendamine tagasi pikkuse ja laiuse kraadidesse
        laius_est = laius0 + y_est / 111319.9
        pikkus_est = pikkus0 + x_est / (111319.9 * math.cos(math.radians(laius0)))
        return (round(laius_est, 7), round(pikkus_est, 7))
    except Exception:
        return None

# Funktsioon raadiosaatja positsioneerimiseks Saatja_olek järjekorra põhjal - CT
def positsioneeri(olekud: list) -> dict | None:
    # Kontrollitakse, kas on piisavalt Saatja_olek isendeid tulenevalt muutujast MIN_OLEKUID
    if len(olekud) < MIN_OLEKUID:
        return None
    # Luuakse tulemuse sõnastik
    tulemus = {}
    # Tsükkel suund1 ja suund2 põhjal positsioneerimise sooritamiseks
    for attr, silt in [("suund1", "suund1"), ("suund2", "suund2")]:
        # Olekute taandamine laiust, pikkust ja suunda sisaldavateks järjenditeks ning nendest järjendi loomine
        olekud_list = [(o.laius, o.pikkus, getattr(o, attr)) for o in olekud]
        # Parima tulemuse algväärtustamine
        parim_tulemus = None
        # Parima tulemust toetavate olekute algväärtustamine
        parim_toetajad = 0

        # Tsükkel RANSAC algoritmi läbiviimiseks, kus iteratsioonide arv sõltub muutujast RANSAC_ITERATSIOONID
        for _ in range(RANSAC_ITERATSIOONID):
            # Suvaliselt kahe oleku valimine
            valim = random.sample(olekud_list, 2)
            # Kahe oleku vahel suundade ristumise leidmine ja selle ristumise asukoha väärtustamine kandidaadina
            kandidaat = leia_ristumine(valim[0], valim[1])
            # Kui olekute suunad ei ristu jätkatakse järgmise iteratsiooniga
            if not kandidaat:
                continue
            # Võrreldakse kandidaadi kaugust iga oleku asukohast (ehk lennutrajektoorist), kui asub lennutrajektoorile lähemal kui muutuja DISTANTS_TRAJEKTOORIST, jätkatakse järgmise iteratsiooniga
            if any(kaugus(kandidaat, (o.laius, o.pikkus)) < DISTANTS_TRAJEKTOORIST for o in olekud):
                continue
            # Toetavate ristumiste leidmine - olekut mille ristumispunkt kandidaadi ühe olekuga kandidaadile lähemal kui RANSAC_LAHEDUS_M
            toetajad = [
                v for v in olekud_list
                if (p := leia_ristumine(v, valim[0]))
                and kaugus(p, kandidaat) < RANSAC_LAHEDUS_M
            ]
            # Kandidaadi oleku lisamine toetavate olekute hulka
            if valim[0] not in toetajad:
                toetajad.append(valim[0])
            # Kui käesoleval iteratsioonil on rohkem toetavaid olekuid, lisatakse parimaks tulemuseks ning sooritatakse tulemuste parandamine toetavate olekute abil
            if len(toetajad) > parim_toetajad:
                parim_toetajad = len(toetajad)
                parim_tulemus = silumine(toetajad) if len(toetajad) >= MIN_OLEKUID else kandidaat
        # Kui parim tulemus on olemas, väärtustatakse see sõnastikuna
        if parim_tulemus:
            tulemus[silt] = {"laius": round(parim_tulemus[0], 7), "pikkus": round(parim_tulemus[1], 7)}
    # Tagastatakse tulemuse sõnastik
    return tulemus if tulemus else None

# Uue websocket ühenduse (kliendi) haldamine (kui avatakse kasutajaliides veebiserveri kaudu) - CT
async def ws_klient(websocket):
    _ws_clients.add(websocket)
    try:
        async for _ in websocket:
            pass
    finally:
        _ws_clients.discard(websocket)

# Websocket serveri käivitamine - CT
async def ws_main():
    async with websockets.serve(ws_klient, "0.0.0.0", WS_PORT):
        print(f"[WS] Server kuulab pordil {WS_PORT}")
        await asyncio.Future()

# Websocket serveri käivitamine eraldi lõimes - CT
def ws_loim():
    global _ws_loop
    try:
        _ws_loop = asyncio.new_event_loop()
        asyncio.set_event_loop(_ws_loop)
        _ws_loop.run_until_complete(ws_main())
    except Exception as e:
        print(e)

# Sõnumi saatmine kõigile ühendatud klientidele - CT
async def edasta(msg: str):
    for ws in list(_ws_clients):
        try:
            await ws.send(msg)
        except Exception:
            _ws_clients.discard(ws)
# Saadetava sõnumi koostamine ja saatmine meetodi edasta abil - CT
def saada_ws_uuendus(ak: Asukoht, saatjad: dict):
    if not _ws_clients or _ws_loop is None:
        return
    # Sõnumi väljade väärtustamine
    data = {
        "asukoht": {
            "laius": ak.laius, "pikkus": ak.pikkus, "suund": ak.suund
        } if ak.laius is not None else None,
        "saatjad": [
            {
                "hrl": s.hrl,
                "liigitus": s.liigitus,
                "olekuid": len(s.olekud),
                "viimane": {
                    "snr": s.olekud[-1].snr,
                    "rx1_rssi": s.olekud[-1].rx1_rssi,
                    "rx2_rssi": s.olekud[-1].rx2_rssi,
                    "aeg": s.olekud[-1].aeg,
                } if s.olekud else None,
                "positsioneeritud": s.positsioneeritud,
            }
            for s in saatjad.values()
        ],
    }
    # Meetodi edasta väljakutsumine 
    asyncio.run_coroutine_threadsafe(
        edasta(json.dumps(data)), _ws_loop
    )

# Funktsioon vastuvõetud sõnumi töötlemiseks
def tootle_sonum(andmed, ak, saatjad):
    # Sõnumi osade defineerimine
    tunnused = andmed.get("tunnused")
    gnss = andmed.get("gnss")
    aeg = andmed.get("aeg")

    # GNSS andmete uuendamine
    if not gnss:
        return
    if gnss.get("laius") is None or gnss.get("pikkus") is None or gnss.get("suund") is None:
        return

    ak.pikkus = gnss["pikkus"]
    ak.laius = gnss["laius"]
    ak.suund = gnss["suund"]

    hrl = tunnused.get("hrl")

    # Hõivatud ribalaiuse grupeerimine vastavalt muutujale HRL_BIN - CI
    hrl = round(int(float(hrl)) / HRL_BIN) * HRL_BIN

    # Kontroll, kas sama hrl väärtusega Saatja on juba olemas
    if hrl not in saatjad:
        # Kui pole, siis loodakse uus isend ja lisatakse saatjad sõnastikku
        saatjad[hrl] = Saatja(hrl=hrl, liigitus=tunnused.get("liigitus"),)
        print(f"Uus saatja: {hrl}")
    
    # Saatja defineerimine HRL põhjal
    saatja = saatjad[hrl]
    nurk = tunnused.get("nurk")
    if nurk is None:
        return
    # Kui kasutatakse paralleeli meetodit (PARALLEELSELT muutuja True)
    if PARALLEELSELT:
        suund1=(ak.suund - 90 + nurk) % 360
        suund2=(ak.suund + 90 - nurk) % 360
    # Kui kasutatakse diagonaali meetodit
    else:
        suund1=(ak.suund + nurk) % 360
        suund2=(ak.suund + 180 - nurk) % 360

    # Luuakse uus Saatja_olek vastavalt sõnumi tunnustele
    olek = Saatja_olek(
        laius=ak.laius,
        pikkus=ak.pikkus,
        asukoht_suund=ak.suund,
        nurk=nurk,
        suund1=suund1,
        suund2=suund2,
        snr=tunnused.get("snr"),
        rx1_rssi=tunnused.get("rx1_rssi"),
        rx2_rssi=tunnused.get("rx2_rssi"),
        aeg=aeg,
    )
    # Lisatakse saatja olek Saatja isendile ning edastatakse uuendus websockets kaudu
    saatja.lisa_olek(olek)
    saada_ws_uuendus(ak, saatjad) # CT


# Funktsioon PyZMQ ühenduse loomiseks ja sõnumite vastu võtmiseks - CT
def zmq_server(ak, saatjad, port):
    # Vastuvõtva sokkli loomine
    kontekst = zmq.Context()
    sokkel = kontekst.socket(zmq.PULL)
    sokkel.setsockopt(zmq.LINGER, 0)
    sokkel.setsockopt(zmq.RCVHWM, 10)
    sokkel.bind(f"tcp://0.0.0.0:{port}")
    print(f"[ZMQ] PULL seotud pordiga {port}")
    # Tsükkel sokkli pollimiseks
    while True:
        if sokkel.poll(1000, zmq.POLLIN):
            # Sõnumi defineerimine json formaati
            try:
                sonum = sokkel.recv()
                andmed = json.loads(sonum)
                tootle_sonum(andmed, ak, saatjad) # Sõnumi töötlemise väljakutsumine
            except json.JSONDecodeError as e:
                print(e)
            except Exception as e:
                print(e)

# Veebiserveri funktsioon kaart.html kuvamiseks pordil 0.0.0.0 - CT
def http_loim(port: int = 8080):
    kaust = os.path.dirname(os.path.abspath(__file__))
    handler = functools.partial(http.server.SimpleHTTPRequestHandler,
                                directory=kaust)
    server = http.server.HTTPServer(("0.0.0.0", port), handler)
    print(f"[HTTP] Kaart saadaval: http://localhost:{port}/kaart.html")
    server.serve_forever()

# Peafunktsioon mis kutsutakse välja programmi käivitamisel
def main():
    SALVESTISED_KAUST.mkdir(parents=True, exist_ok=True) # Salvestiste kausta loomine - CT
    ak = Asukoht() # Asukoht isendi loomine
    saatjad = {} # Saatjate sõnastik
    # Websockets lõime käivitamine - CT
    kasutajaliides = threading.Thread(target=ws_loim, daemon=True)
    kasutajaliides.start()
    # Veebiserveri lõime käivitamine - CT
    veebiserver = threading.Thread(target=http_loim, daemon=True)
    veebiserver.start()
    zmq_port = 5558
    zmq_server(ak, saatjad, zmq_port)

if __name__ == "__main__":
    main()

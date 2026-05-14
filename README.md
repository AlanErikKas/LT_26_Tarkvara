# LT_26_Tarkvara
Käesolevas repositooriumis asuvad süsteemi ja kaardistaja tarkvara programmifailid ning Sys_imiteerija.py skript, mis imiteerib süsteemi töövoogu kaardistuste andmestike põhjal.


## Riistvaranõuded

### Saatja
| Komponent | Nõue |
|---|---|
| Tarkvararaadio | ADALM-PLUTO (2RX modifikatsiooniga) või võrdväärne |
| GNSS moodul | SIM7600E-H või võrdväärne|
| Arvutusmoodul | Raspberry Pi 5 4 GB või võrdväärne |
| Võrk | (Tailscale) VPN (ühendus vastuvõtjaga) |

### Vastuvõtja (server)
| Komponent | Nõue |
|---|---|
| OS | Windows 10/11 |
| Võrk | (Tailscale) VPN (ühendus saatjaga) |

---

## Tarkvara nõuded

### Saatja (Linux)

**Python 3.12+** ning järgnevad paketid:

```bash
pip install pyzmq numpy scipy pyserial pynmea2
```

**GNU Radio 3.10**:

```bash
sudo apt install gnuradio gr-iio
```

### Vastuvõtja (Windows)

**Python 3.12+** ning järgnevad paketid:

```bash
pip install pyzmq numpy websockets
```

---

## Paigaldamine

### 1. Saatja seadistamine

Klooni repositoorium SDR seadmele:

```bash
git clone <repositooriumi-url>
cd LT_26_Andmed
```

Ava `analysaator.py` ja uuenda kaardistaja Tailscale IP:

```python
self._zmq_sock.connect("tcp://SINU_TAILSCALE_IP:5558")
```

Kontrolli GNSS porti:

```bash
ls /dev/ttyUSB*
```

Uuenda vajadusel `GNSS_lugeja` pordi väärtust `analysaator.py` failis:

```python
self.gnss = GNSS_lugeja(port='/dev/ttyUSB1', baud=115200)
```

### 2. Vastuvõtja seadistamine

Klooni repositoorium Windows arvutile ning paigalda sõltuvused:

```bash
pip install pyzmq numpy websockets
```

---

## Kasutamine

### Päris andmetega (süsteemi riistvara olemasolul)

**Vastuvõtjal** käivita server:

```bash
python server.py
```

Server käivitub ja kuvab:
```
[ZMQ] PULL seotud pordiga 5558
[HTTP] Kaart saadaval: http://localhost:8080/kaart.html
[WS] Server kuulab pordil 8765
```

Ava brauseris: `http://localhost:8080/kaart.html`

**Saatjal** käivita GNU Radio ahel:

```bash
QT_QPA_PLATFORM=offscreen python grc_ahel.py
```

### Salvestatud andmetega (imiteerimine)

Vastuvõtja server peab olema käivitatud. Seejärel käivita Sys_imiteerija.py:

```bash
python Sys_imiteerija.py ANDMESTIKU_TEE/ANDMESTIKU_NIMI.csv
```
Vastavad andmestikud leiad
https://github.com/AlanErikKas/LT_26_Andmed/

Imiteerimise järel uue imiteerimise sooritamiseks katkesta server.py töö (näiteks Ctrl+C) ja käivita see uuesti.

## Seadistus

Peamised muudetavad parameetrid failis `server.py`:

| Muutuja | Vaikeväärtus | Kirjeldus |
|---|---|---|
| `DISTANTS_TRAJEKTOORIST` | `80` | Minimaalne kaugus (m) vastuvõtja trajektoorist |
| `SAATJA_OLEK_PIKKUS` | `50` | Salvestatud olekute järjekorra pikkus saatja kohta |
| `MIN_OLEKUID` | `3` | Minimaalne olekute arv enne positsioneerimist |
| `PARALLEELSELT` | `True` | `True` = paralleelimeetod (p1-p9.csv), `False` = diagonaalimeetod (d1-d6.csv) |
| `RANSAC_ITERATSIOONID` | `100` | RANSAC algoritmi iteratsioonide arv |
| `RANSAC_LAHEDUS_M` | `20` | Toetava ristumise maksimaalne kaugus (m) |
| `HRL_BIN` | `1` | HRL grupeerimise samm, `1` = ei grupeerita |

---

## Väljundid

- **CSV salvestised** — `./salvestised/saatja_<hrl>.csv` - iga tuvastatud saatja kohta eraldi fail
- **Logifailid** — `sdr_log_<kuupäev>.jsonl` - saatja seadme kaustas, JSON-formaadis logi

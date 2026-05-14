import csv, json, time, sys, zmq
from pathlib import Path

# Käesolev lähtekood on genereeritud täielikult kasutades Claude Sonnet 4.6 keelemudelit
# Kood imiteerib süsteemi poolt PyZMQ sõnumite saatmist katsetuste andmestike põhjal

VIIVITUS = 0.1  # Sekundid iga sõnumi saatmise vahel

# Funktsioon CSV faili laadimiseks
def lae_csv(fail):
    with open(fail, newline='') as f:
        return [{k: (float(v) if k != "hrl" else v) for k, v in row.items()}
                for row in csv.DictReader(f)]

# Funktsioon PyZMQ sõnumi saatmiseks
def saada(read, socket):
    for i, r in enumerate(read):
        socket.send(json.dumps({
            "aeg":  r["aeg"],
            "gnss": {"laius": r["laius"], "pikkus": r["pikkus"], "suund": r["asukoht_suund"]},
            "tunnused": {"hrl": r["hrl"], "nurk": r["nurk"], "snr": r["snr"],
                         "rx1_rssi": r["rx1_rssi"], "rx2_rssi": r["rx2_rssi"],
                         "lamedus": None, "liigitus": None},
        }).encode())
        print(f"[{i+1:>4}/{len(read)}] hrl={r['hrl']}  nurk={r['nurk']:+.1f}  snr={r['snr']:.1f}")
        time.sleep(VIIVITUS)

# Peafunktsioon töötsükli käivitamiseks
def main():
    # Kui failinime pole antud
    if len(sys.argv) < 2:
        print("Kasutus: python Sys_imiteerija.py tee/failinimi.csv")
        sys.exit(1)

    csv_fail = Path(sys.argv[1])
    if not csv_fail.exists():
        print(f"[ERROR] Faili ei leitud: {csv_fail}"); sys.exit(1)
    # CSV failist ridade lugemine
    read = lae_csv(csv_fail)
    print(f"[INFO] {len(read)} rida, viivitus {VIIVITUS}s/rida")

    sock = zmq.Context().socket(zmq.PUSH)
    sock.connect("tcp://localhost:5558")
    print("[ZMQ] Ühendatud tcp://localhost:5558")
    time.sleep(0.2)

    try:
        saada(read, sock)
    except KeyboardInterrupt:
        print("\n[INFO] Peatatud.")
    finally:
        sock.close()

if __name__ == "__main__":
    main()
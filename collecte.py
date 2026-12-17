import os
import time
import serial
import serial.tools.list_ports

ports = list(serial.tools.list_ports.comports())
if not ports:
    print("Aucun port COM detecte.")
    raise SystemExit(1)

print("Ports COM disponibles :")
for p in ports:
    print(f"  {p.device} - {p.description}")

port = input("\nPort du Slave (ex: COM3) : ").strip()
label = input("Classe (bon_geste / repos / mauvais_poignet) : ").strip()
duree = int(input("Duree en secondes [10] : ").strip() or "10")
split = input("Split (training / testing) [training] : ").strip().lower()
if split not in ("training", "testing"):
    split = "training"

os.makedirs(f"dataset/{split}", exist_ok=True)
fichier = f"dataset/{split}/{label}.{int(time.time())}.csv"
cible = duree * 50  # 50 Hz

print(f"\nConnexion a {port}...")
with serial.Serial(port, 115200, timeout=1) as ser, open(fichier, "w", encoding="utf-8", newline="") as f:
    time.sleep(2)
    ser.reset_input_buffer()

    print(f"Debut dans 2 s - prepare le mouvement : {label}")
    time.sleep(2)
    ser.reset_input_buffer()

    f.write("timestamp,accX,accY,accZ,emg\n")
    n = 0
    print("Enregistrement en cours...")

    while n < cible:
        ligne = ser.readline().decode("utf-8", errors="ignore").strip()
        morceaux = ligne.split(",")
        if len(morceaux) == 4:
            try:
                ax, ay, az, emg = [int(x) for x in morceaux]
                f.write(f"{n * 20},{ax},{ay},{az},{emg}\n")
                n += 1
            except ValueError:
                continue

print(f"Termine : {n} echantillons enregistres dans {fichier}")
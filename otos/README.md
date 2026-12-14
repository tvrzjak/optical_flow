# SparkFun Optical Tracking Odometry Sensor (OTOS, PAA5160E1)

Senzor je připojený k RPi (192.168.20.33) přes I2C-1 (3V3, GND, SDA, SCL), adresa 0x17. OTOS
uvnitř sám skládá optický flow (PAA5160E1) s IMU (LSM6DSO) a vrací polohu, rychlost, zrychlení
a jejich σ. Registry jsou ověřené proti oficiální knihovně
[sparkfun/Qwiic_OTOS_Py](https://github.com/sparkfun/Qwiic_OTOS_Py) (na RPi v `~/of_sensor/vendor`).

| soubor | kde běží | účel |
|---|---|---|
| `otos_protocol.py` | RPi i PC | registry, převody na SI, formát UDP paketu (v2, čte i v1) |
| `otos_forwarder.py` | RPi | I2C (100 Hz) → UDP broadcast `192.168.20.255:12347`, příkazy na `:12348` |
| `otos_view.py` | PC | živé grafy: rychlost v rámci senzoru, ω, zrychlení, trajektorie, status |
| `../scripts/setup_otos_service.sh` | RPi | systemd služba `otos-forward` (start po bootu) |

## Logování do pcapu (TAP)

Služba `otos-forward` po startu RPi sama posílá pakety jako broadcast podsítě; TAP je zachytí s HW
časem spolu se skenery a IMU. Rozparsuje je `velocity_stack/scripts/tap_capture.py` (typ zařízení
`otos`, v rigu `"udp_port": 12347`) → `<out>/otos/otos.csv` (rychlost, ω, zrychlení v rámci senzoru,
σ, poloha OTOS, status; čas RPi namapovaný na HW čas TAPu) a `meta.json`.

Instalace (jednou, viz i kap. 2 hlavního README):
```bash
sudo bash ~/of_sensor/mtf-01p/scripts/setup_otos_service.sh      # [IP:PORT]
journalctl -u otos-forward -b                                    # log služby
```
Běží vedle `of-forward` (MTF-01P na UART, `:12346`); nic spolu nesdílí.

**Kalibrace IMU** (~0,6 s, senzor musí stát) proběhne jen při prvním startu služby po bootu RPi
(značka `/dev/shm/otos_calibrated` s boot_id): AGV při zapnutí stojí a restart služby během jízdy
kalibraci ani polohu nezmění. Ručně: tlačítko v `otos_view.py` nebo
`python3 otos_forwarder.py --calib always` (po zastavení služby).

## Ruční spuštění a prohlížeč

```bash
sudo systemctl stop otos-forward                      # na RPi, pokud běží služba
python3 otos_forwarder.py                             # --rate 100, --udp-target …, --calib auto|always|never
```
Na PC (služba může běžet, broadcast přijme kdokoli v podsíti):
```bash
python otos_view.py                       # --csv zaznam.csv uloží i všechny vzorky
```
Tlačítka v okně posílají na RPi (UDP :12348) příkazy **Reset polohy** a **Kalibrace IMU**; v paketu
se zvýší čítač `resets`, takže skok polohy je v záznamu vidět.

## Paket v2 (56 B, little-endian)

`b'OTOS'` | ver u8 = 2 | status u8 | seq u32 | t_mono_ns u64 (CLOCK_MONOTONIC RPi před čtením) |
9× int16 poloha x, y, h / rychlost x, y, ω / zrychlení x, y, α | 9× int16 σ téhož | i2c_errors u8 |
resets u8. Měřítka: ±10 m, ±π rad, ±5 m/s, ±2000 °/s, ±16 g, ±1000π rad/s² na int16.

## Poznámky
- Poloha, rychlost a zrychlení jsou v rámci senzoru při posledním resetu („field“); do rámce senzoru
  je otáčí o −heading prohlížeč i `tap_capture.py`.
- Status: náklon (bit 0), varování optického sledování (bit 1), chyba PAA (bit 6), chyba LSM (bit 7).
  Náklon se hlásí i tehdy, když senzor nebyl po zapnutí kalibrován v klidu.
- σ jsou podle SparkFun statistické veličiny vnitřního filtru, ne skutečná chyba.
- I2C běží na 100 kHz (výchozí RPi): jedno čtení (status + 2× 18 B) trvá ≈ 4 ms. Pro vyšší rychlost
  čtení než 100 Hz nastavit `dtparam=i2c_arm_baudrate=400000` v `/boot/firmware/config.txt`.

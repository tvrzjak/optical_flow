# Optická odometrie pro AGV (MTF-01P a SparkFun OTOS)

## 1. Účel a stav

Repozitář obsahuje software pro dva optické senzory rychlosti AGV připojené k Raspberry Pi:

- **senzor A – MTF-01P** (optický flow PMW3901 + ToF dálkoměr, UART): vlastní filtrační řetězec
  (`estimator.py`), kalibrační nástroj a přeposílání syrových rámců do sítě;
- **senzor B – SparkFun OTOS** (optický flow PAA5160E1 s vlastním laserovým osvětlením + IMU
  LSM6DSO, I2C, složka `otos/`): fúze flow a IMU je uvnitř modulu, RPi data jen čte a posílá do sítě.

Po zapnutí RPi oba senzory samy vysílají 100 Hz UDP broadcast, který se zaznamená síťovým TAPem
nebo Wiresharkem spolu s ostatními daty vozidla (kap. 4). Princip měření a matematika jsou v kap. 9
a v prezentaci (`presentation/`), záznam testů na AGV v kap. 10.

**Hlavní výsledky (AGV s mecanum koly, jízdy do 0,53 m/s, kap. 10):**

| | A: MTF-01P | B: SparkFun OTOS |
|---|---|---|
| RMSE jízda vpřed / bokem (proti žádané rychlosti PLC) | 110 / 241 mm/s | **37 / 45 mm/s** |
| výpadky při \|v\| > 0,2 m/s (méně než ½ skutečné rychlosti) | 15 % vpřed, 45 % bokem | **0 %** |
| RMSE vx / vy / ω proti enkodérům kol, po kalibraci | – | **17 / 21 mm/s, 17 mrad/s** |
| průměrná relativní odchylka rychlosti při \|v\| > 0,2 m/s | – | **7,1 %** (medián 5,6 %) |
| zpoždění | – | ~16–20 ms |

OTOS dává použitelnou rychlost bez výpadků; MTF-01P při plné rychlosti ztrácí sledování a v této
podobě pro AGV použitelný není.

![](./docs/4.png)

## 2. Hardware a příprava Raspberry Pi

| | senzor A: MTF-01P | senzor B: SparkFun OTOS |
|---|---|---|
| čip optického flow | PixArt PMW3901 | PixArt PAA5160E1 |
| výška nad podlahou | měří ToF dálkoměr v modulu, ≥ 8 cm | pevná, 10–27 mm, vlastní laserové osvětlení |
| IMU | ne (externí IMU) | LSM6DSO v modulu, fúze uvnitř |
| rozhraní na RPi | UART `/dev/ttyAMA0`, 115200 Bd (skupina `dialout`) | I2C-1, adresa 0x17 (skupina `i2c`) |
| služba po startu | `of-forward` → `192.168.20.255:12346` | `otos-forward` → `192.168.20.255:12347` |

**Zapojení:** MTF-01P TX → pin 10 (RX), RX → pin 8 (TX), napájení a GND; OTOS 3V3 → pin 1,
SDA → pin 3, SCL → pin 5, GND → pin 6.

**Příprava čisté karty** (RPi OS Lite, ověřeno na Raspberry Pi 4 s Debianem 13). Kód leží na RPi
v `~/of_sensor/mtf-01p` (kopie tohoto repozitáře):

```bash
sudo raspi-config nonint do_i2c 0             # I2C
sudo raspi-config nonint do_serial_cons 1     # bez sériové konzole na UARTu
sudo raspi-config nonint do_serial_hw 0       # UART zapnutý
echo dtoverlay=disable-bt | sudo tee -a /boot/firmware/config.txt              # RPi 4: PL011 (ttyAMA0) na GPIO14/15 místo Bluetooth
echo dtparam=i2c_arm_baudrate=400000 | sudo tee -a /boot/firmware/config.txt   # OTOS plných 100 Hz
sudo systemctl disable hciuart
sudo apt install python3-serial python3-smbus i2c-tools
sudo apt install python3-numpy python3-matplotlib    # jen pro sensor_node.py / calibration_tool.py na RPi
sudo bash scripts/setup_logging_service.sh    # služba of-forward (MTF-01P) + eth0 drží IP bez linky
sudo bash scripts/setup_otos_service.sh       # služba otos-forward (OTOS)
sudo reboot
```

Na RPi 5 je `/dev/ttyAMA0` na GPIO14/15 už ve výchozím stavu, `disable-bt` tam není potřeba.
`eth0` musí mít statickou IP (na AGV `192.168.20.33/24`): buď při instalaci systému, nebo
`sudo bash scripts/setup_eth0_static.sh 192.168.20.33/24` (kap. 5). Ověření: `i2cdetect -y 1`
ukáže adresu `17`, `ls -l /dev/serial0` ukazuje na `ttyAMA0`.

## 3. Přehled souborů

| Soubor | Účel |
|---|---|
| `mtf01_link.py` | Parser rámců Micolink (stavový automat + dekódování payloadu). |
| `estimator.py` | MTF-01P: filtrace, kalibrace, ZUPT, výpočet Vx/Vy/výšky a trajektorie. |
| `calib_store.py` | Perzistence kalibrace do `calibration.json`. |
| `sensor_node.py` | MTF-01P headless: UART → filtrace → UDP (JSON s rychlostí). |
| `raw_forwarder.py` | MTF-01P: syrové Micolink rámce → UDP (běží jako služba `of-forward`). |
| `calibration_tool.py` | MTF-01P: grafický kalibrační a diagnostický nástroj (matplotlib). |
| `example_listener.py` | Referenční UDP klient pro výstup `sensor_node.py`. |
| `mtfctl.sh`, `mtf_shell.py` | Spouštěč nástrojů MTF-01P (z SSH, resp. menu telnetu). |
| `otos/` | SparkFun OTOS: forwarder (služba `otos-forward`), protokol paketu, živý prohlížeč – `otos/README.md`. |
| `scripts/` | Instalace služeb, statické IP a telnetu. |
| `presentation/` | Prezentace (princip, matematika, srovnání senzorů, výsledky), slidy jako HTML. |
| `docs/` | Obrázky do README. |

## 4. Jak se co spouští

### Po zapnutí RPi (provoz, záznam dat)

Nic se nespouští ručně. Po startu (~30–40 s) běží obě služby a posílají broadcast do podsítě:

| služba | senzor | cíl | obsah |
|---|---|---|---|
| `of-forward` | MTF-01P | `192.168.20.255:12346` | syrové Micolink rámce, 100 Hz |
| `otos-forward` | OTOS | `192.168.20.255:12347` | paket v2 (56 B): poloha, rychlost, zrychlení, σ, status, 100 Hz |

- Záznam: Wireshark / dumpcap na PC nebo síťový TAP, filtr `udp.port in {12346 12347}`.
  Broadcast nepotřebuje příjemce, RPi vysílá i zapojené jen do portu TAPu (`eth0` si drží IP i bez linky).
- **OTOS kalibruje IMU při prvním startu služby po zapnutí** (~0,6 s) – AGV musí při zapnutí RPi stát.
  Restart služby za jízdy kalibraci neopakuje.
- Stav a log: `systemctl status of-forward otos-forward`, `journalctl -u otos-forward -b`.

### Prohlížení na PC (služby mohou běžet)

```bash
python otos/otos_view.py                     # OTOS živě: rychlost, ω, zrychlení, trajektorie; tlačítka Reset / Kalibrace IMU
python calibration_tool.py --udp-raw 12346   # MTF-01P živě ze syrových rámců of-forward (grafy, slidery filtru)
```

Na PC stačí `pip install numpy matplotlib pyserial`.

### Ruční nástroje MTF-01P na RPi

UART smí mít otevřený jen jeden proces, takže před nástroji, které čtou `/dev/ttyAMA0`, je potřeba
službu zastavit (přes SSH, kap. 5):

```bash
cd ~/of_sensor/mtf-01p
sudo systemctl stop of-forward
./mtfctl.sh sensor --udp-target 192.168.20.2:12345     # filtrovaná rychlost jako JSON (kap. 8)
./mtfctl.sh calib --height 15                          # kalibrační nástroj, potřebuje displej na RPi
./mtfctl.sh forward --udp-target 192.168.20.2:12346    # syrové rámce na jiný cíl
sudo systemctl start of-forward
```

Příjem výstupu `sensor_node.py` kdekoliv v síti: `python3 example_listener.py --port 12345`.

### Ruční běh OTOS

```bash
sudo systemctl stop otos-forward
python3 otos/otos_forwarder.py --rate 100 --calib always    # --udp-target IP:PORT, --calib auto|always|never
sudo systemctl start otos-forward
```

## 5. Vzdálený přístup

### SSH (výchozí)

```bash
ssh <uživatel>@192.168.20.33          # přes eth0; RPi může mít i Wi-Fi
cd ~/of_sensor/mtf-01p
```

Přes SSH se dělá vše z kap. 4 (služby, ruční nástroje, aktualizace kódu).

### Statická IP na `eth0`

Na přímém spojení RPi–PC ani v TAPu není DHCP server; s "automatickou IP" by `eth0` po startu
~45 s čekalo a zůstalo vypnuté. IP musí být statická – buď nastavená už v profilu NetworkManageru,
nebo skriptem:

```bash
sudo bash scripts/setup_eth0_static.sh 192.168.20.33/24
```

Skript založí profil `eth0-static` (`ipv4.method: manual`) a konkurující profily pro `eth0` vypne.
`setup_logging_service.sh` navíc nastaví `ignore-carrier`, aby `eth0` drželo IP i bez linky.

### Telnet menu (volitelné, na současné kartě nenainstalované)

Pro servis bez SSH klienta lze doinstalovat menu přes telnet, které po připojení rovnou nabídne
zkrácené příkazy pro MTF-01P:

```bash
sudo bash scripts/setup_telnet.sh     # telnetd jako systemd socket, účet mtfop bez hesla, mtf_shell.py místo loginu
telnet 192.168.20.33
```

| Příkaz | Ekvivalent | Poznámka |
|---|---|---|
| `sensor <ip:port> [výška_cm]` | `sensor_node.py --udp-target ... [--height ...]` | bez výšky auto-odhad ze senzoru |
| `forward [ip:port]` | `raw_forwarder.py [--udp-target ...]` | |
| `listen <port>` | `example_listener.py --port ...` | |
| `calib [výška_cm]` | `calibration_tool.py --serial /dev/ttyAMA0 [--height ...]` | potřebuje displej |
| `calib-remote <port>` | `calibration_tool.py --udp-raw ...` | |
| `logging start\|stop\|status` | `systemctl … of-forward` | menu samo upozorní, když služba drží UART |
| `help`, `exit` | – | |

Menu ovládá jen MTF-01P (služba `otos-forward` se v něm neřídí). Telnet nemá autentizaci ani
šifrování – kdokoli s přístupem na port 23 může spouštět uvedené nástroje s libovolnými cíli.
Je určen jen pro přímé, fyzicky důvěryhodné servisní spojení; v síti s dalšími zařízeními omezit
port 23 firewallem nebo telnet neinstalovat a používat SSH.

## 6. MTF-01P: algoritmus filtrování (`estimator.py`)

1. **Gating quality** – vzorek s `flow_quality < quality_min` se do filtru
   vůbec nepustí (drží se poslední platná hodnota). Prahuje se pouze podle
   `flow_quality`, ne podle `dis_status`/`flow_status`.
2. **Hampel filtr** (medián + MAD, okno 11 vzorků) – odliší jednorázový
   výpadek/skok od skutečné trvalé změny (např. reálný přejezd hrbolu).
   Do historie filtru se ukládají syrové hodnoty, ne přefiltrované –
   jinak by filtr při trvalé změně „oslepl“ a už by ji nikdy nepustil.
3. **Medián + EMA** – doladění šumu po Hampelu (medián okno 7,
   `ema_alpha_vel`/`ema_alpha_dist`).
4. **Kompenzace výškou** – `Vx = ema_vx * height_m` atd.
5. **ZUPT (zero-velocity update)** – detekce klidu přes RMS (ne
   směrodatnou odchylku – ta by u jízdy konstantní rychlostí mylně
   hlásila klid) posledních `stationary_window` vzorků. V klidu:
   - výstupní Vx/Vy se přiškrtí přesně na 0 (zabraňuje driftu
     integrátoru trajektorie),
   - nulový bod (`bias_x`, `bias_y`) se pomalu doučuje směrem k
     aktuálnímu syrovému flow (kompenzace teplotního/osvětlovacího
     driftu senzoru v čase),
   - doučování má okamžitou pojistku na aktuální (nezprůměrovaný)
     vzorek (`bias_gate_raw`), aby se při rozjezdu z klidu nestihl
     zkazit nulový bod ještě před tím, než ZUPT okno rozjezd rozpozná.
6. **Trajektorie** – dead-reckoning integrací Vx/Vy v souřadnicích
   senzoru. `dt` se počítá z časového razítka senzoru (`time_ms`), ne
   z hodin hostitele – eliminuje jitter OS/vlákna/UDP přenosu.
   Integrační chyba se resetuje pouze v okamžiku detekce stání.

## 7. MTF-01P: kalibrace

Kalibrace měří v klidu:
- `dist_offset` – korekci na zadanou referenční výšku (`--height`, výchozí 15 cm),
- `bias_x`, `bias_y` – nulový bod optického flow.

Postup:

1. Senzor položit nehybně na referenční výšku nad podlahou (rovná deska,
   žádný pohyb, rovnoměrné osvětlení).
2. Spustit `calibration_tool.py` (kap. 4). Po dobu kalibrace (výchozí
   300 vzorků ≈ 3 s) zobrazuje panel `KALIBRACE xx %`.

   ![](./docs/1.png)

3. Po dokončení kalibrace ověřit v textovém panelu pod grafy:
   - `bias=(x, y)` – v jednotkách raw flow, u klidného senzoru řádově jednotky,
   - `dist_offset` – v cm,
   - graf Vx/Vy drží nulu, graf výšky je stabilní kolem referenční hodnoty.
4. Vyzkoušet reálný pohyb senzorem (posun v ose X, v ose Y, návrat do
   klidu) a ověřit, že rychlost po pohybu klesne zpět na přesnou nulu (ZUPT)
   a trajektorie odpovídá směru pohybu.
5. Uložit kalibraci tlačítkem **„Uložit kalibraci“** → zapíše se do
   `calibration.json` vedle skriptů.

`sensor_node.py` i `calibration_tool.py` čtou a zapisují stejný `calibration.json`. Pokud existuje,
`sensor_node.py` při startu kalibrační fázi přeskočí; novou kalibraci vynutí `--recalibrate`.

Prahy filtru (`quality_min`, EMA alfy, Hampel k, práh klidu) lze doladit za běhu slidery –
doporučeno při první instalaci na konkrétní podlahu a osvětlení.

Pokud kvalita klesne pod mez, rychlost se přestane brát jako platná. Dochází k tomu například při
rychlé změně naměřené výšky, kdy kamera vidí rychlé změny v pixelech, ale pohyb je nulový:

![](./docs/3.png)

**OTOS** se kalibruje jinak: IMU automaticky po zapnutí (kap. 4), měřítko rychlosti a poloha
senzoru vůči středu AGV proti referenci (enkodéry) při vyhodnocení – viz kap. 10.

## 8. Formát UDP výstupu `sensor_node.py`

Jeden JSON objekt na řádek (newline-terminated), UDP:

```json
{"t": 1699999999.123, "vx": 0.0, "vy": 0.0, "h": 15.1,
 "flow_ok": true, "dist_ok": true, "static": true, "q": 180, "calib": false}
```

| Pole | Význam |
|---|---|
| `t` | čas přijetí na hostiteli [s, unix time] |
| `vx`, `vy` | rychlost [cm/s] |
| `h` | filtrovaná výška [cm] |
| `flow_ok`, `dist_ok` | platnost aktuálního vzorku dle prahu kvality |
| `static` | příznak ZUPT (senzor vyhodnocen jako nehybný) |
| `q` | `flow_quality` posledního vzorku [0–255] |

Formát paketu OTOS je popsaný v `otos/README.md`.

## 9. Princip a volba senzoru

Shrnutí prezentace ze složky `presentation/`.

### Co senzor měří

Optický flow senzor je malá kamera (PMW3901 35 × 35 px, zorné pole ~42°), která snímá podlahu
stovky až tisíce snímků za sekundu a hledá posun obrazu mezi dvěma snímky. Rovnice
pohybového pole (Longuet-Higgins & Prazdny) pro kameru kolmo k podlaze ve výšce h:

    ū / f = −vx / h − ωy        (obdobně pro druhou osu)

- **Měřítko dává výška:** senzor měří úhlovou rychlost obrazu, ne rychlost. Rychlost je
  v = h · Δn · α / Δt, kde α = FOV / N ≈ 0,0209 rad/px. Proto ToF dálkoměr u senzoru A.
- **Náklon je od translace nerozlišitelný:** náklon rychlostí ω posune obraz stejně jako pohyb
  rychlostí h · ω. Bez gyroskopu je nelze oddělit, proto IMU.
- Rotace kolem svislé osy a změna výšky dávají pole, které se přes celý obraz průměruje k nule.

### Jak jít pod rozlišení pixelu

- **Block matching (SAD):** hledá posun d minimalizující součet absolutních rozdílů bloku v okně ±R px.
- **Parabolická interpolace:** z hodnot S₋₁, S₀, S₊₁ kolem minima
  δ = (S₋₁ − S₊₁) / (2 (S₋₁ − 2 S₀ + S₊₁)), tedy zlomek pixelu (pozor na „pixel locking“).
- **Lucas–Kanade:** gradientní metoda, d = −Iₜ / Iₓ; v 2D přes strukturní tenzor G, spolehlivost
  podle jeho menšího vlastního čísla.

### Rozpočet chyb a proč nízký senzor

| | A: MTF-01P, h ≈ 12 cm | B: OTOS, h ≈ 10 mm |
|---|---|---|
| změna výšky δh = 1 mm (δv/v = δh/h) | 0,8 % | 10 % |
| chyba z náklonu h · ω při 1 °/s | 2,1 mm/s | 0,17 mm/s |
| šum výšky z ToF ±1 cm | ~8 % do rychlosti | není (měřítko = kalibrační konstanta) |
| osvětlení | bez vlastního, ve stínu podvozku klesá kvalita | vlastní laser, nezávislé na okolí |
| IMU | externí (IMU stanice, EKF) | LSM6DSO v modulu, synchronní fúze uvnitř |

**IMU je potřeba v obou případech:** senzor mimo střed otáčení měří v + ω × r, takže pro
rychlost středu AGV se odečítá ω × r (r = poloha senzoru); gyro dává natočení pro polohu
a akcelerometr přemostí výpadky flow. Drift polohy pak určuje hlavně bias gyra
(příčná chyba ≈ ½ · v · b_g · t², např. 0,31 m za 60 s při 1 m/s a 0,01 °/s).

Z testů na stole vyšel lépe **nízký senzor B s vlastní IMU**: vlastní osvětlení, ~12× menší vliv
náklonu, žádný šum dálkoměru v řetězci a IMU přímo v modulu. Jeho rizikem je citlivost na změnu
výšky (tuhá montáž, prahy) a nutnost kalibrovat měřítko na povrch. Měření na AGV (kap. 10)
to potvrzují.

## 10. Testy na AGV

### 10.1 Sestava a záznam

![](./docs/agv_montaz_predek.jpg) ![](./docs/agv_montaz_detail.jpg)

- **Vozidlo:** AGV s mecanum koly, betonová podlaha haly. Datum: 9. 12. 2026.
- **Montáž:** deska na předním čele AGV pod ovládacím panelem, Raspberry Pi na desce, senzory na jejím
  okraji míří k podlaze. Montáž je provizorní (bez tlumení).
- **Poloha OTOS** vůči středu AGV určená z dat (otáčení na místě): 0,60 m před středem, v ose vozidla
  (0,598 / −0,006 m), natočení os 0,75°.
- **Záznam:** síťový TAP s hardwarovým časem – RPi (oba senzory, 100 Hz), enkodéry kol (PROFINET),
  žádaná rychlost z PLC, IMU stanice a lidar, vše na jedné časové ose.
- **Reference:** u OTOS **enkodéry kol**; u MTF-01P jen **žádaná rychlost z PLC** (enkodéry v jeho
  jízdě nejsou), proto je přímé srovnání A × B v kap. 10.7 proti žádané rychlosti pro oba.

### 10.2 Jízdní scénář

Cyklický scénář, dvakrát opakovaný, AGV se fyzicky vrací na start (OTOS: 155 s, dráha 26,6 m):

1. otáčení na místě 0,46 rad/s,
2. jízda 4 m vpřed / vzad, 0,5 m/s,
3. jízda bokem 2,6 m, 0,53 m/s,
4. otáčení opačným směrem, jízda bokem zpět a vzad do startu.

Fáze (vpřed / bokem / otáčení / stání) se určují automaticky z reference a v grafech jsou barevně
podbarvené. Senzor A jel stejný scénář v samostatné jízdě.

### 10.3 Metodika vyhodnocení

- **RMSE** – odmocnina střední kvadratické chyby proti referenci, z nevyhlazených 100Hz vzorků
  (vx podélně, vy příčně v mm/s, ω v mrad/s), rychlost středu AGV.
- **Medián |chyby|** – typická chyba bez vlivu výpadků; velký rozdíl RMSE × medián znamená, že chybu
  tvoří hlavně výpadky.
- **Relativní odchylka** – (|v_senzor| − |v_ref|) / |v_ref| pro vzorky s |v_ref| > 0,2 m/s:
  průměr se znaménkem (systematická chyba měřítka), průměr absolutní hodnoty (MAE), medián a 95. percentil.
- **Výpadek** – vzorek, kdy senzor při |v_ref| > 0,2 m/s ukazuje méně než ½ skutečné rychlosti.
- **Kalibrace OTOS** – natočení os, měřítko x, y a ω, časový posun a poloha senzoru nafitované na
  enkodéry **téhož záznamu**. Čísla „po kalibraci“ jsou proto optimistická horní mez, ne nezávislé
  ověření; „bez kalibrace“ = jen osy a poloha senzoru.
- **Dráha** – prostá integrace rychlosti bez jakékoli korekce, start v počátku.

### 10.4 Senzor A: MTF-01P

Celá jízda proti žádané rychlosti z PLC (rotace z gyra IMU stanice):

![](./docs/mtf_jizda.png)

Detail 36 s – při plné rychlosti rychlost opakovaně na desetiny sekundy spadne k nule:

![](./docs/mtf_detail.png)

| druh pohybu | RMSE vx | RMSE vy | medián \|chyby\| | RMSE / rychlost jízdy | výpadky |
|---|---|---|---|---|---|
| vpřed / vzad (0,5 m/s) | 110 mm/s | 23 mm/s | ≈ 27 mm/s (vx) | **22 %** | **15 %** vzorků |
| bokem (0,53 m/s) | 36 mm/s | 241 mm/s | ≈ 62 mm/s (vy) | **46 %** | **45 %** vzorků |
| otáčení na místě | 14 mm/s | 45 mm/s | – | – | – |
| stání | 7 mm/s | 5 mm/s | – | – | – |

![](./docs/mtf_draha.png)

- Medián chyby je při jízdě vpřed ~5 % rychlosti, RMSE 22 % – **chybu tvoří výpadky, ne běžný šum**.
- Výpadky se sčítají do dráhy: bokem senzor ujede jen 1,3–1,5 m místo ~3 m (≈ 50 %), jízdy vpřed jsou
  kratší. Konec dráhy je 0,77 m od startu (žádaná rychlost 0,13 m, lidar 0,37 m).
- Pomalá jízda, rozjezdy, doběhy a stání sedí; ω z gyra IMU stanice sleduje referenci.
- Pravděpodobná příčina výpadků [odhad]: ztráta sledování textury – PMW3901 nemá vlastní osvětlení,
  pod podvozkem je stín a při vyšší úhlové rychlosti obrazu (v/h) se obraz rozmaže; vibrace přidávají
  kmitání výšky, které se navíc promítá přes ToF dálkoměr.

### 10.5 Senzor B: SparkFun OTOS

Celá jízda proti enkodérům kol a integrovaná dráha:

![](./docs/otos_jizda.png)

![](./docs/otos_detail.png)

**Přenos a dostupnost:** 15 544 paketů, 100,0 Hz, žádný ztracený paket ani restart; varování sledování
v 0,02 % vzorků, náklon ani chyba čipu nikdy → dostupnost **99,98 %**. Žádný výpadek (0 % vzorků pod ½
rychlosti).

**RMSE proti enkodérům** (celá jízda):

| OTOS | vx [mm/s] | vy [mm/s] | ω [mrad/s] | zpoždění |
|---|---|---|---|---|
| bez kalibrace (měřítko 1) | 29 | 30 | 16 | ~15 ms |
| **po kalibraci** | **17** | **21** | **17** | **~16–20 ms** |

**Relativní odchylka rychlosti** (vzorky s |v| > 0,2 m/s):

| | vzorků | průměrná odchylka (bias) | průměrná abs. odchylka (MAE) | medián | 95. percentil | v toleranci ±10 % |
|---|---|---|---|---|---|---|
| bez kalibrace, vše | 5 456 | −12,2 % | 12,7 % | 11,3 % | 25,4 % | 43 % |
| **po kalibraci, vše** | 5 455 | **−2,8 %** | **7,1 %** | **5,6 %** | **18,0 %** | **74 %** |
| po kalibraci, vpřed / vzad | 3 142 | −2,2 % | 5,4 % | 4,4 % | 13,5 % | 85 % |
| po kalibraci, bokem | 2 159 | −3,7 % | 9,4 % | 8,4 % | 21,7 % | 58 % |
| ω při otáčení (\|ω\| > 0,3 rad/s) | 2 337 | −0,9 % | 3,2 % | – | 8,4 % | – |

Klouzavý průměr 0,5 s sníží MAE jen ze 7,1 na 6,4 % – chyba má velkou pomalou složku (kap. 10.6).

**Měřítko:** bez kalibrace OTOS ukazuje o **9–11 % menší rychlost** (k = 1,116 v x, 1,097 v y),
stejně v obou osách – typicky výška nad podlahou a povrch. SparkFun udává 3–5 %, měřítko je tedy nutné
kalibrovat na konkrétní podlahu. ω z vnitřního gyra sedí (měřítko 0,983).

![](./docs/otos_draha.png)

**Dráha:** délka ujeté dráhy z OTOS po kalibraci 26,78 m proti 26,63 m z enkodérů (+0,6 %), bez kalibrace
−7,7 %. Poloha integrovaná bez korekce natočení končí 1,04 m od startu (enkodéry 0,18 m – prokluz
mecanum kol, lidar 0,04 m), tedy ~4 % dráhy; chyba roste skokově s každým cyklem, hlavně kolem otáčení
na místě. Pro polohu by OTOS potřeboval korekci natočení (externí gyro / lidar).

**Systematický posun při otáčení:** při otáčení na místě ukazuje OTOS příčnou rychlost ~−22 mm/s při
0,46 rad/s v obou směrech otáčení (lidar ho nemá). Kalibrace ho odečítá jako člen b·|ω|, příčina zatím
není známá.

### 10.6 Vibrace a závislost na rychlosti

![](./docs/otos_vibrace.png)

| rychlost jízdy rovně [m/s] | stání | 0,05–0,15 | 0,15–0,30 | 0,30–0,45 | 0,45–0,55 |
|---|---|---|---|---|---|
| RMSE OTOS vx / vy [mm/s] | 4 / 3 | 9 / 9 | 14 / 19 | 23 / 38 | 31 / 29 |
| relativně k rychlosti | – | ~9 % | ~7 % | ~8 % | ~6 % |
| σ zrychlení IMU v OTOS [m/s²] | 0,07 | 0,18 | 0,37 | 0,68 | 0,94 |

- Chyba roste s rychlostí spolu s vibracemi podvozku (13× víc). IMU stanice v souběžném záznamu: σ
  zrychlení 0,3 → 3,6 m/s² mezi 0,1 a 0,5 m/s.
- Mechanismus: válečky mecanum kol se odvalují s rázy a podvozek se rozkmitá. OTOS je jen 10–27 mm nad
  podlahou, takže 1 mm změny výšky je ~10 % měřítka – kmitání výšky a náklonu se promítá přímo do rychlosti.
- Ve spektru chyby je špička ~3,9 Hz nezávislá na rychlosti (spíš rezonance držáku nebo rámu [odhad])
  a velká složka pod 1 Hz (pomalé změny výšky a měřítka), proto průměrování pomáhá málo.

### 10.7 Srovnání A × B

Oba senzory proti stejné referenci (žádaná rychlost z PLC), podle druhu pohybu:

![](./docs/srovnani_ab.png)

| | A: MTF-01P | B: OTOS | poměr A/B |
|---|---|---|---|
| vpřed / vzad – RMSE vx | 110 mm/s (22 % rychlosti) | **37 mm/s (7 %)** | 3,0× |
| bokem – RMSE vy | 241 mm/s (46 %) | **45 mm/s (9 %)** | 5,4× |
| otáčení – RMSE vy | 45 mm/s | 31 mm/s | 1,5× |
| stání – RMSE vx / vy | 7 / 5 mm/s | 4 / 4 mm/s | – |
| výpadky při \|v\| > 0,2 m/s | 15 % vpřed, 45 % bokem | **0 %** | – |
| konec dráhy od startu | 0,77 m (ale bokem ujede jen ~50 %) | 1,04 m (délka dráhy +0,6 %) | – |

Čísla OTOS jsou tu vyšší než proti enkodérům (kap. 10.5), protože žádaná rychlost nezahrnuje zpoždění
a dynamiku pohonů. OTOS má **3–5× menší chybu a žádné výpadky** – potvrzuje závěr z principu (kap. 9):
nízký senzor s vlastním osvětlením a IMU je robustnější.

### 10.8 Závěry a další kroky

1. **OTOS dává na AGV použitelnou rychlost:** po kalibraci 17 / 21 mm/s proti enkodérům, průměrná
   odchylka 7 % (medián 5,6 %), 74 % vzorků v ±10 %, zpoždění ~16–20 ms, bez jediného výpadku.
2. **MTF-01P při plné rychlosti ztrácí sledování** (15 % vzorků vpřed, 45 % bokem) – pro AGV v této podobě nevhodný.
3. **Rezervy OTOS jsou známé a řešitelné:** vibrace mecanum kol, kalibrace měřítka na povrch (9–11 %),
   systematický posun při otáčení na místě.

Další kroky:
- tužší nebo tlumené uložení senzoru (např. pružné vedení s kolečkem po podlaze, které drží výšku);
- kalibrace měřítka OTOS na cílové podlahy, případně v pásmech rychlosti, a **ověření kalibrace na jiném
  záznamu** (zatím fit a vyhodnocení na téže jízdě);
- vyjasnit příčný posun při otáčení na místě;
- externí gyro / fúze pro natočení, aby se dala počítat i poloha;
- test na diferenciálním podvozku s plnými koly (menší vibrace);
- společný záznam A i B s enkodéry ve stejné jízdě.

## 11. Známá omezení

- **MTF-01P:** trajektorie v `estimator.py` nemá korekci natočení (Vx/Vy se integrují v souřadnicích
  senzoru); minimální výška optického flow ~80 mm, dálkoměr 2 cm – 8 m; ZUPT práh je kompromis mezi
  citlivostí na pomalý pohyb a stabilitou nuly – při změně povrchu nebo osvětlení přeověřit.
- **OTOS:** výška je pevná (10–27 mm) – změna výšky o 1 mm mění měřítko o ~10 %, citlivost na prahy,
  opotřebení kol a vibrace; max. 2,5 m/s; σ v paketu jsou statistiky vnitřního filtru, ne ověřená chyba;
  poloha a rychlost jsou v rámci senzoru při posledním resetu.

## 12. Řešení problémů

| Příznak | Příčina | Řešení |
|---|---|---|
| Ve Wiresharku nechodí žádné pakety | služby neběží, nebo `eth0` nemá IP | `systemctl status of-forward otos-forward`; `ip -br addr show eth0` (statická IP, kap. 5) |
| Chodí jen port 12347 (OTOS), 12346 ne | MTF-01P neposílá data na UART | zapojení TX/RX (kap. 2), `ls -l /dev/serial0` → `ttyAMA0`; služba sama data nevytváří |
| `/dev/ttyAMA0` neexistuje (RPi 4) | UART vypnutý nebo obsazený Bluetoothem | `enable_uart=1` a `dtoverlay=disable-bt` v `/boot/firmware/config.txt`, vypnout sériovou konzoli, reboot |
| `i2cdetect -y 1` neukáže `17` | I2C vypnuté nebo špatné zapojení OTOS | `raspi-config nonint do_i2c 0`, piny 1/3/5/6 |
| OTOS hlásí náklon (status bit 0) | IMU se nekalibrovala v klidu | zastavit AGV, v `otos_view.py` tlačítko Kalibrace IMU |
| OTOS jen ~90 Hz | I2C na 100 kHz | `dtparam=i2c_arm_baudrate=400000`, reboot |
| `PermissionError` na `/dev/ttyAMA0` / port je obsazený | uživatel není v `dialout`, nebo UART drží `of-forward` | `sudo usermod -aG dialout $USER`; `sudo systemctl stop of-forward` |
| Nástroj MTF-01P trvale „KALIBRACE 0 %“ | `dist_ok`/`flow_ok` nikdy `True` | zkontrolovat syrové hodnoty v textovém panelu (kap. 7) |
| Po restartu se opět spustí kalibrace MTF-01P | jiný adresář / jiná cesta `--calib-file` | `calibration.json` musí být vedle skriptů, případně `--calib-file` stejně v obou nástrojích |
| `ModuleNotFoundError: numpy` u `sensor_node.py` | na Lite systému chybí balíčky | `sudo apt install python3-numpy python3-matplotlib` |
| Telnet: `Unable to connect` | telnet není nainstalovaný (výchozí stav) | použít SSH, nebo `sudo bash scripts/setup_telnet.sh` (kap. 5) |
| Telnet se připojí a hned spadne | wrapper `mtf-telnet-autologin` selhal (např. chybí účet `mtfop`) | `sudo journalctl -u 'telnet@*' -n 50`, znovu `scripts/setup_telnet.sh` |

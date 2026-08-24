# Arhitectura v2 — control în cascadă, șasiu mecanum

## Ce s-a mutat unde

```
┌─ JETSON NANO ────────────────────────────────────────────┐
│  mpc_node        stare 6, intrări 3, Ts = 0.1 s          │
│      │ /cmd_vel (Twist)                                  │
│  esp32_bridge    cinematică inversă → 4 viteze de roată  │
│      │ USB serial, COBS + CRC16, 100 Hz                  │
│  (opțional) sllidar → SLAM                               │
└──────┼───────────────────────────────────────────────────┘
       │
┌─ ESP32 ─────────────────────────────────────────────────┐
│  PID de viteză ×4, 50 Hz, encodere prin PCNT            │
│  ieșire: puls servo 1050–1950 µs către 4× goBILDA 15A   │
│  Pinpoint pe I2C @100 kHz → pose + twist                │
│  watchdog: 200 ms fără comandă → oprire                 │
└─────────────────────────────────────────────────────────┘
```

Consecința cea mai plăcută: **Jetson-ul nu mai atinge GPIO sau I2C deloc.**
Tot ce a fost dureros în planul anterior — `jetson-io`, cei doi pini PWM
hardware, `Jetson.GPIO` în container, `--privileged`, mount-urile de `/sys` —
dispare. Containerul are nevoie doar de două dispozitive USB-serial.

## Decizia: Pinpoint pe ESP32, nu pe Jetson

Recomandarea e clară, iar argumentul decisiv nu e cel evident.

**Alinierea în timp.** Vrei ca pose-ul și vitezele roților să fie eșantionate
și marcate temporal în același ceas, în același pachet. Dacă Pinpoint-ul merge
pe I2C-ul Jetson-ului iar datele de la roți vin pe serial, ai două fluxuri
asincrone cu latență relativă necunoscută, prin userspace Linux fără garanții
de timp real, într-un container Docker. Pentru bucla exterioară a unui control
în cascadă asta produce erori de estimare subtile și greu de depanat.

Argumente secundare, toate în aceeași direcție:

- Configurația Pinpoint (rezoluție encodere, offset-uri poduri, direcții) **se
  pierde la fiecare ciclu de alimentare** și trebuie retrimisă la boot. ESP32-ul
  e proprietarul natural al acestui ciclu de viață. Din Linux ar trebui să
  tratezi cazul în care containerul repornește dar Pinpoint-ul nu.
- Există **bibliotecă Arduino oficială goBILDA**. Pe ESP32 e drop-in. Pe Jetson
  ar însemna să scrii un driver Python peste harta de registre, cu CRC8.
- Pinpoint e testat doar până la **100 kHz** I2C. ESP32 face asta determinist;
  I2C-ul Tegra dintr-un container adaugă variabile fără să câștigi nimic.
- I2C nu e gândit pentru trasee lungi. Pinpoint-ul stă lângă roțile moarte,
  probabil mai aproape de ESP32.

Contraargumentul — „dacă pică ESP32-ul pierd și odometria" — nu ține: dacă pică
ESP32-ul ai pierdut controlul motoarelor, deci robotul trebuie oprit oricum.

## Ce s-a schimbat în MPC

Vechiul model avea intrări la nivel de **forță**, pentru că MPC-ul comanda
direct puterea motoarelor. Acum ESP32-ul închide bucla de viteză, deci planta
văzută de MPC e la nivel de **viteză**:

```
x'  = vx·cos(θ) − vy·sin(θ)
y'  = vx·sin(θ) + vy·cos(θ)
θ'  = ωz
vx' = (vx_cmd − vx) / τ_v      ← lag de ordinul 1 al PID-ului
vy' = (vy_cmd − vy) / τ_v
ωz' = (ωz_cmd − ωz) / τ_ω
```

Tot 6 stări, dar 3 intrări în loc de 2, iar `vy` e acum independent — șasiul e
holonom.

**De ce 3 variabile de decizie și nu 4.** Mecanum are 4 roți pentru 3 grade de
libertate. Dacă ai lua vitezele roților ca variabile, solverul ar avea o
direcție în plus în spațiul nul — cea care corespunde patinării rolelor una
împotriva alteia. Ar găsi soluții bune în cost dar neexecutabile. Așa că
optimizăm twist-ul și impunem limitele roților ca 4 constrângeri liniare.

Din același motiv **nu** se pun margini separate pe `vx`, `vy`, `ωz`: o
combinație de înainte + strafe + rotație saturează o roată mult înainte ca
oricare componentă luată separat să-și atingă maximul.

### Bugetul de calcul

| | variabile | buget |
|---|---|---|
| vechi: Ts=0.25, N=4 | 36 | 250 ms |
| **nou: Ts=0.1, N=10** | **90** | **100 ms** |
| Ts=0.05, N=15 | 135 | 50 ms |

Am pus Ts=0.1 ca implicit. E de 2.5× mai multe variabile cu 2.5× mai puțin timp
decât înainte, pe un A57 — adică exact zona în care trebuie măsurat, nu
presupus. Nodul loghează timpul de solve și avertizează la depășire.

Dacă nu se încadrează, ordinea corectă a soluțiilor: scade `N` la 6–8; dacă tot
nu ajunge, treci pe **LTV-MPC**. Pentru un șasiu holonom asta e neobișnuit de
curat — planifici în cadru global, unde dinamica poziției devine *liniară*
(`ẋ = vx_w`), și folosești `θ_ref(k)`, cunoscut dinainte, pentru rotația din
constrângerile de roată. Problema devine un QP pe care OSQP îl rezolvă în ~1 ms.

## Driverele: goBILDA 1x15A — implicații

Curentul e în regulă: 15 A continuu / 30 A vârf per canal, față de 9.2 A stall
per motor. Bine dimensionat. Ce contează e **interfața**.

Nu sunt drivere PWM+DIR. Au interfață de ESC de radiocomandă — un singur fir de
semnal, puls de servo: 1050 µs plin înapoi, 1500 µs neutru, 1950 µs plin
înainte. Firmware-ul a fost rescris pentru asta. Trei consecințe:

**1. Rata buclei interioare scade la 50 Hz.** Cadrul RC standard e 20 ms, deci
degeaba rulezi PID-ul la 200 Hz dacă actuatorul acceptă o valoare nouă o dată
la 20 ms. Asta constrânge și cascada:

| interior | exterior | raport | |
|---|---|---|---|
| 50 Hz | 10 Hz (Ts=0.1) | 5× | acceptabil, minimul rezonabil |
| 50 Hz | 20 Hz (Ts=0.05) | 2.5× | prea aproape, buclele interacționează |

Deci `Ts = 0.1` rămâne — dar acum e fixat de actuator, nu de CPU-ul Nano-ului.
Nu are rost să optimizezi solverul ca să cobori sub atât.

Merită testat dacă plăcile acceptă cadre mai rapide (multe ESC-uri merg la
200–400 Hz). goBILDA nu documenteaza asta, deci e experiment: crește
`SERVO_FRAME_HZ`, verifică pe osciloscop că pulsul iese corect și că motorul
răspunde fără sacadare.

**2. Zona moartă în jurul neutrului.** Aproape toate ESC-urile de RC au una.
E exact problema `prag` din codul original, dar mutată în actuator. Se
compensează în feedforward, nu lăsând-o pe seama integratorului — altfel ai
întârziere și depășire la fiecare plecare din repaus.

Important: **măsoar-o pe fiecare placă separat** (`DEADBAND_US[]` în firmware).
Cu roata în aer, crește pulsul câte 5 µs de la 1500 și notează unde pornește
motorul. Dacă pui aceeași valoare peste tot, o roată va porni înaintea
celorlalte și robotul va devia la fiecare start.

**3. Neutru înseamnă coast, nu frână.** La watchdog robotul se oprește prin
frecare și alunecă puțin. Dacă ai nevoie de oprire fermă, e nevoie de altceva.

Două detalii practice: la alimentare controllerele trebuie să vadă neutru ~1 s
ca să se armeze (e în `setup()`), iar 4 motoare în stall simultan cer 36.8 A din
baterie — verifică bateria și secțiunea firelor, nu doar driverele.

### Efect secundar: cuantizarea encoderului

La 50 Hz fereastra de măsurare e scurtă:

| viteză | ticks/fereastră | cuantizare |
|---|---|---|
| 100% | 56 | 1.8% |
| 20% | 11 | 8.9% |
| 10% | 6 | 17.9% |

La viteze mici estimarea de viteză e zgomotoasă. Am pus un filtru trece-jos în
firmware. Dacă manevrele lente ies sacadate, soluția nu e mai mult filtru
(adaugă lag în bucla interioară) ci măsurarea perioadei între fronturi în loc
de numărarea ticks-urilor pe fereastră fixă.

## Ce am nevoie de la tine ca să merg mai departe

**1. `lx` și `ly`** — jumătate din ampatament și jumătate din ecartament, în
metri. Fără ele componenta de rotație a cinematicii e greșită. Sunt în
`config/robot.yaml` cu valori-placeholder și nodul te avertizează la pornire.

**2. Traiectoria de referință.** `Trajectory_data_8.mat` nu mai e validă din
două motive independente: a fost generată la Ts=0.25 s, și codifică o traiectorie
**nonholonomă**, unde θ era determinat de direcția vitezei. Pe mecanum
orientarea e un grad de libertate liber. Ai scriptul care a generat-o?

## De verificat pe robot (teste scurte)

**Frame-ul vitezei de la Pinpoint.** Documentația nu spune explicit dacă
`getVelX()` e în cadrul global sau al robotului. Test de două minute: rotește
robotul la 90°, strafe-uiește, vezi ce componentă se mișcă. Dacă e globală,
conversia se face în `esp32_bridge.publish()`.

**Heading nenormalizat.** Pinpoint numără continuu — 10 rotații înseamnă 3600°.
MPC-ul și conversia în quaternion se așteaptă la ceva mărginit. Normalizează în
firmware sau în punte.

**Configurația rolelor.** Am presupus mecanum în „X". Dacă robotul strafe-uiește
invers, inversează semnul coloanei `vy` din `MecanumKinematics.M`. Semnele sunt
verificate în cod pentru: înainte (toate egale), strafe stânga (FL/RR înapoi),
rotație CCW (stânga înapoi).

**τ_v și τ_w.** Dă o treaptă de viteză pe o roată, înregistrează
`/wheel_states`, citește timpul până la 63% din valoarea finală. Implicit e
0.15 s, ceea ce e o presupunere. Cu bucla interioară la 50 Hz și eventuala
rampă internă a controllerelor, valoarea reală poate fi mai mare — și intră
direct în modelul MPC-ului.

**Verificarea encoderului.** Rotește o roată exact o tură cu mâna și citește
contorul: trebuie ~538. Dacă dă ~134 sau ~2151, ai o confuzie de factor 4 între
CPR de bază și decodarea în cuadratură.

**Numele stabile ale porturilor.** Cu două dispozitive USB-serial, ordinea în
care primesc `ttyUSB0` și `ttyUSB1` se schimbă între reporniri. Fără regulile
udev din `udev/99-robot.rules` o să trimiți la un moment dat comenzi de motor
către lidar.

## Ce a dispărut din codul vechi

- `imu_publisher.py` / `imu_reader.py` — LSM6DSO nu mai există
- `motor_controller.py` — mutat pe ESP32
- `ekf_node.py` — Pinpoint face deja fuziunea, mai bine decât integrarea dublă
  a accelerometrului
- `script_msgs` / `MotorCommandObj` — înlocuit cu mesaje standard (`Twist`,
  `Odometry`, `JointState`)

**Despre rf2o:** e implicit oprit în launch. Merită spus limpede — rf2o e tot
odometrie (scan-matching), deci și el driftează. Nu e o referință absolută.
Fuzionarea lui cu Pinpoint înseamnă fuzionarea a două surse care driftează
amândouă, ceea ce câștigă mai puțin decât se așteaptă lumea. Pentru corecție
reală ai nevoie de `slam_toolbox` sau AMCL cu o hartă. Pinpoint-ul singur dă
~10 mm revenire la punctul de start conform manualului — pentru o traiectorie
de 10 secunde e mai mult decât suficient.

## Ordinea de aducere în funcțiune

1. Flash ESP32, robot pe suporți, roțile în aer.
2. Verifică sensul fiecărui encoder: rotește roata înainte cu mâna, contorul
   trebuie să crească.
3. Măsoară zona moartă a fiecărui controller (crește pulsul câte 5 µs de la
   1500) și pune valorile în `DEADBAND_US[]`.
4. Acordă PID-ul pe o singură roată. `kff ≈ (450 − deadband) / 32.6 ≈ 12.6`
   µs per rad/s; feedforward-ul face aproape tot lucrul într-un servo de viteză.
5. Verifică sensul fiecărui motor și al fiecărui encoder sub PID
   (`MOTOR_REVERSED[]`, `ENCODER_REVERSED[]`).
6. Configurează Pinpoint și parcurge pașii 6–13 din manualul goBILDA.
7. Pornește puntea pe Jetson, publică `/cmd_vel` manual cu `ros2 topic pub`,
   verifică fiecare direcție cu roțile încă în aer.
8. Robotul jos, verifică `/odom` împingându-l cu mâna.
9. Abia acum pornește MPC-ul.

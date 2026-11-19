# Strafer: documentația sistemului de control

**Data:** 19 noiembrie 2026
**Starea descrisă:** cea de la 12 noiembrie 2026, după testele pe jos. Între timp nu s-a schimbat nimic în cod.
**Codul:**
- `~/project_mpc` (git, ramura `main`, ultimul commit `f34e348`): MPC-ul, puntea ROS 2, lansarea și logurile;
- `~/Desktop/demonstratie/basic_for200hz/basic_for200hz.ino`: firmware-ul ESP32, cu `KVEL = 0.5`.

Rezultatele detaliate și istoria reglajelor sunt în `~/Desktop/demonstratie/rezumat_pidf_200hz.md`, la secțiunile 11, 13, 14 și 15.

---

## Cuprins

1. [Pe scurt](#1-pe-scurt)
2. [Hardware](#2-hardware)
3. [Arhitectura: cascada pe trei niveluri](#3-arhitectura-cascada-pe-trei-niveluri)
4. [Coordonate și cinematica mecanum](#4-coordonate-și-cinematica-mecanum)
5. [Nivelul 1: MPC pe Jetson](#5-nivelul-1-mpc-pe-jetson)
6. [Nivelul 2: corecția PD de poziție pe ESP32](#6-nivelul-2-corecția-pd-de-poziție-pe-esp32)
7. [Nivelul 3: PIDF de turație pe fiecare roată](#7-nivelul-3-pidf-de-turație-pe-fiecare-roată)
8. [Legătura Jetson ↔ ESP32](#8-legătura-jetson--esp32)
9. [Siguranța](#9-siguranța)
10. [Tabelul tuturor parametrilor](#10-tabelul-tuturor-parametrilor)
11. [Rezultate măsurate](#11-rezultate-măsurate)
12. [Cum se rulează](#12-cum-se-rulează)
13. [Limitări cunoscute și pașii următori](#13-limitări-cunoscute-și-pașii-următori)

---

## 1. Pe scurt

- **Robotul:** goBILDA Strafer, cu șasiu mecanum, deci holonom. Comanda e în cascadă, pe trei niveluri:
  - **MPC** pe Jetson Nano, la 10 Hz;
  - **corecție PD de poziție** pe ESP32, la 200 Hz;
  - **PIDF de turație** pe fiecare roată, la 200 Hz.
- **MPC-ul nu trimite viteze, ci un plan:** 10 puncte la 0,1 s distanță, fiecare cu poziție, unghi și viteză. ESP32 interpolează planul după ceasul lui, deci întârzierea de pe USB nu intră în buclele rapide.
- **Precizia pe jos, prin MPC:** elipsă de 120 × 70 cm sau 160 × 90 cm, la 30 cm/s, și cu rotire de 360°. Robotul rămâne la **0,25–0,35 cm** în medie și **~1 cm** maxim de punctul de pe traseu, iar față de forma elipsei la **≤ 0,3 cm**. Se oprește la **< 1 mm** de start.
- **Limita actuală:** la 50 cm/s cu rotire, roțile ajung la 214 RPM, aproape de plafonul de putere (~217 RPM la 60%).

---

## 2. Hardware

| Componentă | Ce e | Ce face în control |
|---|---|---|
| Jetson Nano, modul eMMC (p3448-0002), L4T R32.7.6 | Calculatorul principal | Rulează MPC-ul și puntea ROS 2 (Humble), în Docker (`jetson-ros-env`) |
| ESP32 DevKit V1, cu convertor CP2102 | Microcontrolerul | Rulează buclele de 200 Hz, citește Pinpoint-ul și encoderele, generează semnalul pentru drivere |
| 4 × motor goBILDA 5203 (19,2:1) | Motoarele | Au encoder în cuadratură: 537,7 impulsuri pe tura roții (×4) |
| 4 × driver goBILDA 1×15A | Driverele | Primesc impuls de servo: 1050–1950 µs, cu neutrul la 1500 µs, generat cu MCPWM la 200 Hz |
| Roți mecanum de 104 mm | Roțile | 1 cm/s înseamnă 1,836 RPM |
| goBILDA Pinpoint, cu 2 poduri de 4 bare și IMU | Odometria | Dă poziția și viteza în cadrul terenului; se citește pe I²C la 100 kHz și 50 Hz |

Porturile Jetson-ului:
- portul USB-C de date merge doar în modul device și nu dă curent;
- portul USB 3.0 are stickul de sistem;
- portul USB 2.0 are un hub, cu ESP32-ul și adaptorul Wi-Fi.

---

## 3. Arhitectura: cascada pe trei niveluri

```
 ┌──────────────────────── JETSON NANO (Docker, ROS 2 Humble) ───────────────────────┐
 │                                                                                   │
 │  referința r(t)        ┌──────────────────────────┐   /mpc/plan (10 Hz)          │
 │  elipsă / cerc /  ───► │  mpc_node                │ ─────────────────────┐       │
 │  linie / „stai”        │  QP liniar, qpOASES      │                      │       │
 │                        │  Ts = 0,1 s, N = 20      │ ◄── /odom (50 Hz) ─┐ │       │
 │                        └──────────────────────────┘                    │ │       │
 │                                                     ┌──────────────────┴─▼─────┐ │
 │                                                     │  esp32_bridge            │ │
 │                                                     │  ceasul ESP32, cadre     │ │
 │                                                     │  COBS + CRC16            │ │
 │                                                     └──────────┬───────▲───────┘ │
 └────────────────────────────────────────────────────────────────┼───────┼─────────┘
                                         USB serial, 115200 baud │ PLAN   │ TELE 50 Hz
 ┌──────────────────────────────── ESP32 (basic_for200hz.ino) ────▼───────┴─────────┐
 │                                                                                   │
 │   interpolarea planului după ceasul ESP32 ──► r_p(t), r_v(t)                      │
 │                                                                                   │
 │   ┌──────────────────────────┐   n_cmd    ┌──────────────────────────┐  P [%]     │
 │   │ corecția PD de poziție   │ ─────────► │ PIDF de turație × 4      │ ─────────► │ drivere
 │   │ 200 Hz, după Pinpoint    │  (RPM)     │ 200 Hz, rampă + FF + PI  │ 1050–1950  │ → motoare
 │   └────────────▲─────────────┘            └────────────▲─────────────┘   µs       │
 │                │ x, y, θ, v (50 Hz, nucleul 0)          │ turații (4 fronturi)    │
 │           Pinpoint (I²C)                          encodere (întreruperi)          │
 └───────────────────────────────────────────────────────────────────────────────────┘
```

| Nivel | Unde | Frecvență | Intrare (referința) | Ieșire (comanda u) | Măsurare (y) |
|---|---|---|---|---|---|
| 1. MPC | Jetson | 10 Hz, orizont 2 s | traseul r(t): x, y, θ, vx, vy, ω | plan: 10 puncte de (x, y, θ, vx, vy, ω) | `/odom`, adică x, y, θ, vx, vy, ω |
| 2. PD de poziție | ESP32 | 200 Hz; poziția nouă vine la 50 Hz | punctul din plan la momentul t | turațiile cerute celor 4 roți (RPM) | Pinpoint: x, y, θ, vx, vy, ω |
| 3. PIDF de turație | ESP32 | 200 Hz | turația cerută fiecărei roți | puterea P (%), transformată în impuls | turația din encoder |

**De ce trei niveluri, adică „varianta B”:**
- **MPC-ul** se ocupă de ce nu poate face ESP32-ul. Se uită 2 s înainte, respectă limitele roților, ale vitezei și ale accelerării și readuce robotul pe traseu după o abatere.
- **PD-ul de pe ESP32** ține robotul pe planul MPC-ului la 200 Hz, cu poziția Pinpoint luată direct. Pe calea asta nu există latență de USB și nici Linux, care nu e sistem în timp real.
- **PIDF-ul** face ca fiecare roată să meargă cu turația cerută, oricare ar fi sarcina, frecarea sau tensiunea bateriei.

Două alegeri împiedică MPC-ul și PD-ul să corecteze amândouă aceeași eroare, adică să o corecteze de două ori:
1. **MPC-ul pornește fiecare plan din starea prezisă de planul anterior,** nu din cea măsurată. Detaliile sunt la 5.6. Abaterile mici le corectează numai PD-ul.
2. **PD-ul are câștig moderat și e saturat:** cel mult 10 cm/s pe fiecare axă și 15°/s pe unghi.

---

## 4. Coordonate și cinematica mecanum

**Cadrul terenului:** originea e locul de start, iar comanda `stream r` o pune pe 0.
- x e înainte, y spre stânga, iar θ crește în sens antiorar.
- MPC-ul lucrează în m și rad. Firmware-ul lucrează în cm și grade.

**Cadrul robotului:** viteza robotului se obține prin rotirea vitezei din cadrul terenului cu −θ:

$$
\begin{bmatrix} v_{bx} \\ v_{by} \end{bmatrix} =
\begin{bmatrix} \cos\theta & \sin\theta \\ -\sin\theta & \cos\theta \end{bmatrix}
\begin{bmatrix} v_x \\ v_y \end{bmatrix}
$$

**Turațiile roților** se calculează în `wheelSpeeds()` din firmware și în `wheel_rpm()` din `mpc_core.py`. Ordinea roților e M1 față-stânga, M2 spate-stânga, M3 spate-dreapta, M4 față-dreapta. Semnul + înseamnă că roata împinge robotul înainte. În unitățile firmware-ului (cm/s, °/s):

$$
\begin{aligned}
n_1 &= k_c\,(s_f v_{bx} - s_l v_{by}) - k_r\,\omega \\
n_2 &= k_c\,(s_f v_{bx} + s_l v_{by}) - k_r\,\omega \\
n_3 &= k_c\,(s_f v_{bx} - s_l v_{by}) + k_r\,\omega \\
n_4 &= k_c\,(s_f v_{bx} + s_l v_{by}) + k_r\,\omega
\end{aligned}
$$

| Constantă | Valoare | De unde vine |
|---|---|---|
| $k_c$ | 60 / (π · 10,4) = **1,836 RPM pe cm/s** | roata de 104 mm |
| $s_f$ (`FWD_SCALE`) | **1,009** | pe 80 cm înainte, robotul a parcurs 79,1–79,4 cm |
| $s_l$ (`LAT_SCALE`) | **1,09** | lateral, pe 80 cm, a parcurs 72,0–73,8 cm, pentru că rolele alunecă |
| $k_r$ (`ROT_RPM_PER_DEGS`) | **1,239 RPM pe °/s** | cu 1,0, o rotire de 90° ieșea doar 72,6° |

În unități SI, MPC-ul folosește aceleași relații: $C_F = 185{,}3$ RPM pe m/s, $C_L = 200{,}2$ RPM pe m/s, $C_R = 71{,}0$ RPM pe rad/s, iar semnele pe roți sunt $\sigma_{lat} = [-1, +1, -1, +1]$ și $\sigma_{rot} = [-1, -1, +1, +1]$:

$$
n_i = C_F\, v_{bx} + \sigma_{lat,i}\, C_L\, v_{by} + \sigma_{rot,i}\, C_R\, \omega
$$

Sunt 4 roți pentru 3 grade de libertate. Ca să nu apară combinații în care roțile „se luptă” între ele, ceea ce înseamnă patinare, nicăieri nu se comandă roțile separat. Se comandă doar viteza robotului $(v_x, v_y, \omega)$, iar roțile rezultă din formula de mai sus.

---

## 5. Nivelul 1: MPC pe Jetson

Codul e în `ros2_ws/src/mpc_controller/mpc_controller/mpc_core.py` (problema QP și traseele) și în `mpc_node.py` (nodul ROS).

### 5.1 Semnalele

| | Ce este | Mărimi |
|---|---|---|
| **Starea x** | pe fiecare axă j ∈ {x, y, θ}: poziția $p_j$ și viteza $v_j$, în cadrul terenului | 6 stări: $x, y, \theta, v_x, v_y, \omega$ |
| **Comanda u** | accelerațiile pe pas, constante pe durata pasului: $a_x, a_y, \alpha$ | 3 pe pas, deci **3N = 60 de variabile** |
| **Ieșirea y** (ce trimite) | planul: primele `n_send` = 10 puncte ale traiectoriei prezise $(x, y, \theta, v_x, v_y, \omega)_{k=0..9}$, pe `/mpc/plan` | 10 × 6 numere |
| **Măsurarea** | `/odom`, de la Pinpoint prin ESP32 și punte, cu ~50 de cadre pe secundă | x, y, θ (cu unghiul făcut continuu), $v_x, v_y, \omega$ |
| **Referința r** | traseul dorit, eșantionat la $\tau + k T_s$ pentru k = 0..N | $(x, y, \theta, v_x, v_y, \omega)$ |

### 5.2 Modelul

Șasiul e holonom și MPC-ul planifică în cadrul terenului. Pe fiecare axă, modelul e un **dublu integrator** cu accelerația constantă pe pas, discretizat exact:

$$
\begin{aligned}
v_j[k+1] &= v_j[k] + a_j[k]\,T_s \\
p_j[k+1] &= p_j[k] + v_j[k]\,T_s + \tfrac{1}{2} a_j[k]\,T_s^2
\end{aligned}
\qquad j \in \{x, y, \theta\},\; T_s = 0{,}1\ \text{s}
$$

- **Modelul e liniar, iar axele sunt independente.** Singura legătură dintre ele apare în limitele roților (5.4).
- **Dinamica roților și a PIDF-ului nu intră în model.** Ea e mult mai rapidă decât Ts: roata ajunge la 90% din turația cerută în 150–200 ms pe jos, iar rampa e de 300 RPM/s. Limita de accelerare din MPC o ia în calcul.

**Forma condensată.** Pozițiile și vitezele se exprimă direct din accelerații, iar variabilele de decizie sunt numai accelerațiile:

$$
\mathbf{p}_j = p_j[0]\,\mathbf{1} + v_j[0]\,\mathbf{t} + G_p\,\mathbf{a}_j, \qquad
\mathbf{v}_j = v_j[0]\,\mathbf{1} + G_v\,\mathbf{a}_j
$$

unde $\mathbf{t} = [T_s, 2T_s, \dots, N T_s]^T$, iar pentru k = 1..N și i = 0..N−1:

$$
G_v[k,i] = \begin{cases} T_s & i < k \\ 0 & \text{altfel} \end{cases}, \qquad
G_p[k,i] = \begin{cases} T_s^2\,(k - i - \tfrac12) & i < k \\ 0 & \text{altfel} \end{cases}
$$

### 5.3 Funcția obiectiv

$$
\boxed{
J = \sum_{j \in \{x,y,\theta\}} \left[
\sum_{k=1}^{N} w_k \Big( q_{p,j}\,\big(p_j[k] - r_{p,j}[k]\big)^2 + q_{v,j}\,\big(v_j[k] - r_{v,j}[k]\big)^2 \Big)
+ \sum_{k=0}^{N-1} \Big( r_{a,j}\, a_j[k]^2 + r_{\Delta,j}\,\big(a_j[k] - a_j[k-1]\big)^2 \Big)
\right]}
$$

- **$w_k$:** $w_k = 1$ pentru k < N, iar pe ultimul pas $w_N = 5$ (`terminal`). Eroarea de la capătul orizontului contează de 5 ori mai mult.
- **$a_j[-1]$:** e accelerația pe care planul anterior o prevedea pentru pasul de acum. Așa, termenul de jerk penalizează și saltul de la un plan la altul, nu doar schimbările din interiorul planului.
- **Unitățile:** SI (m, m/s, m/s², rad).

| Pondere | x | y | θ | Ce penalizează |
|---|---|---|---|---|
| $q_p$ (`q_pos`) | 40 | 40 | 10 | eroarea de poziție față de traseu |
| $q_v$ (`q_vel`) | 1 | 1 | 0,3 | eroarea de viteză față de traseu |
| $r_a$ (`r_acc`) | 0,05 | 0,05 | 0,01 | accelerația, adică efortul |
| $r_\Delta$ (`r_jerk`) | 0,2 | 0,2 | 0,05 | variația accelerației, ca mișcarea să fie lină |
| $w_N$ (`terminal`) | 5 | 5 | 5 | ponderea ultimului pas din orizont |

Problema e un QP: $\min_z \tfrac12 z^T H z + g^T z$, cu $z = [\mathbf{a}_x; \mathbf{a}_y; \boldsymbol{\alpha}] \in \mathbb{R}^{60}$.
- **H** e constantă, se calculează o singură dată și e bloc-diagonală, cu un bloc de 20 × 20 pe fiecare axă.
- **g** depinde de starea de pornire, de referință și de planul anterior.

### 5.4 Constrângerile

Constrângerile de viteză și de roți se aplică pentru k = 1..N. Sunt 7N = 140 de rânduri, plus limitele variabilelor:

| Constrângere | Formula | Limita |
|---|---|---|
| Accelerarea liniară | $\lvert a_x[k] \rvert,\ \lvert a_y[k] \rvert \le a_{max}$ | **1,5 m/s²** pe axă; rampa roților, de 300 RPM/s, înseamnă ~1,6 m/s² |
| Accelerarea unghiulară | $\lvert \alpha[k] \rvert \le \alpha_{max}$ | **4 rad/s²** |
| Viteza liniară | $\lvert v_x[k] \rvert,\ \lvert v_y[k] \rvert \le v_{max}$ | **0,6 m/s** pe axă |
| Viteza unghiulară | $\lvert \omega[k] \rvert \le \omega_{max}$ | **2,5 rad/s** |
| **Turația fiecărei roți** | $\lvert n_i[k] \rvert \le n_{max}$, i = 1..4 | **190 RPM** |

**Turația roților depinde de unghi,** pentru că face trecerea în cadrul robotului. Ca problema să rămână liniară, θ[k] pe orizont **se ia din soluția de la pasul trecut**, mutată cu un pas. La primul pas se ia din măsurare. Constrângerea devine liniară în $v_x, v_y, \omega$:

$$
n_i[k] = \underbrace{(C_F\cos\hat\theta_k - \sigma_{lat,i} C_L \sin\hat\theta_k)}_{c_{x,i,k}}\, v_x[k]
+ \underbrace{(C_F\sin\hat\theta_k + \sigma_{lat,i} C_L \cos\hat\theta_k)}_{c_{y,i,k}}\, v_y[k]
+ \sigma_{rot,i}\, C_R\, \omega[k]
$$

Rezultatul e un **MPC liniar variabil în timp (LTV-MPC)**.

**Cum s-a ales $n_{max} = 190$ RPM.** La 60% putere (`MAX_POWER`), roata ajunge la ~217 RPM. Cei ~27 RPM rămași sunt rezerva pentru corecția PD de pe ESP32. În cazul cel mai rău, adică amândouă axele și rotirea la limită, corecția poate cere până la ~57 RPM. Rezerva acoperă deci corecțiile obișnuite, nu cazul extrem. La 50 cm/s cu rotire s-a ajuns la 214 RPM măsurat (secțiunea 11).

### 5.5 Solverul

- **Solverul:** qpOASES (active set, dens), prin `casadi.conic`. Ca alternativă se poate folosi OSQP (`solver: osqp`).
- **Pornirea la cald (warm start):** soluția anterioară, mutată cu un pas.
- **Dacă QP-ul complet eșuează,** se rezolvă un QP de rezervă, numai cu limitele de accelerare. Acesta are mereu soluție. Dacă eșuează și el, nu se trimite plan, iar ESP32 se oprește singur după 300 ms.
- **Timpul de calcul pe Jetson:** **11 ms** la mediană și cel mult 46 ms, din bugetul de 100 ms.

### 5.6 De unde pornește fiecare plan (`init_from_plan`)

La fiecare pas, la momentul $t$ al ultimei măsurători:

$$
x_0 = \begin{cases}
\hat x_{\text{plan anterior}}(t) & \text{dacă } \lVert \hat p - p_{mas} \rVert < 5\ \text{cm și } \lvert \hat\theta - \theta_{mas} \rvert < 0{,}15\ \text{rad} \\
x_{mas}(t) & \text{altfel; se resetează și pornirea la cald}
\end{cases}
$$

**De ce:** abaterile mici le corectează PD-ul de pe ESP32. Dacă MPC-ul ar porni din măsurare, eroarea ESP32-ului ar deveni la fiecare pas noul punct de plecare și nu ar mai fi corectată de nimeni. În simulare, asta dădea 1,5 cm de eroare în loc de 0,2 cm. Logurile numesc „porniri din măsurare” cazurile în care MPC-ul a pornit din măsurare, iar la toate rulările reușite au fost **0**.

Structura e cea a unui **tube MPC**: MPC-ul nominal planifică, iar PD-ul rapid ține robotul aproape de plan.

### 5.7 Traseele de referință

Toate traseele se dau față de locul de start și sunt parcurse cu un **profil trapezoidal pe lungimea drumului** s(t): accelerare cu `acc` = 60 cm/s², mers cu `v`, apoi frânare.

| Traseu | Parametri (`traj_args`) | Forma |
|---|---|---|
| `elipsa` | `[a, b, ture, mod]` (cm) | $x = a\sin t,\ y = b(1-\cos t)$; pornește din punctul de jos, spre înainte |
| `cerc` | `[r, ture, mod]` | elipsa cu a = b = r |
| `linie` | `[dx, dy, du]` | linie dreaptă; rotirea du intră în lungime ca un arc cu raza de 20 cm |
| `tine` | `[0]` | stă pe loc |

`mod` 0 înseamnă că fața rămâne fixă. `mod` 1 înseamnă că fața urmează direcția de mers: $\theta = \operatorname{atan2}(b\sin t,\ a\cos t)$, cu unghiul făcut continuu.

Desfășurarea unei rulări:
1. **1 s pe loc** (`start_delay`);
2. **traseul;**
3. **1,5 s pe poziția de final** (`settle`).

La final nodul se închide, iar împreună cu el se închide toată lansarea.

---

## 6. Nivelul 2: corecția PD de poziție pe ESP32

Codul e în `trackStep()` și `streamStep()` din `basic_for200hz.ino`. Bucla rulează la 200 Hz, pe nucleul 1.

### 6.1 Semnalele

| | Ce este |
|---|---|
| **Referința r(t)** | punctul din planul MPC la momentul de acum, interpolat după **ceasul ESP32**: $r_p = (x, y, \theta)$ și $r_v = (v_x, v_y, \omega)$ |
| **Măsurarea y** | poziția și viteza de la Pinpoint, în cadrul terenului, mutate în timp pentru întârziere (6.3) |
| **Comanda u** | turațiile cerute celor 4 roți, $n_{cmd,i}$ (RPM), trimise la nivelul 3 |

**Interpolarea planului.** Cu $u = (t - t_0)/\Delta t$, $j = \lfloor u \rfloor$ și $\lambda = u - j$:

$$
r(t) = (1-\lambda)\,P_j + \lambda\,P_{j+1}
$$

- Planurile vin la 10 Hz, dar fiecare acoperă 1 s (10 puncte). Robotul are deci mereu o țintă, chiar dacă un plan întârzie.
- După ultimul punct, ținta rămâne pe poziția acestuia, cu viteza 0.

### 6.2 Legea de comandă

Eroarea, în cadrul terenului:

$$
e_x = r_x - \hat x, \qquad e_y = r_y - \hat y, \qquad e_\theta = \operatorname{wrap}_{180}(r_\theta - \hat\theta)
$$

Corecția, adică un P pe poziție plus un D pe diferența de viteză, saturată:

$$
\begin{aligned}
c_x &= \operatorname{sat}_{\pm 10\ \text{cm/s}}\big( K_{pos}\, e_x + K_{vel}\,(r_{v_x} - \hat v_x) \big) \\
c_y &= \operatorname{sat}_{\pm 10\ \text{cm/s}}\big( K_{pos}\, e_y + K_{vel}\,(r_{v_y} - \hat v_y) \big) \\
c_\omega &= \operatorname{sat}_{\pm 15\ °/\text{s}}\big( K_{head}\, e_\theta + K_{wvel}\,(r_\omega - \hat\omega) \big)
\end{aligned}
$$

Turațiile cerute roților sunt partea din plan (feedforward) plus corecția, amândouă trecute în cadrul robotului după **unghiul măsurat** $\hat\theta$:

$$
n_{cmd,i} = W_i\big(R(\hat\theta)^T r_v,\ r_\omega\big) + W_i\big(R(\hat\theta)^T c_{xy},\ c_\omega\big)
$$

- **$W$:** cinematica mecanum din secțiunea 4.
- **Partea din plan:** o roată care ar trebui să meargă cu mai puțin de 10% din viteza celei mai rapide este oprită (`PLAN_ZERO`), pentru diagonale.
- **Pe poziția de final:** sub 0,3 cm și 0,3° nu se mai corectează (zona moartă), ca robotul să nu „tremure” pe loc.

Dacă se neglijează saturația și dinamica roților, bucla de poziție se comportă ca un sistem de ordinul 1. Eroarea scade cu o constantă de timp $1/K_{pos} = 125$ ms, adică o bandă de ~1,3 Hz, de ~13 ori sub cei 200 Hz ai buclei și de ~8 ori peste cei 10 Hz ai MPC-ului.

### 6.3 Compensarea întârzierii poziției

O citire Pinpoint durează ~6–7 ms pe I²C, mai mult decât ciclul de 5 ms. De aceea o face un task separat, pe nucleul 0, la 50 Hz. Poziția ajunge în buclă cu o întârziere de până la ~25 ms. La 50 cm/s, asta producea ~0,9 cm de eroare constantă. Corecția mută poziția înainte cu viteza măsurată:

$$
\hat p = p_{mas} + \hat v\cdot \Delta t, \qquad \Delta t = t_{acum} - t_{citire} + 5\ \text{ms} \quad (\text{doar dacă } \Delta t < 0{,}1\ \text{s})
$$

Pe cercul de 40 cm la 50 cm/s, eroarea a scăzut de la 0,71 / 1,2 cm la 0,43 / 0,9 cm (medie / max).

### 6.4 Parametrii și cum s-au reglat

| Parametru | Valoare | Comanda | Cum s-a ales |
|---|---|---|---|
| $K_{pos}$ | **8** (cm/s pe cm) | `kc` | Treptele de 2 cm pe jos ajung la 80% în 220–240 ms, fără depășire. La 12 apare 5% depășire, iar la 16 începe oscilația. S-a ales jumătate din valoarea de oscilație. |
| $K_{head}$ | **8** (°/s pe grad) | `kc` | La fel, pe trepte de 10°: 80% în 580 ms |
| $K_{vel}$ | **0,5** (cm/s pe cm/s) | `kv` | La 12 noiembrie (mai jos) |
| $K_{wvel}$ | **0** | `kv` | Nereglat încă |
| Saturația corecției | 10 cm/s pe axă, 15 °/s | – | Limitează treptele mari și lasă loc planului |
| Zona moartă pe poziția de final | 0,3 cm, 0,3° | – | Robotul stă liniștit la capăt |

**De ce $K_{vel}$ = 0,5 și nu 1,0:** cu 1,0, robotul tremura vizibil, la ~6 Hz. Termenul D folosește viteza Pinpoint, care are zgomot și întârziere. Vibrația vitezei în banda de 4–8 Hz, pe vx / vy (cm/s) și ω (°/s), măsurată pe elipsa de 60 × 35 la 30 cm/s, rulată numai din firmware:

| $K_{vel}$ | 1–4 Hz | **4–8 Hz** | Eroarea de urmărire (medie / max) |
|---|---|---|---|
| 1,0 (vechi) | 0,50 / 0,42 / 0,49 | **1,03 / 1,27 / 1,37** | 0,2 / 0,6 cm |
| **0,5 (ales)** | 0,44 / 0,33 / 0,40 | **0,75 / 0,69 / 0,84** | 0,2 / 0,6 cm |
| 0 | 0,60 / 0,58 / 0,36 | 0,70 / 0,63 / 0,59 | 0,2 / 0,6 cm |
| fără corecție (`c 0`) | 0,49 / 0,45 / 0,30 | 0,65 / 0,48 / 0,42 | **4,1 / 6,5 cm** |

Precizia nu depinde de $K_{vel}$. Cu 0 crește vibrația lentă, de 1–4 Hz, așa că s-a ales 0,5. Banda de 8–25 Hz nu depinde de corecție. Ea vine de la roți: role, PIDF și zgomotul măsurării.

---

## 7. Nivelul 3: PIDF de turație pe fiecare roată

Codul e în `controlStep()` și `readRpm()` din `basic_for200hz.ino`. Rulează la 200 Hz, pe fiecare dintre cele 4 roți.

### 7.1 Semnalele

| | Ce este |
|---|---|
| **Referința** | turația cerută $n_{cmd}$ (RPM), de la nivelul 2, trecută prin **rampă**: $n_t \leftarrow n_t + \operatorname{sat}_{\pm A\,\Delta t}(n_{cmd} - n_t)$, cu A = 300 RPM/s |
| **Măsurarea y** | turația roții, $n$ (RPM), calculată din **timpul ultimelor 4 fronturi** de encoder, adică un ciclu A/B complet: $n = \frac{60\cdot 10^6}{537{,}7}\cdot\frac{\Delta c}{\Delta t_{µs}}$. Zgomotul e ~1 RPM. Fără fronturi noi, valoarea e mărginită de 1 impuls de la ultimul front până acum, deci coboară spre 0. |
| **Comanda u** | puterea $P \in [-60, +60]$ % (`MAX_POWER`), transformată în impuls $1500 + \text{dir}\cdot 4{,}5\cdot P$ µs, generat cu MCPWM la 200 Hz |

### 7.2 Legea de comandă

$$
\boxed{
P = \underbrace{k_s\,\operatorname{sgn}(n_t) + k_f\, n_t + k_a\, \dot n_t}_{\text{feedforward F}}
+ \underbrace{k_p\, e + k_i \!\int\! e\,dt}_{\text{PI}} - k_d\, \widetilde{\dot n}
}, \qquad e = n_t - n
$$

- **$k_s$:** puterea fixă care învinge frecarea și zona moartă a driverului.
- **$k_f$:** puterea proporțională cu turația cerută.
- **$k_a$:** puterea în plus cât timp rampa accelerează. Ea ține de masa robotului.
- **PI-ul** corectează doar ce nu face F. Integratorul e limitat la ±60%.
- **D-ul** se calculează pe măsurare, nu pe eroare, și e filtrat: $\widetilde{\dot n} \leftarrow \widetilde{\dot n} + 0{,}2\,(\dot n - \widetilde{\dot n})$. Acum e oprit: $k_d = 0$.
- **La $n_t = 0$:** P = 0, iar integratorul și filtrul se resetează.

Există și o variantă cu model de referință (`tr`, `tauRef` > 0). PID-ul urmărește atunci un model al motorului, cu întârziere de 2 cicluri și un filtru de ordinul 1, în loc de ținta brută. E folosită doar la salturi de turație fără rampă. Cu rampă, așa cum se lucrează normal, `tauRef` = 0.

### 7.3 Parametrii și cum s-au reglat

| Parametru | M1 | M2 | M3 | M4 | Unitate | Cum s-a măsurat |
|---|---|---|---|---|---|---|
| $k_s$ | 5,3 | 4,3 | 4,4 | 3,9 | % | pe suport, cu roțile în aer: puterea la care pornește roata |
| $k_f$ | 0,262 | 0,256 | 0,256 | 0,253 | % pe RPM | pe suport: panta puterii față de turație; e aceeași în ambele sensuri, cu abatere sub 0,3% |
| $k_p$ | 0,2 | 0,2 | 0,2 | 0,2 | % pe RPM | pe suport: la salt, 90% din turație în 40–80 ms; peste 0,3 începe oscilația |
| $k_i$ | 3 | 3 | 3 | 3 | % / (RPM·s) | peste 5 începe oscilația |
| $k_d$ | 0 | 0 | 0 | 0 | % · s / RPM | nefolosit |
| $k_a$ | 0,017 | | | | % / (RPM/s) | pe jos, cu rampa de 300 RPM/s: roata rămâne în urmă doar 2,5–6 RPM, față de 8–11 RPM fără $k_a$ |
| Rampa A | 300 | | | | RPM/s | ~1,6 m/s² înainte |
| `tauRef` | 0 | | | | ms | 60 ms la salturi pe jos |
| `MAX_POWER` | 60 | | | | % | limita de siguranță a ieșirii, cu care roata ajunge la ~217 RPM |

Pe jos, cu acești parametri, un salt de la 0 la 60 RPM arată așa:
- robotul stă ~30 ms, cât învinge frecarea de pornire;
- apoi urcă în ~150 ms;
- eroarea finală e ~0, iar zgomotul 1–1,5 RPM.

---

## 8. Legătura Jetson ↔ ESP32

Codul e în `robot_core/protocol.py` și `esp32_bridge.py` pe Jetson, iar în firmware în secțiunea „Modul stream”.

- **Fizic:** USB serial la 115200 baud. Cadrele binare sunt codate COBS, se termină cu 0x00 și au CRC16-CCITT (0x1021, init 0xFFFF).
- **Pornire:** puntea trimite `stream r`, adică poziția de acum devine originea, apoi doar cadre binare.

| Cadru | Direcția | Cât de des | Conținut |
|---|---|---|---|
| PLAN (0x10) | Jetson → ESP32 | 10 Hz | seq, flags (bit 0 = corecția PD pornită), $t_0$ (µs, **ceasul ESP32**), Δt (ms), n ≤ 10, apoi n × (x, y, θ, vx, vy, ω) ca f32 în SI |
| TELE (0x11) | ESP32 → Jetson | la fiecare poziție nouă, ~50 Hz | seq-ul ultimului plan, starea, $t_{poz}$ și $t_{trimis}$ (µs), poziția, viteza, cele 4 turații, ținta urmărită acum, numărul de cadre greșite |
| STOP (0x12) | Jetson → ESP32 | la final sau la eroare | oprire și ieșire din stream; textul `x\n` face la fel |

**Sincronizarea ceasului:**
- **Estimarea:** puntea estimează decalajul dintre ceasul Jetson-ului și cel al ESP32-ului ca **minimul** diferenței $t_{host} - t_{trimis}$ pe ultimele 2 s. Minimul corespunde cadrului care a avut cea mai mică întârziere.
- **Precizia:** împrăștierea măsurată e 2,6 ms la mediană și cel mult 5 ms.
- **Folosirea:** fiecare plan e trimis cu $t_0$ convertit în ceasul ESP32. Astfel ESP32 știe exact cărui moment îi aparține fiecare punct, iar întârzierea de pe USB nu contează.
- **Confirmarea:** un plan apare confirmat în telemetrie după ~22 ms dacă robotul stă pe loc și după ~50 ms în mers. Diferența nu e explicată încă.

**Topicurile ROS:**

| Topic | Tip | Cine publică | Ce conține |
|---|---|---|---|
| `/odom` | `nav_msgs/Odometry` | puntea | poziția și viteza robotului; vitezele sunt în cadrul robotului, ca în ROS |
| `/mpc/plan` | `trajectory_msgs/MultiDOFJointTrajectory` | MPC-ul | planul, adică 10 puncte |
| `/mpc/predicted` | `nav_msgs/Path` | MPC-ul | toată predicția pe 2 s, pentru RViz |
| `/mpc/ref` | `geometry_msgs/PoseStamped` | MPC-ul | punctul de acum de pe traseul dorit |
| `/esp32/status`, `/mpc/status` | `std_msgs/String` (latched) | puntea, MPC-ul | starea, de exemplu `stream`, `stop,...`, `gata` |
| TF `odom → base_link` | | puntea | |

---

## 9. Siguranța

| Situația | Cine o detectează | Ce se întâmplă |
|---|---|---|
| Robotul e la > 10 cm sau > 20° de țintă (lovit sau blocat) | ESP32, la 200 Hz | stop imediat, `STREAM,stop,siguranta` |
| Pinpoint nu mai dă poziție de 200 ms | ESP32 | stop, `STOP,pinpoint` |
| Niciun plan nou timp de 300 ms în mers | ESP32 | stop, `STREAM,stop,timeout` |
| Niciun plan timp de 5 s după `stream` | ESP32 | iese din stream |
| Niciun plan timp de 250 ms | puntea | trimite STOP |
| ESP32 a ieșit din stream | MPC-ul | se oprește și **nu mai trimite nimic**, ca robotul să nu „sară” înapoi pe traseu; pentru o rulare nouă se repornește nodul |
| QP-ul eșuează | MPC-ul | nu trimite plan, deci ESP32 se oprește după 300 ms |
| Puterea | ESP32 | limitată la ±60% |
| Comenzile `v` / `o` fără reîmprospătare | ESP32 | se opresc singure după 3 s |

Oprirea pentru abatere a fost verificată pe 12 noiembrie. Pe elipsa de 80 × 55, robotul s-a blocat la y ≈ 97 cm, roțile au patinat, iar ESP32 l-a oprit la ~10 cm de țintă.

---

## 10. Tabelul tuturor parametrilor

**MPC:** în `ros2_ws/src/robot_bringup/config/robot.yaml`, la `mpc_node`. Valorile se pot schimba și la pornire, ca argumente ale `ros2 launch`.

| Parametru | Valoare | Unitate | Rol |
|---|---|---|---|
| `Ts` | 0,1 | s | pasul MPC-ului |
| `N` | 20 | – | orizontul, adică 2 s |
| `n_send` | 10 | – | câte puncte merg la ESP32 |
| `solver` | qpoases | – | sau osqp |
| `q_pos` | [40, 40, 10] | – | ponderea erorii de poziție |
| `q_vel` | [1, 1, 0,3] | – | ponderea erorii de viteză |
| `r_acc` | [0,05, 0,05, 0,01] | – | ponderea accelerației |
| `r_jerk` | [0,2, 0,2, 0,05] | – | ponderea variației accelerației |
| `terminal` | 5 | – | ponderea pasului N |
| `rpm_max` | 190 | RPM | limita roților |
| `v_max` | 0,6 | m/s | pe axă |
| `w_max` | 2,5 | rad/s | |
| `a_max` | 1,5 | m/s² | pe axă |
| `alpha_max` | 4 | rad/s² | |
| `init_from_plan` | true | – | pornirea din planul anterior (5.6) |
| `reset_pos`, `reset_h` | 0,05 / 0,15 | m / rad | pragul peste care se pornește din măsurare |
| `odom_timeout` | 0,3 | s | `/odom` mai vechi de atât nu se folosește |
| `v`, `acc` | 30 / 60 | cm/s, cm/s² | profilul traseului |
| `start_delay`, `settle` | 1 / 1,5 | s | |

**Puntea:** `esp32_bridge` în același fișier.

| Parametru | Valoare | Rol |
|---|---|---|
| `port` | `/dev/ttyUSB0` | devine `/dev/esp32` după instalarea regulilor udev |
| `baud` | 115200 | viteza portului serial |
| `reset_origin` | true | trimite `stream r` |
| `plan_timeout` | 0,25 s | după atât fără plan trimite STOP |
| `esp_feedback` | true | corecția PD pe ESP32 (varianta B) |

**ESP32:** valorile implicite din `basic_for200hz.ino`. Comenzile seriale le schimbă doar până la reset.

| Parametru | Valoare | Comanda |
|---|---|---|
| Bucla | 200 Hz | – |
| `MAX_POWER` | 60 % | – |
| $k_p, k_i, k_d$ | 0,2 / 3 / 0 | `k` |
| $k_f$ | 0,262 / 0,256 / 0,256 / 0,253 | `k m ...` |
| $k_s$ | 5,3 / 4,3 / 4,4 / 3,9 % | `ks` |
| Rampa, $k_a$ | 300 RPM/s, 0,017 | `a`, `ka` |
| `tauRef` | 0 | `tr` |
| `KPOS`, `KHEAD` | 8 / 8 | `kc` |
| `KVEL`, `KWVEL` | **0,5** / 0 | `kv` |
| Saturația corecției | 10 cm/s, 15 °/s | – |
| `ROT_RPM_PER_DEGS` | 1,239 | `kr` |
| `FWD_SCALE`, `LAT_SCALE` | 1,009 / 1,09 | – |
| Compensarea întârzierii | pornită, +5 ms | `lc` |
| Pinpoint | 50 Hz, I²C 100 kHz; podul X la 84 mm în dreapta, podul Y la 168 mm în spate | – |
| Limitele de siguranță | 10 cm / 20°; poziția expiră după 200 ms; planul după 300 ms | – |

---

## 11. Rezultate măsurate

Toate rulările sunt **pe jos, la 30 cm/s, o tură**, dacă nu scrie altfel. Logurile sunt în `~/project_mpc/ros2_ws/loguri/` și în `~/Desktop/demonstratie/unelte_test/masuratori/2026-11-12/`.

**Erorile din tabel:**
- **față de traseu:** distanța de la poziția măsurată la punctul de pe traseul dorit **la același moment**;
- **față de formă:** distanța cea mai mică până la curba elipsei, oricare ar fi momentul.

| Rulare | Comanda | Elipsa | Față de traseu (medie / max) | Unghi max | Față de formă (medie / max) | RPM max, plan / măsurat |
|---|---|---|---|---|---|---|
| `esp_elipsa3_kv05` | numai firmware | 120 × 70 cm, fața fixă | 0,2 / 0,6 cm | 0,2° | 0,1 / 0,4 cm | – |
| `stream_elipsa1` | Jetson, fără MPC | 120 × 70 cm, fața fixă | 0,38 / 0,73 cm | 0,23° | – | – |
| `elipsa7_kv05` | **MPC** | 120 × 70 cm, fața fixă | **0,27 / 1,02 cm** | 0,19° | 0,08 / 0,23 cm | 83 / 98 |
| `elipsa6_fata` (`kv` 1,0) | **MPC** | 120 × 70 cm, cu rotire de 360° | 0,35 / 1,06 cm | 1,27° | 0,11 / 0,44 cm | 165 / 168 |
| `elipsa9_80x45` | **MPC** | 160 × 90 cm, fața fixă | **0,25 / 0,94 cm** | 0,17° | 0,09 / 0,28 cm | 83 / 96 |
| `elipsa10_80x45_fata` | **MPC** | 160 × 90 cm, cu rotire de 360° | **0,24 / 1,00 cm** | 0,96° | 0,09 / 0,26 cm | 144 / 147 |
| `elipsa3_v50` (`kv` 1,0) | **MPC, 50 cm/s** | 120 × 70 cm, fața fixă | 0,77 / 3,84 cm | 0,31° | 0,23 / 1,44 cm | 140 / 174 |
| `elipsa4_fata_v50` (`kv` 1,0) | **MPC, 50 cm/s** | 120 × 70 cm, cu rotire | 1,82 / 4,91 cm | 6,06° | 1,03 / 2,89 cm | **192 / 214** |

Ce au în comun toate rulările MPC:
- **0 cadre greșite** pe legătura serială;
- **0 porniri din măsurare,** adică MPC-ul n-a fost nevoit să reia calculul de unde se afla robotul;
- **calculul durează 11–13 ms** la mediană;
- **oprirea e la ≤ 1,3 mm** de start.

Rulările sunt repetabile. Aceeași elipsă, rulată de două ori (`elipsa1` / `elipsa5`, `elipsa2_fata` / `elipsa6_fata`), dă erori medii care diferă cu ≤ 0,03 cm și erori maxime care diferă cu ≤ 0,06 cm.

---

## 12. Cum se rulează

**O rulare MPC:** pornește puntea și MPC-ul în Docker și se oprește singură la final:

```bash
cd ~/project_mpc
./ruleaza_mpc.sh NUME TRASEU 'ARGUMENTE' [V_CMS]
./ruleaza_mpc.sh elipsa1 elipsa '[60.0, 35.0, 1.0, 0.0]' 30     # fața fixă
./ruleaza_mpc.sh elipsa2 elipsa '[80.0, 45.0, 1.0, 1.0]' 30     # fața pe direcția de mers
./ruleaza_mpc.sh tine1   tine   '[0.0]'                          # stă pe loc (test fără mișcare)
python3 ros2_ws/analiza_mpc.py ros2_ws/loguri/NUME [a_cm b_cm]   # analiza
```

Logurile ies în `ros2_ws/loguri/NUME_tele.csv` (telemetria ESP32) și în `NUME_mpc.csv` (câte un rând pentru fiecare plan). După o repornire a Jetson-ului, prima pornire a containerului poate dura peste 30 s.

**Numai din firmware, fără Jetson:**

```bash
cd ~/Desktop/demonstratie
python3 unelte_test/pidf.py /dev/ttyUSB0 log.csv "0:pp 20" "0.1:vm 30 60" "0.3:elipsa 60 35 1 0" "13.5:pp 100"
python3 unelte_test/trackan.py log.csv elipsa
```

**Încărcarea firmware-ului:** robotul trebuie să stea nemișcat ~3 s după încărcare, cât se calibrează IMU-ul Pinpoint.

```bash
cd ~/Desktop/demonstratie
arduino-cli compile --fqbn esp32:esp32:esp32 basic_for200hz
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 --board-options UploadSpeed=115200 \
  --upload-property 'upload.flash_prefix=python3.8 "{runtime.platform.path}/tools/flasher.py"' basic_for200hz
```

**Spațiul pentru o elipsă cu semiaxele a × b:** cel puțin a + 30 cm în față și în spate, 2b + 30 cm în stânga și 30 cm în dreapta. Cu rotire, mai adaugă ~10 cm peste tot.

---

## 13. Limitări cunoscute și pașii următori

1. **Rezerva de turație la viteză mare.** La 50 cm/s cu rotire, planul ajunge la 190 RPM, iar corecția urcă roțile la 214 RPM, din ~217 posibili. Variante:
   - `rpm_max` mai mic, de exemplu 170, ca să lase mai mult loc corecției;
   - limita de putere mai mare, cu grijă.
2. **Unghiul în modelul MPC** se ia din planul anterior, deci MPC-ul e LTV, nu neliniar. La rotiri foarte rapide, aproximarea poate pune limitele roților puțin greșit. Până acum n-a fost o problemă.
3. **Dinamica roților nu e în model.** Dacă vom cere accelerații mai mari decât rampa de 300 RPM/s, va trebui adăugat un lag de ordinul 1 în model.
4. **`KWVEL` (D pe unghi)** nu e reglat și e 0 acum.
5. **Confirmarea planului** vine la ~50 ms în mers, față de ~22 ms pe loc. Cauza nu e cunoscută.
6. **Lidarul:** are nevoie de un **hub USB cu alimentare proprie**, pentru că portul USB-C de date al Jetson-ului nu dă curent. Mai trebuie:
   - instalate regulile udev (`udev/99-robot.rules`), ca porturile `/dev/esp32` și `/dev/rplidar` să aibă nume fixe;
   - pornit `sllidar_ros2`, care se lansează cu `use_lidar:=true`.
7. **Commiturile** din `~/project_mpc` nu sunt încă trimise pe GitHub. Folderul `~/Desktop/demonstratie`, cu firmware-ul și rezumatul, nu e în git.

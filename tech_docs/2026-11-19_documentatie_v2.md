# Strafer v2: control și evitarea obstacolelor

**Data:** 19 noiembrie 2026
**Codul:**
- `~/project_mpc`, ramura **`v2-obstacole`** (ultimul commit `d2fb8d2`): MPC-ul, percepția, siguranța, puntea ROS 2 și logurile;
- `~/Desktop/demonstratie/basic_for200hz/basic_for200hz.ino`: firmware-ul ESP32, neschimbat în v2.

**Documentul anterior:** `2026-11-19_documentatie_control.md` descrie starea v1, cu MPC-ul fără obstacole. Acesta îl înlocuiește și detaliază mai ales matematica MPC-ului și motivele din spatele fiecărei alegeri.

---

## Cuprins

1. [Pe scurt](#1-pe-scurt)
2. [Arhitectura](#2-arhitectura)
3. [Notații, cadre de coordonate și cinematica](#3-notații-cadre-de-coordonate-și-cinematica)
4. [MPC-ul: formularea completă](#4-mpc-ul-formularea-completă)
5. [MPC-ul: obstacolele](#5-mpc-ul-obstacolele)
6. [MPC-ul: referința, timpul și pornirea fiecărui plan](#6-mpc-ul-referința-timpul-și-pornirea-fiecărui-plan)
7. [Percepția: de la scanare la obstacole](#7-percepția-de-la-scanare-la-obstacole)
8. [Stratul de siguranță](#8-stratul-de-siguranță)
9. [Nivelurile de pe ESP32: PD de poziție și PIDF pe roți](#9-nivelurile-de-pe-esp32-pd-de-poziție-și-pidf-pe-roți)
10. [Legătura Jetson ↔ ESP32](#10-legătura-jetson--esp32)
11. [Parametrii](#11-parametrii)
12. [Rezultate](#12-rezultate)
13. [Ce s-a încercat și nu a mers](#13-ce-s-a-încercat-și-nu-a-mers)
14. [Cum se rulează](#14-cum-se-rulează)
15. [Limitări și pașii următori](#15-limitări-și-pașii-următori)

---

## 1. Pe scurt

- **Comanda e în cascadă, pe trei niveluri:**
  - un **MPC** pe Jetson Nano, la 10 Hz, cu orizontul de 2 s;
  - o **corecție PD de poziție** pe ESP32, la 200 Hz;
  - un **PIDF de turație** pe fiecare roată, pe ESP32, la 200 Hz.
- **Ce aduce v2:** un **RPLIDAR A1** montat în centrul robotului. Obstacolele văzute de el intră în MPC ca **constrângeri liniare moi** (semiplane), deci problema rămâne un QP.
- **Planificarea ocolirii:** pentru fiecare obstacol, MPC-ul alege partea cu ocolirea mai scurtă și se dă la o parte treptat. Dacă drumul e blocat, robotul se oprește în fața obstacolului și așteaptă.
- **Siguranța:** un strat **independent de MPC** verifică la fiecare scanare dacă dreptunghiul robotului, mutat 0,3 s înainte cu viteza de acum, atinge vreun obiect. Dacă da, oprește robotul.
- **Rezultat pe jos:** o linie de 3 m la 50 cm/s, cu slalom printre două obstacole:
  - marginea minimă până la obiecte: **17 cm**;
  - ESP32 față de plan: **≤ 1,9 cm**;
  - sosirea: **< 1 mm** de capăt;
  - calculul MPC: **37 ms** la mediană, cel mult 80 ms, din bugetul de 100 ms.

---

## 2. Arhitectura

```
 ┌──────────────────────────── JETSON NANO (Docker jetson-ros-env, ROS 2 Humble) ─────────────────────────────┐
 │                                                                                                            │
 │  RPLIDAR A1 ──/scan 8 Hz──► obstacle_node ──/obstacles (PointCloud2, odom)──┐                              │
 │  (/dev/rplidar)               │  scanare → teren, filtre, voxel             │                              │
 │                               └──/safety/state ("ok" / "stop") ─────────┐   │                              │
 │                                                                         │   ▼                              │
 │  traseul r(τ) ──► TimeGovernor ──τ──► mpc_node (QP, qpOASES, 10 Hz) ────┼──/mpc/plan (10 puncte, 1 s)──┐   │
 │                        ▲                    ▲                           │                              │   │
 │                        └──── /odom ─────────┴───────────────────────────┼──────────┐                   │   │
 │                                                                         ▼          │                   ▼   │
 │                                                                 esp32_bridge ◄─────┘───────────────────┘   │
 │                                                                 (ceasul ESP32, COBS + CRC16, STOP)         │
 └────────────────────────────────────────────────────────────────────┬──────▲────────────────────────────────┘
                                                      USB 115200 baud   │PLAN  │TELE 50 Hz
 ┌──────────────────────────── ESP32 (basic_for200hz.ino, modul stream) ─▼──────┴───────────────────────────────┐
 │  interpolarea planului ──► PD de poziție (Pinpoint) ──► PIDF × 4 roți ──► drivere goBILDA (MCPWM 200 Hz)    │
 └──────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

| Nivel | Frecvență | Intră | Iese | Ce rezolvă |
|---|---|---|---|---|
| Percepția | 8 Hz, câte o scanare | scanarea și poziția robotului | puncte de obstacol în teren | unde sunt obiectele |
| **MPC** | 10 Hz, orizont 2 s | traseul, starea, obstacolele | planul pe 1 s | ce traseu să urmeze robotul: anticipează, respectă limitele, ocolește |
| Siguranța | 8 Hz | scanarea și viteza | STOP | oprește robotul dacă MPC-ul greșește |
| PD de poziție | 200 Hz | planul și Pinpoint-ul | turațiile cerute roților | ține robotul pe plan, fără latența USB |
| PIDF de turație | 200 Hz | turația cerută și encoderul | puterea motorului | face ca roata să meargă cu turația cerută |

**De ce MPC-ul planifică și nu comandă direct roțile.**
- USB-ul și Linux-ul nu sunt sisteme în timp real, iar calculul MPC durează 30–80 ms.
- Bucla rapidă, la 200 Hz, stă pe ESP32 și folosește direct Pinpoint-ul.
- MPC-ul trimite un **plan cu marcaj de timp în ceasul ESP32**. ESP32 îl interpolează singur, deci o întârziere a planului nu se vede în buclele rapide.

Structura e cea a unui **tube MPC**: MPC-ul calculează traseul nominal, iar PD-ul rapid ține robotul aproape de el.

---

## 3. Notații, cadre de coordonate și cinematica

**Cadrul terenului** (`odom`): originea e locul de start (`stream r`), x e înainte, y spre stânga, iar θ crește în sens antiorar. MPC-ul lucrează în SI, firmware-ul în cm și grade.

**Cadrul robotului:**

$$
\begin{bmatrix} v_{bx} \\ v_{by} \end{bmatrix} = R(\theta)^T \begin{bmatrix} v_x \\ v_y \end{bmatrix},
\qquad R(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}
$$

**Turațiile roților mecanum,** în RPM, cu M1 față-stânga, M2 spate-stânga, M3 spate-dreapta și M4 față-dreapta:

$$
n_i = C_F\, v_{bx} + \sigma^{lat}_i C_L\, v_{by} + \sigma^{rot}_i C_R\, \omega,
\qquad \sigma^{lat} = [-1, +1, -1, +1],\ \sigma^{rot} = [-1, -1, +1, +1]
$$

| Constantă | Valoare | De unde vine |
|---|---|---|
| $C_F$ | 185,3 RPM pe m/s | roata de 104 mm și `FWD_SCALE` = 1,009, măsurat |
| $C_L$ | 200,2 RPM pe m/s | `LAT_SCALE` = 1,09, măsurat: lateral, rolele alunecă |
| $C_R$ | 71,0 RPM pe rad/s | `ROT_RPM_PER_DEGS` = 1,239, măsurat |

**Amprenta robotului:** dreptunghiul maxim, cu roți cu tot, are **440 × 451,7 mm**. Jumătățile sunt $L/2 = 0{,}220$ m și $W/2 = 0{,}226$ m. Cercul circumscris are raza $\sqrt{0{,}220^2 + 0{,}226^2} = 0{,}315$ m.

**Notații folosite mai jos:** N = 20 pași, $T_s$ = 0,1 s, k = 0…N−1 indexul pasului. $p_j[k]$ și $v_j[k]$ sunt poziția și viteza pe axa j ∈ {x, y, θ}, iar $r(\cdot)$ e referința.

---

## 4. MPC-ul: formularea completă

Codul e în `ros2_ws/src/mpc_controller/mpc_controller/mpc_core.py`, în clasa `MpcQP`.

### 4.1 Modelul

În cadrul terenului, șasiul e holonom. Pe fiecare axă, modelul e un **dublu integrator** cu accelerația constantă pe pas, discretizat exact:

$$
v_j[k+1] = v_j[k] + a_j[k]\,T_s, \qquad
p_j[k+1] = p_j[k] + v_j[k]\,T_s + \tfrac12 a_j[k]\,T_s^2
$$

**De ce un model atât de simplu.**
- Turația fiecărei roți o ține PIDF-ul. Roata ajunge la 90% din turația cerută în ~150–200 ms, cu o rampă de 300 RPM/s.
- Poziția o ține PD-ul, care are o constantă de timp de ~125 ms.
- Văzut de MPC, robotul face deci aproape ce i se cere: dinamica rămasă e mică față de orizontul de 2 s și e acoperită de limita de accelerare.
- Modelul e **liniar și separat pe axe**. Singurul cuplaj dintre axe apare în limitele roților (4.4), prin unghi.

### 4.2 Variabilele de decizie (forma condensată)

Pozițiile și vitezele se exprimă direct din accelerații:

$$
\mathbf{p}_j = p_j[0]\mathbf{1} + v_j[0]\,\mathbf{t} + G_p\,\mathbf{a}_j,\qquad
\mathbf{v}_j = v_j[0]\mathbf{1} + G_v\,\mathbf{a}_j,\qquad \mathbf{t} = [T_s, 2T_s, \dots, NT_s]^T
$$

$$
G_v[k,i] = T_s\,[i<k],\qquad G_p[k,i] = T_s^2\,(k-i-\tfrac12)\,[i<k],\qquad k = 1..N,\ i = 0..N-1
$$

Vectorul de decizie are **81 de componente**: 3N = 60 de accelerații, N = 20 de slăbiri de siguranță și o slăbire de pregătire.

$$
z = \big[\ \mathbf{a}_x;\ \mathbf{a}_y;\ \boldsymbol{\alpha};\ \ s_0 \dots s_{N-1};\ \ s_{prep}\ \big]
$$

**De ce forma condensată.** Constrângerile de dinamică dispar, iar QP-ul are puține variabile. qpOASES, un solver de tip active-set pentru matrici dense, e rapid exact pe probleme mici de felul ăsta. Am încercat și OSQP, care lucrează cu matrici rare: pe Jetson, pe aceeași problemă, a fost de ~5 ori mai lent.

### 4.3 Funcția obiectiv

$$
\boxed{
\begin{aligned}
J(z) = \sum_{j\in\{x,y,\theta\}} \Bigg[ &\sum_{k=1}^{N} w_k \Big( q_{p,j}\,(p_j[k]-r_{p,j}[k])^2 + q_{v,j}\,(v_j[k]-r_{v,j}[k])^2 \Big) \\
&+ \sum_{k=0}^{N-1} \Big( r_{a,j}\, a_j[k]^2 + r_{\Delta,j}\,(a_j[k]-a_j[k-1])^2 \Big) \Bigg] \\
&+ \underbrace{\rho_1 \textstyle\sum_k s_k + \rho_2 \sum_k s_k^2}_{\text{încălcarea distanței de siguranță}}
\ + \underbrace{\rho_{p1}\, s_{prep} + \rho_{p2}\, s_{prep}^2}_{\text{pregătirea ocolirii}}
\end{aligned}}
$$

**Ce înseamnă fiecare termen:**
- $w_k = 1$, iar ultimul pas are $w_N = 5$ (`terminal`): eroarea de la capătul orizontului contează mai mult, ca planul să nu „amâne” corecția.
- $a_j[-1]$ e accelerația pe care planul anterior o prevedea pentru acest pas. Termenul de jerk ($r_\Delta$) penalizează deci și saltul de la un plan la următorul, nu doar schimbările din interiorul unui plan.

| Pondere | x | y | θ | Ce penalizează |
|---|---|---|---|---|
| $q_p$ | 40 | 40 | 10 | eroarea de poziție |
| $q_v$ | 1 | 1 | 0,3 | eroarea de viteză |
| $r_a$ | 0,05 | 0,05 | 0,01 | efortul |
| $r_\Delta$ | 0,2 | 0,2 | 0,05 | schimbarea accelerației, ca mișcarea să fie lină |
| $w_N$ | 5 | 5 | 5 | ultimul pas din orizont |

**Penalizarea încălcărilor:**
- $\rho_1 = 10^5$ și $\rho_2 = 10^6$ pentru distanța de siguranță;
- $\rho_{p1} = 50$ și $\rho_{p2} = 500$ pentru pregătirea ocolirii.

Problema se scrie $\min \tfrac12 z^T H z + g^T z$. Matricea H e constantă și se calculează o singură dată, cu un bloc de 20 × 20 pe fiecare axă și blocuri diagonale pentru slăbiri. Vectorul g depinde de starea de pornire, de referință și de planul anterior.

**De ce două tipuri de slăbire, cu penalizări atât de diferite.**
- **$s_k$ e pentru siguranță.** E o **penalizare exactă**: dacă $\rho_1$ e mai mare decât multiplicatorul Lagrange al constrângerii, soluția problemei moi e identică cu a celei tari ori de câte ori aceasta are soluție. Când n-are soluție, de exemplu cu robotul deja prea aproape, problema moale dă totuși un plan, cu încălcarea cea mai mică. Cu $\rho_1 = 2000$, mai mic, simularea a arătat că un robot ținut 4 s în fața unui perete ajungea să „prefere” să treacă prin el: costul erorii de urmărire față de o referință aflată dincolo de perete depășea costul încălcării.
- **$s_{prep}$ e pentru pregătire.** E doar o **preferință**: „dă-te la o parte din timp”. Pe robot, la două obstacole apropiate, cerința de pregătire pentru al doilea, cu aceeași penalizare ca siguranța, l-a împins pe robot spre primul. Siguranța lidarului l-a oprit. De aceea pregătirea are acum o penalizare de 2000 de ori mai mică.

### 4.4 Constrângerile

Limitele de turație și de viteză se pun pe pașii din mulțimea
$\mathcal K = \{0..9\} \cup \{11, 13, 15, 17, 19\}$, adică 15 pași: toți din prima secundă, apoi unul din doi.

**De ce mai rar în a doua secundă.**
- ESP32 primește doar prima secundă a planului.
- A doua secundă contează doar pentru anticipare, deci acolo ajunge să fie aproximativ corectă.
- QP-ul scade de la 200 la 165 de rânduri fără obstacole, iar vârfurile timpului de calcul scad și ele.

| Constrângere | Formula | Valoare | Rânduri |
|---|---|---|---|
| Accelerarea | $\lvert a_x\rvert, \lvert a_y\rvert \le a_{max}$, $\lvert\alpha\rvert \le 4$ rad/s² | 1,5 m/s² (1,0 cu obstacole) | limite pe variabile |
| **Turația fiecărei roți** | $\lvert n_i[k] \rvert \le n_{max}$ | 190 RPM (170 la rulările cu obstacole) | 4·15 |
| **Viteza totală** | $\lvert d_m^T \mathbf v[k] \rvert \le v_{max}$, cu $d_m \in \{(1,0), (0,1), (1,1)/\sqrt2, (1,-1)/\sqrt2\}$ | 0,6 m/s | 4·15 |
| Viteza unghiulară | $\lvert\omega[k]\rvert \le 2{,}5$ rad/s | | 15 |
| **Viteza laterală față de traseu** | $\lvert \hat n_k^T \mathbf v[k] \rvert \le v_{lat}$, cu $\hat n_k \perp r_v[k]$ | 0,30 m/s, doar cu obstacole | 15 |
| **Obstacolele** | $n^T \mathbf p[k] + s \ge b$ (secțiunea 5) | | 3·20 |
| Slăbirile | $s_k \ge 0$, $s_{prep} \ge 0$ | | limite pe variabile |

Cu obstacole, QP-ul are **81 de variabile și 210 rânduri**.

**Viteza totală, ca octogon.** Constrângerea $\lVert \mathbf v \rVert \le v_{max}$ e un cerc, deci nu e liniară. Octogonul circumscris cercului e liniar și depășește cercul cu cel mult 8%, pe diagonale. Înainte limitam fiecare axă separat. Așa robotul putea merge cu $v_{max}$ înainte și cu $v_{max}$ lateral deodată, adică ~1,4 $v_{max}$. Pe robot, asta producea ocoliri bruște, cu 60 cm/s lateral și 203 RPM.

**Viteza laterală față de traseu.** Viteza totală nu face diferența între a merge înainte și a te da la o parte. Limita separată pe direcția perpendiculară pe traseu ($\hat n_k$, perpendiculară pe viteza referinței la pasul k) lasă mersul înainte neatins și face ocolirea lină:
- viteza laterală a scăzut de la 60 la 30 cm/s în simulare și la 40 cm/s măsurat pe robot, cu corecția ESP32 inclusă;
- accelerarea a scăzut de la 2,1 la 1,0 m/s²;
- turația a scăzut de la 203 la 171 RPM măsurat;
- abaterea ESP32 de la plan a scăzut de la 7,3 la 1,9 cm.

**Turația roților depinde de unghi** (LTV-MPC). Turația roții i la pasul k este:

$$
n_i[k] = \underbrace{(C_F\cos\hat\theta_k - \sigma^{lat}_i C_L\sin\hat\theta_k)}_{c_x}\,v_x[k]
+ \underbrace{(C_F\sin\hat\theta_k + \sigma^{lat}_i C_L\cos\hat\theta_k)}_{c_y}\,v_y[k]
+ \sigma^{rot}_i C_R\,\omega[k]
$$

- Expresia e liniară în viteze doar dacă $\hat\theta_k$ e fixat dinainte.
- $\hat\theta_k$ se ia din **planul anterior, mutat cu un pas**. La primul plan se ia din măsurare.
- Rezultatul e un MPC liniar variabil în timp, care rămâne QP.
- Eroarea aproximării e mică, pentru că unghiul se schimbă puțin între două planuri, la 0,1 s distanță.

**De ce 190 / 170 RPM.**
- La 60% putere (`MAX_POWER`), roata ajunge la ~217 RPM.
- Diferența până la acest plafon e rezerva pentru corecția PD de pe ESP32, care lucrează peste plan.
- Cu 190 RPM, la manevre bruște roțile ajungeau la 203–210 RPM măsurat, iar ESP32 rămânea în urmă până la 10 cm și se oprea singur.
- Cu 170 RPM, plus limitele de viteză de mai sus, s-a măsurat 171 RPM, iar abaterea a rămas ≤ 1,9 cm.

### 4.5 Rezolvarea

- **Solverul:** qpOASES, prin `casadi.conic`.
- **Pornirea la cald:** soluția anterioară, mutată cu un pas.
- **Dacă QP-ul eșuează:** se rezolvă un QP de rezervă, numai cu limitele variabilelor. **Atenție: acesta nu conține constrângerile de obstacol.** În practică nu s-a întâmplat niciodată. Dacă s-ar întâmpla, protecția rămâne stratul de siguranță (secțiunea 8). Dacă eșuează și rezerva, nu se trimite niciun plan, iar ESP32 se oprește după 300 ms.
- **Timpul pe Jetson, cu obstacole:** ~11 ms pentru construirea constrângerilor de obstacol, vectorizat cu numpy și scipy, plus ~15–20 ms pentru QP la mediană. Total: 35–38 ms la mediană, 50–55 ms la 90%, 70–80 ms maxim. Cu `jetson_clocks`, procesorul e fixat la 1,48 GHz.

---

## 5. MPC-ul: obstacolele

Problema: constrângerea „centrul robotului stă la cel puțin $d$ de punctul $c$” se scrie $\lVert \mathbf p - c \rVert \ge d$. Mulțimea admisă e **exteriorul unui disc, care nu e convex**. Un QP are nevoie de constrângeri liniare. Soluția e să înlocuim exteriorul discului, la fiecare pas, cu un **semiplan** ales bine.

**Distanța de siguranță:**

$$
d = d_{safe} = 0{,}42 \text{ m} = \underbrace{0{,}315}_{\text{cercul robotului}} + 0{,}105
$$

Robotul e modelat ca un cerc, ca să nu depindă de unghi. Rămân deci ~10,5 cm liberi pe lângă colțuri și ~20 cm pe lângă laturi.
- **Cu 0,37 m**, la 50 cm/s, robotul trecea pe lângă colțul unui obstacol exact la limită. Dreptunghiul mutat înainte de siguranță atingea obstacolul, iar siguranța îl oprea.
- **Cu 0,45 m**, robotul nu mai trecea printre cele două obstacole de test.

### 5.1 Pregătirea punctelor

1. **Filtrarea.** Se păstrează doar punctele la cel mult $d + 0{,}6$ m de orizont, adică de pozițiile prezise, de referință sau de cea de acum.
2. **Gruparea pe obstacole.** Două puncte la mai puțin de 15 cm unul de altul sunt în același obstacol. Grupurile sunt componentele conexe ale grafului de vecinătate, calculate cu `cKDTree.query_pairs` și `connected_components`.
3. **Reprezentanții.** Pentru semiplanele radiale se ia câte un punct pe celulă de 15 × 15 cm, ca punctele alese să fie răspândite.

### 5.2 Semiplanul radial

Pentru un punct $c$ și poziția **prezisă de planul anterior** $\hat{\mathbf p}_k$:

$$
\mathbf n = \frac{\hat{\mathbf p}_k - c}{\lVert \hat{\mathbf p}_k - c\rVert},\qquad
\mathbf n^T \mathbf p[k] + s_k \ \ge\ \mathbf n^T c + d
$$

Semiplanul e tangent la discul de rază $d$ din jurul lui $c$, pe direcția în care se află deja planul. Proprietăți:
- **E o aproximare conservatoare:** orice punct al semiplanului e în afara discului.
- Dacă planul nu se schimbă mult de la un pas la altul, semiplanul îl urmează. E o linearizare succesivă, ca în metodele de programare convexă secvențială.

**Defectul semiplanului radial.** Dacă robotul vine drept spre obstacol, $\hat{\mathbf p}_k$ e **în spatele** obstacolului, pe direcția de mers. Normala arată atunci înapoi, iar semiplanul înseamnă „stai în spatele obstacolului”. Robotul se oprește în fața lui și nu-l mai ocolește. Pentru asta există semiplanul lateral.

### 5.3 Partea de ocolire, pentru fiecare obstacol

Pentru obstacolul $q$, cu punctele $P_q$:
1. **Direcția traseului.** Iau punctul de referință din orizont cel mai apropiat de centrul obstacolului, $r^*$, și direcția traseului acolo, $\hat t$.
2. **Coordonatele punctelor față de traseu.** Pentru fiecare punct $c$ al obstacolului:
   $$\lambda(c) = \hat t \times (c - r^*) \quad (\text{+ în stânga}),\qquad \alpha(c) = \hat t^T (c - r^*) \quad (\text{înainte})$$
3. **Ce puncte contează.** Doar cele cu $-\max(w_b, d) < \alpha < \max(w_f, d)$, unde $w_f$ = 1,0 m și $w_b$ = 0,9 m. Dacă toate sunt de aceeași parte a traseului, la cel puțin $d$, traseul trece oricum pe lângă obstacol și **nu e nevoie de ocolire**.
4. **Cât trebuie mutat robotul:**
   $$\text{need}_L = \max_c \lambda(c) + d,\qquad \text{need}_R = -\min_c \lambda(c) + d$$
5. **Blocaj.** Dacă $\min(\text{need}_L, \text{need}_R) > 0{,}9$ m, obstacolul e considerat **blocaj**. Ocolirea laterală nu se mai încearcă, rămân doar semiplanele radiale, iar robotul se oprește în fața obstacolului.
6. **Alegerea părții:** $\sigma_q = +1$ (stânga) dacă $\text{need}_L \le \text{need}_R$, altfel $-1$, adică **ocolirea mai scurtă**.
7. **Histerezis.** Partea aleasă se ține minte după centrul obstacolului, dacă acesta se mută cu cel mult 30 cm. Se schimbă doar dacă cealaltă parte devine mai scurtă cu peste **25 cm**. Fără asta, robotul putea ezita între stânga și dreapta.
8. **Obstacolele din spate.** Un obstacol **văzut prima dată deja în spatele robotului** nu primește parte. Pe robot, un perete aflat la 0,6 m în spatele startului a fost luat drept obstacol „tocmai ocolit”, iar robotul a sărit lateral imediat la pornire.

### 5.4 Semiplanul lateral și rampa de pregătire

La pasul k, pentru un obstacol cu partea $\sigma_q$, normala e perpendiculară pe traseu, spre partea aleasă: $\mathbf n = \sigma_q \hat n_k$.

**Cât de departe e obstacolul față de pasul k, pe traseu:**

$$
a_k = \max\big(\min_c \alpha_k(c),\, 0\big)\ \ (\text{în față}),\qquad
b_k = \max\big(-\max_c \alpha_k(c),\, 0\big)\ \ (\text{în spate})
$$

**Factorul de rampă** crește de la 0 la 1 pe măsură ce robotul se apropie de obstacol, apoi scade la loc după ce trece de el:

$$
\rho_k = \min\Big( \operatorname{clip}\big(\tfrac{w_f - a_k}{w_f - d}, 0, 1\big),\ \operatorname{clip}\big(\tfrac{w_b - b_k}{w_b - d}, 0, 1\big) \Big)
$$

**Constrângerea depinde de rampă:**
- **În dreptul obstacolului** ($\rho_k = 1$), robotul trebuie să treacă de **tot** obstacolul, nu doar de un punct al lui. Pentru siguranță se folosește slăbirea scumpă $s_k$:
  $$\mathbf n^T \mathbf p[k] + s_k \ \ge\ \max_{c \in P_q} \mathbf n^T c + d$$
  La acești pași, semiplanele radiale ale obstacolului se scot, ca să nu-l împingă pe robot înapoi.
- **Înainte și după obstacol** ($0 < \rho_k < 1$), cerința de pregătire e o fracțiune $\rho_k$ din abaterea totală, măsurată de la traseu. Aici se folosește slăbirea ieftină $s_{prep}$:
  $$\mathbf n^T \mathbf p[k] + s_{prep}\ \ge\ \mathbf n^T r_p[k] + \rho_k\,\text{need}_q$$
  Semiplanele radiale ale obstacolului rămân active. Pe o curbă, descompunerea în „înainte” și „lateral” e aproximativă, iar ele păstrează siguranța geometrică.

**De ce un semiplan pe tot obstacolul.** Cu semiplane doar la cele mai apropiate 3 puncte, la un perete lung robotul se strecura printre punctele constrânse. În simulare **a intrat în perete**.

**De ce rampa.**
- Fără rampă, cerința laterală apărea dintr-odată când obstacolul intra în orizont, adică la 2 s × v înainte. Robotul se dădea la o parte cu viteza maximă admisă.
- Cu rampă, abaterea crește liniar pe ~0,6 m de drum, de la $w_f$ = 1 m la $d$ = 0,42 m înaintea obstacolului, și scade la fel după el.
- La 20 cm/s pe o linie, viteza laterală a scăzut de la 25 la ~15 cm/s la intrarea în ocolire și la ~18 cm/s la revenire.

### 5.5 Câte constrângeri și în ce ordine

La fiecare pas sunt cel mult $n_{obs}$ = 3 rânduri:
1. întâi cele laterale de siguranță, cu $\rho = 1$;
2. apoi cele radiale, de la cele mai apropiate puncte reprezentative, sărind obstacolele deja tratate lateral la acel pas;
3. la urmă cele de pregătire.

Dacă nu încap toate, se păstrează întâi cele de siguranță.

---

## 6. MPC-ul: referința, timpul și pornirea fiecărui plan

### 6.1 Traseele

Toate traseele se dau față de locul de start și se parcurg cu un **profil trapezoidal** pe lungimea drumului: accelerare cu `acc` = 60 cm/s², mers cu `v`, apoi frânare.

| Traseu | Parametri | Forma |
|---|---|---|
| `elipsa` | `[a, b, ture, mod]` | $x = a\sin t,\ y = b(1-\cos t)$ |
| `cerc` | `[r, ture, mod]` | elipsa cu a = b = r |
| `linie` | `[dx, dy, du]` | linie dreaptă; rotirea intră în lungime ca un arc de 20 cm |
| `tine` | `[0]` | stă pe loc |

`mod` 1 înseamnă că fața urmează direcția de mers, cu unghiul făcut continuu.

### 6.2 TimeGovernor: referința așteaptă robotul

Referința e o traiectorie în timp. Când robotul ocolește un obstacol sau e blocat, rămâne în urma ei. O referință care merge mai departe l-ar trage apoi „peste colț”. De aceea timpul traseului, $\tau$, nu mai e timpul ceasului, ci avansează mai încet când robotul rămâne în urmă.

**Întârzierea pe direcția de mers:**

$$
\ell = \frac{(r_p(\tau) - \hat{\mathbf p})^T r_v(\tau)}{\lVert r_v(\tau)\rVert}
$$

Aici $\hat{\mathbf p}$ e poziția din planul anterior. Contează doar întârzierea pe direcția de mers: abaterea laterală, adică ocolirea, nu încetinește timpul.

**Cât de repede avansează timpul:**

$$
\dot\tau = \operatorname{clip}\Big(1 - \frac{\ell - 0{,}08}{0{,}20},\ 0,\ 1\Big),\qquad \tau \le t
$$

Viteza timpului e 1 până la o întârziere de 8 cm, scade liniar și ajunge la 0 la 28 cm. Când drumul e **blocat** (5.3), timpul **stă pe loc**. Înainte se târa încet, iar în simulare, după câteva secunde, referința ajungea dincolo de perete.

Asta transformă urmărirea unei traiectorii în timp într-o **urmărire de drum** cu viteză adaptivă, o idee apropiată de *path-following MPC* sau *MPCC*.

### 6.3 De unde pornește fiecare plan

$$
x_0 = \begin{cases}
\hat x_{\text{plan anterior}}(t_{măs}) & \text{dacă } \lVert \hat p - p_{măs}\rVert < 5\text{ cm și } \lvert\hat\theta - \theta_{măs}\rvert < 0{,}15\text{ rad} \\
x_{măs} & \text{altfel; se resetează și pornirea la cald}
\end{cases}
$$

**De ce nu din măsurare:**
- Abaterile mici le corectează PD-ul de pe ESP32.
- Dacă MPC-ul ar porni din poziția măsurată, eroarea ESP32-ului ar deveni la fiecare plan noul punct de plecare. N-ar mai fi corectată de nimeni, iar planul ar „sări” de la un pas la altul. În simulare, asta dădea 1,5 cm de eroare în loc de 0,2.
- Cu pornirea din planul anterior, MPC-ul și PD-ul nu corectează de două ori aceeași eroare.

---

## 7. Percepția: de la scanare la obstacole

Codul e în `obstacles.py` (funcții fără ROS, testabile) și în `obstacle_node.py`.

| Pas | Ce face | Parametru |
|---|---|---|
| 1. Punctele | $(r_i, \phi_i) \to (r_i\cos(\phi_i + \psi), r_i\sin(\phi_i + \psi))$ în cadrul robotului, cu $0{,}10 < r < 3$ m | $\psi$ = `laser_yaw` = −1,2° (calibrat) |
| 2. Robotul însuși | scoate punctele din dreptunghiul robotului mărit cu 3 cm | `self_margin` |
| 3. Punctele izolate | scoate punctele cu mai puțin de 2 vecini la 5 cm; scoate ~5–7 puncte false pe scanare | `isolated_radius`, `isolated_min` |
| 4. Siguranța | pe punctele rămase, secțiunea 8 | |
| 5. Corecția mișcării | fiecare punct e pus în teren după **poziția robotului din momentul lui**, $t_i = t_0 + i\,\Delta t$; o scanare durează ~0,13 s, iar la 50 cm/s robotul se mută ~6 cm între primul și ultimul punct | istoria `/odom`, interpolată |
| 6. Ce se trimite MPC-ului | doar punctele la cel mult 2,5 m, cu câte un punct pe celulă de 5 cm | `keep_radius`, `voxel` |
| 7. Spatele | se ignoră punctele **din spatele robotului** (opus direcției de mers; când stă, opus feței) aflate la peste 25 cm de marginea lui | `ignore_behind` |

Rezultatul se publică pe `/obstacles`: 100–250 de puncte, în 5–12 ms pe scanare.

**Calibrarea orientării lidarului.** Robotul a făcut două mișcări, 20 cm înainte și o rotire de 90°, măsurate cu Pinpoint. Scanările de dinainte și de după au fost potrivite prin ICP punct-la-punct, adică prin găsirea rotației și translației care suprapun cel mai bine norii de puncte.
- **Înaintarea:** lidarul a văzut 20,0 cm, pe direcția 1,2° din cadrul lui, deci `laser_yaw` = −1,2°.
- **Rotirea:** lidarul a văzut +89,66°, iar Pinpoint-ul +89,8°, deci sensul unghiurilor e același și `laser_flip` = false.

Calibrarea se repetă cu `ros2_ws/sim/calib_lidar.py`.

**De ce filtrul de puncte izolate.** Un singur punct fals, apărut brusc la 3 cm de flancul robotului, a declanșat oprirea de siguranță. Un obiect real dă multe puncte: lidarul are 1080 de raze pe tură, deci ~2 mm între puncte la 30 cm și ~1,7 cm la 3 m. Un obiect de 4 cm, la 30 cm, își păstrează toate cele 25 de puncte.

---

## 8. Stratul de siguranță

**Ce verifică.** La fiecare scanare, pe toate punctele trecute de filtrele 1–3, inclusiv pe cele din spate, se verifică dacă vreun punct intră în dreptunghiul robotului, mărit cu $m$ = 3 cm, mutat cu viteza de acum pe următoarele $H$ = 0,3 s, în pași de 0,05 s:

$$
\exists\, t \in \{0, 0{,}05, \dots, H\},\ \exists\, c:\quad
\big| [R(\omega t)^T (c - \mathbf v_b t)]_x \big| < \tfrac L2 + m \ \ \wedge\ \
\big| [R(\omega t)^T (c - \mathbf v_b t)]_y \big| < \tfrac W2 + m
$$

**Ce face la o detecție:**
- `obstacle_node` publică `stop,<distanța>` pe `/safety/state`;
- puntea trimite **STOP** la ESP32 și nu mai reintră în stream până la rularea următoare;
- MPC-ul se oprește și el.

Puntea oprește robotul și dacă nu primește niciun mesaj pe `/safety/state` timp de 0,5 s, adică dacă lidarul a căzut.

**De ce un strat separat:**
- MPC-ul are constrângeri moi și o rezervă fără obstacole (4.5);
- percepția are latență: 8 Hz, plus calculul;
- stratul de siguranță e simplu, se verifică ușor și nu depinde de optimizare.

**De ce dreptunghi și nu cerc:** un cerc ar fi prea conservator pe laturi, unde ar pierde ~9 cm.

**Acordul cu MPC-ul.** $d_{safe}$ (5) și $H$, $m$ trebuie alese împreună, altfel siguranța oprește traseele normale. Scriptul `sim/sim_siguranta.py` rulează MPC-ul pe hărțile înregistrate și numără de câte ori ar declanșa siguranța.

| d_safe | Siguranța | Opriri pe harta cu două obstacole |
|---|---|---|
| 0,37 m | 0,3 s + 3 cm | 1 (la fel ca pe robot) |
| **0,42 m** | 0,3 s + 3 cm | **0** |

Opririle care au rămas pe robot au fost toate justificate:
- un punct fals, rezolvat de filtrul de puncte izolate;
- un culoar prea îngust între două obstacole, la limita de 0,84 m.

---

## 9. Nivelurile de pe ESP32: PD de poziție și PIDF pe roți

Sunt neschimbate față de v1. Detaliile sunt în documentul anterior, la secțiunile 6–7.

### 9.1 PD de poziție, la 200 Hz

- **Referința:** planul MPC, interpolat liniar după ceasul ESP32. După ultimul punct, ținta rămâne pe poziția lui, cu viteza 0.
- **Măsurarea:** Pinpoint-ul, mutat înainte cu întârzierea lui: $\hat p = p + \hat v\,(t - t_{citire} + 5\,\text{ms})$.

$$
c_{xy} = \operatorname{sat}_{\pm 10\,\text{cm/s}}\big(K_{pos}\,e_{xy} + K_{vel}\,(r_v - \hat v)\big),\qquad
c_\omega = \operatorname{sat}_{\pm 15°/\text{s}}\big(K_{head}\,e_\theta\big)
$$

$$
n_{cmd} = W\big(R(\hat\theta)^T r_v,\ r_\omega\big) + W\big(R(\hat\theta)^T c_{xy},\ c_\omega\big)
$$

| Parametru | Valoare | Cum s-a ales |
|---|---|---|
| $K_{pos}$, $K_{head}$ | 8 (1/s) | trepte pe jos: oscilația apare la 16, s-a ales jumătate |
| **$K_{vel}$** | **0,5** | cu 1,0, D-ul pe viteza Pinpoint (cu zgomot și întârziere) făcea o vibrație de ~6 Hz; cu 0,5 vibrația a scăzut la jumătate, cu aceeași precizie |

### 9.2 PIDF pe fiecare roată, la 200 Hz

$$
P = k_s\operatorname{sgn}(n_t) + k_f n_t + k_a \dot n_t + k_p e + k_i \!\int\! e\,dt,\qquad e = n_t - n,\qquad P \in [-60, 60]\,\%
$$

| Parametru | Valoare |
|---|---|
| $k_p$, $k_i$ | 0,2 %/RPM, 3 %/(RPM·s) |
| $k_f$ | 0,253–0,262 %/RPM, măsurat pe fiecare roată |
| $k_s$ | 3,9–5,3 %, măsurat pe fiecare roată |
| $k_a$ | 0,017 %/(RPM/s) |
| Rampa | 300 RPM/s |

Turația se măsoară din timpul ultimelor 4 fronturi de encoder, cu ~1 RPM zgomot. Semnalul spre drivere e un impuls de $1500 \pm 4{,}5\,P$ µs, generat cu MCPWM.

---

## 10. Legătura Jetson ↔ ESP32

- **Legătura:** USB la 115200 baud. Cadrele sunt codate COBS și au CRC16-CCITT.
- **PLAN** (Jetson → ESP32, 10 Hz): 10 puncte de $(x, y, \theta, v_x, v_y, \omega)$, la 0,1 s distanță, cu $t_0$ dat în **ceasul ESP32**. Decalajul dintre ceasuri se estimează ca minimul diferenței $t_{host} - t_{trimis}$ pe ultimele 2 s, cu împrăștierea de ~2,6 ms.
- **TELE** (ESP32 → Jetson, 50 Hz): poziția, viteza, turațiile, ținta urmărită acum și numărul de cadre greșite.
- **Opririle ESP32-ului:**
  - abaterea de la plan peste **10 cm** sau peste 20°;
  - niciun plan timp de 300 ms;
  - Pinpoint-ul fără date timp de 200 ms.

**Porturile.** ESP32-ul și lidarul au același convertor (CP2102) cu același număr de serie, deci se deosebesc doar după portul USB.
- **`/dev/esp32`** e ESP32-ul, direct în placa Jetson (`KERNELS 1-2.1`).
- **`/dev/rplidar`** e lidarul, în portul 1 al hubului (`1-2.2.1`).
- Regulile sunt în `udev/99-robot.rules`. **Cablurile trebuie să rămână în aceleași porturi.**
- Serviciul `gpsd` e dezactivat, pentru că se potrivea cu convertorul CP2102 și putea prelua porturile.

---

## 11. Parametrii

**MPC (`mpc_node`, în `robot.yaml`)**, plus argumentele de lansare `v_max`, `rpm_max` și `use_lidar`:

| Parametru | Valoare | Rol |
|---|---|---|
| `Ts`, `N`, `n_send` | 0,1 s, 20, 10 | pasul, orizontul de 2 s, câte puncte merg la ESP32 |
| `q_pos`, `q_vel` | [40, 40, 10], [1, 1, 0,3] | ponderile urmăririi |
| `r_acc`, `r_jerk`, `terminal` | [0,05, 0,05, 0,01], [0,2, 0,2, 0,05], 5 | netezimea mișcării |
| `rpm_max` | 190; **170** la rulările cu obstacole (`RPM=170`) | limita roților în plan |
| `v_max` | 0,6 m/s, **viteza totală** (octogon) | |
| `w_max`, `alpha_max` | 2,5 rad/s, 4 rad/s² | |
| `a_max` / `a_max_obs` | 1,5 / **1,0** m/s² | fără / cu obstacole |
| `v_lat_max` | **0,30** m/s, doar cu obstacole | viteza laterală față de traseu |
| `n_obs` | 0, sau **3** cu `use_lidar` | semiplane pe pas |
| `d_safe` | **0,42** m | centrul robotului față de orice punct de obstacol |
| `obs_timeout` | 0,5 s | după atât fără obstacole noi, MPC-ul nu mai trimite planuri |
| `max_detour` | 0,9 m | peste atât, obstacolul e blocaj |
| `governor` | true | referința așteaptă robotul |
| `init_from_plan`, `reset_pos`, `reset_h` | true, 5 cm, 0,15 rad | |

**Fixate în `mpc_core.py`:**
- ferestrele de ocolire: $w_f$ = 1,0 m și $w_b$ = 0,9 m;
- histerezisul părții: 25 cm;
- penalizările: $\rho_1 = 10^5$, $\rho_2 = 10^6$, $\rho_{p1} = 50$, $\rho_{p2} = 500$;
- gruparea obstacolelor la 15 cm;
- TimeGovernor: 8 cm, respectiv 20 cm.

**Percepția și siguranța (`obstacle_node`):**

| Parametru | Valoare |
|---|---|
| `laser_yaw`, `laser_flip` | −0,021 rad, false |
| `r_max`, `keep_radius`, `voxel` | 3,0 m, 2,5 m, 0,05 m |
| `self_margin` | 0,03 m |
| `isolated_radius`, `isolated_min` | 0,05 m, 2 |
| `ignore_behind` | 0,25 m |
| `safety_horizon`, `safety_margin` | 0,3 s, 0,03 m |

**Puntea:** `use_safety` (pornită cu lidarul), `safety_timeout` = 0,5 s, `plan_timeout` = 0,25 s.

---

## 12. Rezultate

### 12.1 Fără obstacole (v1), la 30 cm/s, o tură

| Traseu | Față de traseu, medie / max | Față de formă, max | Unghi max |
|---|---|---|---|
| Elipsă 120 × 70 cm, fața fixă | 0,27 / 1,02 cm | 0,23 cm | 0,19° |
| Elipsă 160 × 90 cm, fața fixă | 0,25 / 0,94 cm | 0,28 cm | 0,17° |
| Elipsă 160 × 90 cm, cu rotire de 360° | 0,24 / 1,00 cm | 0,26 cm | 0,96° |

### 12.2 Cu obstacole (v2), linie dreaptă

Logurile sunt în `ros2_ws/loguri/`: `NUME_tele.csv`, `NUME_mpc.csv`, `NUME_obs.csv` și `NUME_obs.npz`.

| Rulare | Linie / viteză | Obstacole | Rezultat | Margine min | ESP32 vs plan, max | Calcul, med / max |
|---|---|---|---|---|---|---|
| `linie_cutie1` | 1,5 m / 20 cm/s | 1 | gata | 13,8 cm | 4,2 cm | 40 / 94 ms |
| `linie_cutie4` | 2,5 m / 40 | 1 | gata, la 0,3 mm de capăt | 13,9 cm | 2,1 cm | 30 / 54 ms |
| `linie_cutie5_v60` | 2,5 m / 60 | 1 | gata; 181 RPM, la limită | 14,0 cm | 1,3 cm | 29 / 62 ms |
| `linie_2obs_v50` | 2,5 m / 50 | 2 | **oprire de siguranță** (d_safe 0,37) | 5,8 cm | 2,0 cm | 35 / 72 ms |
| `linie_2obs_v50b` | 2,5 m / 50 | 2 | gata (d_safe 0,42), slalom | 11,3 cm | 4,6 cm | 31 / 59 ms |
| `linie3m_v50b`, `c` | 3 m / 50 | 2, prea apropiate | **opriri de siguranță**: culoar îngust, apoi pregătirea în conflict cu siguranța | 3 cm | 8 cm | 43–48 / 74–84 ms |
| `linie3m_v50d`, `e` | 3 m / 50 | 2 | **ESP32 oprit**: calcul de 143–165 ms, roțile la plafon | 5–19 cm | 9,4–9,6 cm | 37–55 / 165 ms |
| `linie3m_v50f` | 3 m / 50 | 2 | **oprire de siguranță**: punct fals izolat | 3 cm | 2,3 cm | 39 / 63 ms |
| `linie3m_v50g` | 3 m / 50 | 2 | gata (filtrul de puncte izolate); lateral 61 cm/s, 203 RPM | 15,6 cm | 7,3 cm | 35 / 105 ms |
| **`linie3m_v50h`** | **3 m / 50** | **2** | **gata: viteză totală + laterală limitate**; lateral 40 cm/s, 171 RPM | **17,5 cm** | **1,9 cm** | **38 / 75 ms** |
| `linie3m_v50_film`, `film2` | 3 m / 50 | 2 | gata, repetat | 16,9–17,3 cm | 1,6–1,9 cm | 37 / 69–80 ms |

**Simulări** (`ros2_ws/sim/`), cu robotul care execută planul perfect:
- un cilindru sau o cutie pe traseu, ori un perete de 40 sau 80 cm: robotul trece la exact $d_{safe}$ și revine pe traseu;
- un perete care blochează tot drumul: robotul se oprește la ~0,41 m și așteaptă;
- `sim_harta_reala.py`, `sim_siguranta.py` și `sim_neted.py` rulează MPC-ul pe hărțile reale înregistrate.

---

## 13. Ce s-a încercat și nu a mers

| Încercarea | Ce s-a întâmplat | Ce a rămas |
|---|---|---|
| Semiplane doar radiale | robotul venit drept spre obstacol era împins înapoi și se oprea | semiplanul lateral (5.4) |
| Partea aleasă după fiecare punct separat | pe un obstacol aflat lângă traseu, robotul ocolea pe partea lungă (61 cm în loc de 30) | partea aleasă pe obstacol, după ocolirea mai scurtă (5.3) |
| Constrângeri doar la cele 3 puncte cele mai apropiate | la un perete lung, robotul trecea prin el | un semiplan lateral pe tot obstacolul |
| Penalizarea încălcării de 2000 | după 4 s în fața unui perete, robotul trecea prin el | $\rho_1 = 10^5$, iar timpul stă pe loc la blocaj |
| Fereastra de pregătire prelungită în linie dreaptă, pe curbe | pe elipsă, un obstacol din altă parte a traseului părea „în față” | încă deschis (15) |
| Distanțe măsurate de-a lungul traseului real | rezultate mai proaste: în simulare, robotul ajungea la 1,5 cm de o cutie | abandonat; s-a revenit la varianta verificată |
| Rampa de revenire și pentru obstacolele din spate | un perete din spatele startului producea un salt lateral la pornire | obstacolele văzute prima dată în spate sunt ignorate, plus `ignore_behind` |
| d_safe 0,37 m | siguranța oprea robotul la 50 cm/s, lângă colțuri | 0,42 m |
| Pregătirea cu penalizarea siguranței | robotul tăia spre un obstacol ca să se pregătească pentru altul | $s_{prep}$ separat și ieftin |
| A doua slăbire pe fiecare pas | calcul de 55 ms la mediană și 165 ms maxim; ESP32 rămânea în urmă | o singură $s_{prep}$, plus limite la fiecare al doilea pas în a doua secundă |
| Limita de viteză pe fiecare axă | ocoliri cu ~1,4 $v_{max}$ și roțile la plafon | viteza totală (octogon) și viteza laterală limitată |
| OSQP | de ~5 ori mai lent decât qpOASES | qpOASES |

---

## 14. Cum se rulează

```bash
cd ~/project_mpc
# v1, fara obstacole:
./ruleaza_mpc.sh elipsa1 elipsa '[60.0, 35.0, 1.0, 0.0]' 30
# v2, cu lidarul, ca la rularile reusite de 19 noiembrie:
LIDAR=1 VMAX=0.6 RPM=170 ./ruleaza_mpc.sh linie3m linie '[300.0, 0.0, 0.0]' 50
# analiza:
python3 ros2_ws/analiza_mpc.py ros2_ws/loguri/linie3m
docker run --rm -v $(pwd)/ros2_ws:/root/ros2_ws jetson-ros-env bash -c \
  'cd /root/ros2_ws && python3 sim/analiza_obstacole.py loguri/linie3m 3.3'
```

| Variabilă | Implicit | Ce face |
|---|---|---|
| `LIDAR=1` | 0 | pornește lidarul, `obstacle_node`, MPC-ul cu obstacole și siguranța |
| `VMAX` | 0,6 | viteza totală maximă, în m/s |
| `RPM` | 190 | limita roților în plan |
| `PORT` / `LIDAR_PORT` | `/dev/esp32` / `/dev/rplidar` | porturile |

**După o repornire a Jetson-ului:**
- rulează `sudo jetson_clocks`, ca procesorul să meargă la frecvența maximă;
- prima pornire a containerului poate dura peste 30 s.

**Spațiul necesar:**
- **pe direcția de mers:** lungimea liniei, plus ~0,5 m după capăt;
- **lateral:** cât cere ocolirea;
- **între două obstacole:** centrul robotului are nevoie de **cel puțin 0,84 m** liberi.

---

## 15. Limitări și pașii următori

1. **Culoarele prea înguste.** Fiecare obstacol e verificat separat: „se poate ocoli?”. Spațiul dintre două obstacole nu e verificat. Dacă e mai îngust decât $2d_{safe}$ = 0,84 m, robotul încearcă să treacă, iar siguranța îl oprește. Ar trebui detectat și tratat ca blocaj, sau ocolite ambele obstacole pe aceeași parte.
2. **Obstacolele de lângă curbe.** Pe elipsă, în simulare, robotul trece la ~0,40 m în loc de 0,42, pentru că fereastra de pregătire e prelungită în linie dreaptă. Trebuie o anticipare de-a lungul traseului real. Prima încercare a eșuat (13).
3. **Obstacolele care se mișcă.** Fiecare scanare e tratată ca o imagine fixă. Pentru oameni ar trebui urmărirea și predicția mișcării lor.
4. **Nu există hartă și nici planificator global.** MPC-ul se uită doar 2 s înainte, deci un obstacol mare poate duce la blocaj chiar dacă există un drum în jurul lui. Pașii următori ar fi `slam_toolbox` și un A* / Hybrid-A*.
5. **QP-ul de rezervă nu are obstacole** (4.5). Nu s-a folosit niciodată, dar ar trebui să conțină măcar semiplanele de siguranță.
6. **Viteza.** La 60 cm/s cu o singură cutie, roțile ajung la 181 RPM. Mai repede ar trebui o limită de putere mai mare (`MAX_POWER`), reglată din nou pe suport.
7. **Calculul.** Maximul de 70–80 ms e aproape de bugetul de 100 ms. Variante: QP cu hot-start, prin interfața directă qpOASES, nu prin CasADi; N = 15; sau constrângerile construite în C++.
8. **Unirea în `main` și push** pe GitHub.

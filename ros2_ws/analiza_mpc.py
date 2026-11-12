"""Analiza unei rulari MPC: python3 analiza_mpc.py loguri/NUME [a_cm b_cm]
Citeste NUME_tele.csv si NUME_mpc.csv. Cu a, b: si abaterea fata de forma elipsei."""
import csv, math, sys
base = sys.argv[1]
t = list(csv.DictReader(open(base + '_tele.csv')))
m = list(csv.DictReader(open(base + '_mpc.csv')))
f = lambda a, k: float(a[k])
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
s = lambda e: 'medie %.2f, max %.2f' % (sum(e) / len(e), max(e))
e1 = [math.hypot(f(a, 'x') - f(a, 'ref_x'), f(a, 'y') - f(a, 'ref_y')) * 100 for a in t if int(a['status']) & 8]
eh1 = [abs(wrap(f(a, 'h') - f(a, 'ref_h'))) * 57.3 for a in t if int(a['status']) & 8]
mv = [a for a in m if f(a, 'tau') >= 0]
e2 = [math.hypot(f(a, 'mx') - f(a, 'rx'), f(a, 'my') - f(a, 'ry')) * 100 for a in mv]
eh2 = [abs(f(a, 'mh') - f(a, 'rh')) * 57.3 for a in mv]
print('ESP32 fata de plan:        %s cm, unghi %s grd' % (s(e1), s(eh1)))
print('masurat fata de referinta: %s cm, unghi %s grd' % (s(e2), s(eh2)))
if len(sys.argv) > 3:
    A, B = float(sys.argv[2]) / 100, float(sys.argv[3]) / 100
    us = [i * 2 * math.pi / 2000 for i in range(2000)]
    e3 = [min(math.hypot(f(a, 'x') - A * math.sin(u), f(a, 'y') - B * (1 - math.cos(u))) for u in us) * 100
          for a in t[::2] if int(a['status']) & 8]
    print('fata de forma elipsei:     %s cm' % s(e3))
xs = [f(a, 'x') * 100 for a in t]; ys = [f(a, 'y') * 100 for a in t]
l = t[-1]
print('x %.1f..%.1f, y %.1f..%.1f cm; final x %.2f y %.2f cm, unghi %.2f grd'
      % (min(xs), max(xs), min(ys), max(ys), f(l, 'x') * 100, f(l, 'y') * 100, wrap(f(l, 'h')) * 57.3))
rpm_meas = max(max(abs(f(a, 'rpm%d' % i)) for i in range(1, 5)) for a in t)
ms = sorted(f(a, 'solve_ms') for a in m)
print('planuri %d, rezolvare mediana %.1f ms, max %.1f ms; RPM max in plan %.0f, masurat %.0f; porniri din masurare %d; %s'
      % (len(m), ms[len(ms) // 2], ms[-1], max(f(a, 'rpm') for a in m), rpm_meas,
         sum(int(a['reset']) for a in m[1:]), sorted(set(a['used'] for a in m))))
dur = [f(a, 'tau') for a in m]
print('durata traseului (tau la ultimul plan): %.1f s' % max(dur))

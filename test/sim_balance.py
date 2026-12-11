#!/usr/bin/env python3
"""
Simulasi robot self-balancing (pendulum terbalik beroda) untuk memilih dan menguji gain firmware.

Model (Lagrange, tanpa linearisasi):
  koordinat: phi = putaran roda, th = kemiringan badan (positif = condong ke depan)
  A*phi'' + B(th)*th'' - mb*R*l*sin(th)*th'^2 = T
  B(th)*phi'' + C*th'' - mb*g*l*sin(th)       = -T
  A = (mw+mb)R^2 + Iw + Jr ; B = mb*R*l*cos(th) - Jr ; C = Ib + mb*l^2 + Jr
Motor TT (rata-rata PWM, dua motor): T = 2*(k1*V - k2*w_rel) - gesekan Coulomb,
  V = duty*(Vbat - drop_L293D), w_rel = phi' - th'
Sensor: gyro (noise + bias), akselerometer (noise + error akibat percepatan), complementary filter 200 Hz,
        delay 2 ms, PWM 8 bit, deadzone, pembatasan sama dengan firmware.

SEMUA ANGKA MASSA/MOTOR ADALAH ESTIMASI (lihat README). Simulasi ini menguji ROBUSTNESS terhadap
ketidakpastian itu, bukan membuktikan nilai pasti.

Pakai:  python3 test/sim_balance.py            -> laporan robustness untuk gain di firmware
        python3 test/sim_balance.py search     -> grid search Kp/Kd/Ki
"""
import math, random, sys, itertools

g = 9.81
R = 0.0325            # jari-jari roda (m)
AX = 32.5             # tinggi as roda dari dasar (mm)

# ---------- massa komponen (g) dan tinggi pusat (mm dari dasar), layout A (baterai di Tier 3) ----------
# volume STL nyata: Tier1=39.24 cm3, Tier2=40.02 cm3, Tier3=38.46 cm3, Bracket=3.82 cm3 x2
# Z dari assembly STL: Tier1~42.1 mm, Tier2~93.0 mm, Tier3~141.0 mm; driver L293D mini ~14 g
BODY = [("motor TT x2", 60, 54.0), ("bracket x2", 7.6, 48.0), ("Tier1", 35.0, 42.1), ("Tier2", 35.7, 93.0),
        ("standoff bawah", 4, 68.5), ("L293D mini", 14.0, 54.0), ("LM2596", 10, 52.0), ("IMU", 2.5, 98.0),
        ("kabel", 15, 80.0), ("kapasitor+saklar", 8, 96.0), ("baut+mur", 12, 88.0),
        ("ESP32+adaptor", 35, 106.0), ("baterai 2x18650+holder", 104, 154.0),
        ("Tier3", 34.3, 141.0), ("standoff atas", 4, 117.0)]
WHEELS_M = 44.0       # g, dua roda


def body_params(mass_scale=1.0):
    mb = sum(m for _, m, _ in BODY) * mass_scale / 1000.0
    zc = sum(m * z for _, m, z in BODY) / sum(m for _, m, _ in BODY)
    l = (zc - AX) / 1000.0
    J_axle = sum(m * ((z - AX) / 1000.0) ** 2 for _, m, z in BODY) / 1000.0 * mass_scale
    J_axle *= 1.1                       # +10 % untuk inersia tiap komponen terhadap pusatnya sendiri
    Ib = J_axle - mb * l * l
    return mb, l, Ib


class P:      # parameter satu skenario
    def __init__(s, **k):
        s.mass_scale = 1.0
        s.Tstall6 = 0.0785       # N.m per motor di 6 V (0.8 kgf.cm, ASUMSI; datasheet bisa 0.4)
        s.w0_6 = 21.0            # rad/s tanpa beban di 6 V (~200 rpm)
        s.Jr_scale = 1.0         # inersia rotor terpantul (ASUMSI)
        s.vbat = 7.4
        s.drop = 2.6             # drop L293D tipikal V_OH+V_OL (V)
        s.fric = 0.18            # gesekan Coulomb gearbox sebagai fraksi stall
        s.trim_err = 0.0         # deg, selisih trim firmware vs titik seimbang sebenarnya
        s.gyro_bias = 0.0        # dps, bias sisa setelah kalibrasi
        s.delay_ms = 2
        s.gyro_noise = 0.1       # dps (1 sigma), MPU6500 DLPF 41 Hz
        s.acc_noise = 0.5        # deg (1 sigma)
        s.init_tilt = 3.0        # deg
        s.push = 0.5             # rad/s kick pada th' di t = 3 s
        s.t_end = 12.0
        s.seed = 1
        for a, b in k.items():
            setattr(s, a, b)


def nominal_motor_model():
    """Parameter NOMINAL yang dipakai penaksir kecepatan roda di firmware (bukan parameter 'asli' skenario)."""
    n = P()
    mb, l, Ib = body_params(1.0)
    mw = WHEELS_M / 1000.0
    Iw = 2 * 0.8 * (WHEELS_M / 2000.0) * R * R
    Jr = 2 * 1.8e-7 * 48 * 48
    A = (mw + mb) * R * R + Iw + Jr
    return dict(k1=n.Tstall6 / 6.0, k2=n.Tstall6 / n.w0_6, Tc=n.fric * n.Tstall6, A=A, drop=n.drop)


def simulate(p, Kp, Ki, Kd, dz=60, tau=0.25, fall_deg=35.0, adapt=0.0, verbose=False, Kv=0.0, vclip=15.0, kt=0.0):
    rnd = random.Random(p.seed)
    mb, l, Ib = body_params(p.mass_scale)
    mw = WHEELS_M / 1000.0
    Iw = 2 * 0.8 * (WHEELS_M / 2000.0) * R * R
    N = 48
    Jr = 2 * 1.8e-7 * N * N * p.Jr_scale
    A = (mw + mb) * R * R + Iw + Jr
    C = Ib + mb * l * l + Jr
    k1 = p.Tstall6 / 6.0
    k2 = p.Tstall6 / p.w0_6
    Tc = p.fric * p.Tstall6

    dt = 0.001
    ctrl_every = 5
    th = math.radians(p.init_tilt + p.trim_err)   # sudut absolut; titik seimbang sebenarnya = 0
    thd = 0.0
    phid = 0.0
    x = 0.0
    # estimator
    est = th
    alpha_cf = tau / (tau + ctrl_every * dt)
    integ = 0.0
    trim = 0.0            # trim firmware, relatif terhadap titik seimbang SEBENARNYA: sudut ukur = th_est
    trim_fw = math.radians(p.trim_err)  # firmware mengira tegak di sudut ini (sama dengan error trim)
    queue = [0.0] * max(p.delay_ms, 1)
    u_cmd = 0.0
    fell = False
    sat = 0
    steps_ctrl = 0
    maxth = 0.0
    thdd_prev_s = 0.0
    out_f = 0.0
    xs = []
    nm = nominal_motor_model()
    vhat = 0.0            # taksiran kecepatan putar roda (rad/s), dari model motor
    duty_applied = 0.0
    n = int(p.t_end / dt)
    adapt_trim = 0.0
    push_done = False
    acc_s = 0.0
    for i in range(n):
        t = i * dt
        if not push_done and t >= 3.0:
            thd += p.push
            push_done = True
        if i % ctrl_every == 0:
            # ---- sensor ----
            gyro = math.degrees(thd) + p.gyro_bias + rnd.gauss(0, p.gyro_noise)
            acc_angle = th - acc_s / g + math.radians(rnd.gauss(0, p.acc_noise))
            est = alpha_cf * (est + math.radians(gyro) * ctrl_every * dt) + (1 - alpha_cf) * acc_angle
            # ---- kontrol (sama dengan firmware) ----
            ang_deg = math.degrees(est)
            err = ang_deg - math.degrees(trim_fw) - adapt_trim
            integ += Ki * err * ctrl_every * dt
            integ = max(-80.0, min(80.0, integ))
            # penaksir kecepatan roda: persamaan roda dijalankan dengan masukan V (diketahui) dan gyro
            Vh = duty_applied * (p.vbat - nm['drop']) if duty_applied != 0 else 0.0
            wr = vhat - math.radians(gyro)
            Th = 2 * (nm['k1'] * Vh - nm['k2'] * wr) - 2 * nm['Tc'] * math.tanh(wr / 0.3)
            vhat += (Th / nm['A']) * ctrl_every * dt
            vhat = max(-vclip, min(vclip, vhat))
            adapt_trim += kt * vhat * ctrl_every * dt        # trim otomatis: deg per (rad/s) per detik
            adapt_trim = max(-3.0, min(3.0, adapt_trim))
            out = Kp * err + integ + Kd * gyro + Kv * vhat
            out_f = 0.98 * out_f + 0.02 * out
            if adapt:
                adapt_trim += adapt * out_f * ctrl_every * dt
                adapt_trim = max(-3.0, min(3.0, adapt_trim))
            u = out / 255.0
            if abs(out) < 2.0:
                u = 0.0
            u = max(-1.0, min(1.0, u))
            a = abs(u)
            duty = 0.0
            if a > 0.01:
                duty = min(255, int(dz + (255 - dz) * a)) / 255.0
                # kompensasi tegangan baterai: duty sebanding 1/(Vbat - drop_L293D), drop nominal 2.6 V
                duty = min(1.0, duty * (7.4 - 2.6) / max(p.vbat - 2.6, 2.5))
            if abs(out) > 255 * 0.98:
                sat += 1
            steps_ctrl += 1
            u_cmd = math.copysign(duty, u)
            duty_applied = u_cmd
            if abs(ang_deg - math.degrees(trim_fw)) > fall_deg:
                fell = True
                break
        queue.append(u_cmd)
        u_apply = queue.pop(0)
        V = u_apply * (p.vbat - p.drop) if abs(u_apply) > 0 else 0.0
        wrel = phid - thd
        T = 2 * (k1 * V - k2 * wrel)
        T -= 2 * Tc * math.tanh(wrel / 0.3)
        # persamaan gerak
        s, c = math.sin(th), math.cos(th)
        B = mb * R * l * c - Jr
        r1 = T + mb * R * l * s * thd * thd
        r2 = mb * g * l * s - T
        det = A * C - B * B
        phidd = (r1 * C - B * r2) / det
        thdd = (A * r2 - B * r1) / det
        phid += phidd * dt
        thd += thdd * dt
        th += thd * dt
        x += R * phid * dt
        acc_s = R * phidd + (AX * 0 + 0.068) * thdd      # percepatan IMU (tinggi ~68 mm dari as)
        maxth = max(maxth, abs(th - math.radians(p.trim_err) * 0))
        if abs(th) > math.radians(60):
            fell = True
            break
        if i % 100 == 0:
            xs.append((t, math.degrees(th), x, phid))
    tail = [s for s in xs if s[0] > p.t_end - 3.0]
    rms = math.sqrt(sum(s[1] ** 2 for s in tail) / max(len(tail), 1)) if tail else 99
    return dict(fell=fell, maxth=math.degrees(maxth), x=x, rms_tail=rms,
                sat=sat / max(steps_ctrl, 1), speed=(xs[-1][3] * R if xs else 0.0))


def scenarios():
    S = [("nominal", P())]
    S += [("stall 0.4 kgf.cm (motor lemah)", P(Tstall6=0.0392)),
          ("stall 1.0 kgf.cm", P(Tstall6=0.098)),
          ("baterai 6.6 V", P(vbat=6.6)),
          ("baterai 8.4 V", P(vbat=8.4)),
          ("massa +20 %", P(mass_scale=1.2)),
          ("massa -20 %", P(mass_scale=0.8)),
          ("inersia rotor x2", P(Jr_scale=2.0)),
          ("inersia rotor x0.5", P(Jr_scale=0.5)),
          ("trim salah +1.5 deg", P(trim_err=1.5)),
          ("trim salah -1.5 deg", P(trim_err=-1.5)),
          ("bias gyro 0.5 dps", P(gyro_bias=0.5)),
          ("delay 5 ms", P(delay_ms=5)),
          ("tilt awal 8 deg", P(init_tilt=8.0)),
          ("dorongan 1.0 rad/s", P(push=1.0)),
          ("drop L293D 3.2 V + batt 6.8", P(drop=3.2, vbat=6.8))]
    return S


def report(Kp, Ki, Kd, dz=65, adapt=0.0, quiet=False, Kv=65.0, kt=-1.0, tau=0.25):
    ok = 0
    rows = []
    for name, p in scenarios():
        p.t_end = 20.0
        r = simulate(p, Kp, Ki, Kd, dz, tau=tau, adapt=adapt, Kv=Kv, kt=kt)
        good = (not r["fell"]) and r["maxth"] < 30 and r["rms_tail"] < 3.0
        ok += good
        rows.append((name, good, r))
    if not quiet:
        print(f"Kp={Kp} Ki={Ki} Kd={Kd} Kv={Kv} kt={kt} dz={dz}  ->  lulus {ok}/{len(rows)}")
        for name, good, r in rows:
            print(f"  {'OK  ' if good else 'GAGAL'} {name:34s} jatuh={str(r['fell']):5s} th_maks={r['maxth']:5.1f}  "
                  f"rms_akhir={r['rms_tail']:5.2f}  geser={r['x']*100:7.1f} cm  jenuh={r['sat']*100:4.1f}%")
    return ok, rows


if __name__ == "__main__":
    mb, l, Ib = body_params()
    print(f"Badan: mb={mb*1000:.0f} g, CoG di atas as l={l*1000:.0f} mm, Ib={Ib*1e3:.2f} g.m2*1e-3, "
          f"laju jatuh sqrt(g/l)={math.sqrt(g/l):.1f} rad/s (tc {1000/math.sqrt(g/l):.0f} ms)")
    if len(sys.argv) > 1 and sys.argv[1] == "search":
        best = []
        for Kp in (20, 30, 40, 60):
            for Kd in (0.8, 1.5, 2.5):
                for Ki in (0, 40, 80, 150):
                    ok, _ = report(Kp, Ki, Kd, quiet=True)
                    best.append((ok, Kp, Ki, Kd))
        best.sort(reverse=True)
        for b in best[:12]:
            print("lulus %2d/%d  Kp=%g Ki=%g Kd=%g" % (b[0], len(scenarios()), b[1], b[2], b[3]))
    else:
        Kp = float(sys.argv[1]) if len(sys.argv) > 1 else 125
        Ki = float(sys.argv[2]) if len(sys.argv) > 2 else 0
        Kd = float(sys.argv[3]) if len(sys.argv) > 3 else 4.0
        Kv = float(sys.argv[4]) if len(sys.argv) > 4 else 65
        report(Kp, Ki, Kd, Kv=Kv)

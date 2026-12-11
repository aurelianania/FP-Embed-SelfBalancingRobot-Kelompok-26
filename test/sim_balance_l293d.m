%% =========================================================================
%  FP Praktikum Sistem Tertanam 2026/2027 - Self-Balancing Robot
%  Simulasi MATLAB: Model CAD v8 (STL) + Driver L293D + Kontroler vhat/Kv
%
%  Cara pakai:
%    Buka di MATLAB (tidak butuh toolbox tambahan), lalu klik Run (F5).
%    Menghasilkan:
%      - Ringkasan massa, CoG, inersia dari volume/koordinat STL CAD v8
%      - Matriks state-space terlinearisasi (A, B) & pole open/closed-loop
%      - Figure 1: Scope nonlinear 2x2 (Pitch, Posisi/vhat, PWM, Arus & Termal L293D)
%      - Figure 2: Peta Pole s-Plane (Open-loop vs PID Biasa vs Kp/Kd/Kv)
%      - Laporan uji ketahanan 16 skenario di Command Window
% =========================================================================
clear; clc; close all;

%% 1. PARAMETER FISIKA DARI CAD v8 (STL) + DRIVER L293D
g  = 9.81;      % gravitasi (m/s^2)
R  = 0.0325;    % jari-jari roda 65 mm (m)
AX = 32.5;      % tinggi as roda dari lantai (mm)

% Tabel komponen badan: {nama, massa_g, z_mm, dy_m, dz_m}
% Volume STL terukur: Tier1=39.24 cm3, Tier2=40.02 cm3, Tier3=38.46 cm3, Bracket=3.82 cm3 x2
% Z diukur dari SEMUA_TIER_assembly_referensi.stl; L293D mini ~14 g (bukan L298N 28 g)
BODY = {
    'Motor TT 1:48 x2',         60.0,  54.0, 0.020, 0.022;
    'Bracket motor TT x2 (CAD)', 7.6,  48.0, 0.046, 0.015;
    'Tier 1 plate (39.24 cm3)', 35.0,  42.1, 0.084, 0.0075;
    'Tier 2 plate (40.02 cm3)', 35.7,  93.0, 0.084, 0.004;
    'Tier 3 plate (38.46 cm3)', 34.3, 141.0, 0.084, 0.004;
    'Standoff bawah x4',         4.0,  68.5, 0.060, 0.045;
    'Standoff atas x4',          4.0, 117.0, 0.060, 0.044;
    'L293D mini module',        14.0,  54.0, 0.045, 0.018;
    'LM2596 buck',              10.0,  52.0, 0.043, 0.014;
    'MPU6500 IMU',               2.5,  98.0, 0.020, 0.005;
    'ESP32 + screw adapter',    35.0, 106.0, 0.055, 0.020;
    'Kabel + zip-tie',          15.0,  80.0, 0.060, 0.050;
    'Kapasitor + saklar',        8.0,  96.0, 0.030, 0.020;
    'Baut + mur',               12.0,  88.0, 0.060, 0.080;
    'Baterai 2x18650 + holder',104.0, 154.0, 0.042, 0.022;
};
WHEELS_M = 44.0; % gram (2 roda)

phys = compute_physics(BODY, WHEELS_M, R, AX, 1.0);
fprintf('=== SIFAT MASSA & INERSIA (CAD v8 + L293D) ===\n');
fprintf('Massa badan (mb)   : %.1f g  | Total robot : %.1f g\n', phys.mb*1e3, phys.mTotal*1e3);
fprintf('Tinggi CoG (zc)    : %.1f mm | Di atas as l: %.1f mm\n', phys.zc, phys.l*1e3);
fprintf('Inersia badan (Ib) : %.3e kg.m^2\n', phys.Ib);
fprintf('A = %.7f | B = %.7f | C = %.7f kg.m^2\n', phys.A, phys.B, phys.C);
fprintf('Laju jatuh sqrt(g/l): %.2f rad/s (tau_fall = %.0f ms)\n\n', sqrt(g/phys.l), 1000/sqrt(g/phys.l));

%% 2. ANALISIS STATE-SPACE TERLINEARISASI (A, B) & POLE MAP
Tstall6 = 0.0785; % N.m @ 6V (asumsi 0.8 kgf.cm)
w0_6    = 21.0;   % rad/s @ 6V (~200 rpm)
k1 = Tstall6 / 6.0;
k2 = Tstall6 / w0_6;
detM = phys.A * phys.C - phys.B^2;
mgl  = phys.mb * g * phys.l;

% State x = [theta; theta_dot; phi_dot], input u = V_motor (Volt)
a21 =  phys.A * mgl / detM;
a22 = -(phys.A + phys.B) * 2 * k2 / detM;
a23 =  (phys.A + phys.B) * 2 * k2 / detM;
a31 = -phys.B * mgl / detM;
a32 =  (phys.C + phys.B) * 2 * k2 / detM;
a33 = -(phys.C + phys.B) * 2 * k2 / detM;
b2  = -(phys.A + phys.B) * 2 * k1 / detM;
b3  =  (phys.C + phys.B) * 2 * k1 / detM;

A_ol = [0, 1, 0; a21, a22, a23; a31, a32, a33];
B_V  = [0; b2; b3];

% Slope efektif Volt per hitungan PWM (Vbat=7.4V, L293D drop=2.6V, dz=65)
slopeV = ((255 - 65) / 255) * (7.4 - 2.6) / 255;

% Pole Open-Loop & Closed-Loop
p_ol   = eig(A_ol);
p_pid1 = eig(A_ol + B_V * (slopeV * [22*180/pi,  0.65*180/pi,  0]));  % PID biasa referensi
p_pid2 = eig(A_ol + B_V * (slopeV * [125*180/pi, 4.0*180/pi,   0]));  % PD tinggi tanpa Kv
p_l293 = eig(A_ol + B_V * (slopeV * [125*180/pi, 4.0*180/pi,  65]));  % L293D + Kv

fprintf('=== ANALISIS POLE STATE-SPACE (x = [th, th_dot, phi_dot]) ===\n');
print_poles('Open-loop (tanpa kontrol)       ', p_ol);
print_poles('PID biasa (Kp=22, Kd=0.65, Kv=0)', p_pid1);
print_poles('PD tinggi (Kp=125, Kd=4.0, Kv=0)', p_pid2);
print_poles('L293D + Kv (Kp=125,Kd=4.0,Kv=65)', p_l293);
fprintf('\n');

%% 3. SIMULASI NONLINEAR (1000 Hz plant + 200 Hz firmware diskrit)
cfg.Kp = 125.0; cfg.Ki = 0.0; cfg.Kd = 4.0; cfg.Kv = 65.0;
cfg.kt = -1.0;  cfg.dz = 65;  cfg.tau = 0.25; cfg.dropFw = 2.6;

sc_nom = default_scenario(); sc_nom.init_tilt = 5.0; sc_nom.push = 0.5; sc_nom.t_end = 12.0;
sc_rem = default_scenario(); sc_rem.init_tilt = 1.0; sc_rem.push = 0.0; sc_rem.t_end = 12.0; sc_rem.remote_lean = 2.5;
sc_wst = default_scenario(); sc_wst.init_tilt = 5.0; sc_wst.push = 0.5; sc_wst.drop = 3.2; sc_wst.vbat = 6.8; sc_wst.t_end = 12.0;

cfg_pid = cfg; cfg_pid.Kp = 22.0; cfg_pid.Kd = 0.65; cfg_pid.Kv = 0.0; cfg_pid.kt = 0.0;

res_nom = simulate_nonlinear(BODY, WHEELS_M, R, AX, sc_nom, cfg);
res_rem = simulate_nonlinear(BODY, WHEELS_M, R, AX, sc_rem, cfg);
res_wst = simulate_nonlinear(BODY, WHEELS_M, R, AX, sc_wst, cfg);
res_pid = simulate_nonlinear(BODY, WHEELS_M, R, AX, sc_nom, cfg_pid);

%% 4. FIGURE 1: SCOPE NONLINEAR 2x2 (NOMINAL, REMOTE, WORST-CASE L293D)
figure('Name','SBR L293D Nonlinear Scope','Color','w','Position',[60 60 1120 720]);

subplot(2,2,1); hold on; grid on;
plot(res_nom.t, res_nom.th_deg, 'b-', 'LineWidth', 1.6);
plot(res_wst.t, res_wst.th_deg, 'm--', 'LineWidth', 1.3);
plot(res_rem.t, res_rem.th_deg, 'g-', 'LineWidth', 1.3);
plot(res_pid.t, res_pid.th_deg, 'r:', 'LineWidth', 1.5);
ylim([-35 35]); xlabel('Waktu (s)'); ylabel('Pitch \theta (deg)');
title('Respon Sudut Pitch (Tilt awal 5^\circ + Push t=3 s)');
legend('Nominal L293D (2.6V)','Worst-Case (Drop 3.2V, 6.8V)','Remote Maju (t=3..7s)','PID Biasa (Jatuh)','Location','best');

subplot(2,2,2); hold on; grid on;
yyaxis left;
plot(res_nom.t, res_nom.x*100, 'b-', 'LineWidth', 1.5);
plot(res_rem.t, res_rem.x*100, 'g-', 'LineWidth', 1.4);
ylabel('Posisi x (cm)');
yyaxis right;
plot(res_nom.t, res_nom.phid, 'k-', 'LineWidth', 1.1);
plot(res_nom.t, res_nom.vhat, 'c--', 'LineWidth', 1.2);
ylabel('Kecepatan roda (rad/s)');
xlabel('Waktu (s)');
title('Posisi & Akurasi Estimator Kecepatan Roda (\phi'' vs vhat)');
legend('x Nominal','x Remote','\phi'' Nyata','vhat Estimator','Location','best');

subplot(2,2,3); hold on; grid on;
plot(res_nom.t, res_nom.duty*100, 'b-', 'LineWidth', 1.5);
plot(res_wst.t, res_wst.duty*100, 'm--', 'LineWidth', 1.3);
ylim([-105 105]); xlabel('Waktu (s)'); ylabel('Duty PWM (%)');
title('Sinyal Kontrol PWM (Kompensasi Vbat & Deadzone)');
legend('Nominal L293D','Worst-Case L293D','Location','best');

subplot(2,2,4); hold on; grid on;
yyaxis left;
plot(res_nom.t, res_nom.I_mot, 'b-', 'LineWidth', 1.5);
yline(0.6, 'r--', '0.6 A L293D Kontinyu', 'LineWidth', 1.2);
yline(1.2, 'k:', '1.2 A Peak', 'LineWidth', 1.1);
ylabel('Arus per Motor I (A)'); ylim([0 1.35]);
yyaxis right;
plot(res_nom.t, res_nom.P_ic, 'Color', [0.9 0.45 0], 'LineWidth', 1.3);
ylabel('Disipasi Total L293D (W)');
xlabel('Waktu (s)');
title(sprintf('Arus & Disipasi L293D (I_{rms}=%.2f A, I_{max}=%.2f A)', res_nom.Irms, res_nom.Imax));

%% 5. FIGURE 2: PETA POLE s-PLANE
figure('Name','SBR L293D Pole Map','Color','w','Position',[140 120 760 520]);
hold on; grid on;
xline(0, 'k--', 'LineWidth', 1.2); yline(0, 'k:', 'LineWidth', 0.8);
fill([0 12 12 0], [-32 -32 32 32], [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.5);
plot(real(p_ol),   imag(p_ol),   'ks', 'MarkerSize', 10, 'LineWidth', 1.8);
plot(real(p_pid1), imag(p_pid1), 'rx', 'MarkerSize', 11, 'LineWidth', 2.0);
plot(real(p_pid2), imag(p_pid2), 'm^', 'MarkerSize', 10, 'LineWidth', 1.8);
plot(real(p_l293), imag(p_l293), 'bo', 'MarkerSize', 10, 'MarkerFaceColor', 'b');
xlim([-22 11]); ylim([-30 30]);
xlabel('Real (\sigma) [rad/s]'); ylabel('Imaginary (j\omega) [rad/s]');
title('Peta Pole s-Plane (Kanan = Tidak Stabil, Kiri = Stabil)');
legend('Batas Stabil','Sumbu Real','Zona Tidak Stabil (RHP)', ...
       'Open-Loop (+8.01)','PID Biasa (+3.58)','PD Tinggi tanpa Kv (+0.61)','L293D + Kv (Semua LHP)', ...
       'Location','northwest');

%% 6. UJI KETAHANAN 16 SKENARIO (COMMAND WINDOW)
scens = build_16_scenarios();
pass_cnt = 0;
fprintf('=== UJI KETAHANAN 16 SKENARIO (L293D: Kp=%.0f Kd=%.1f Kv=%.0f dz=%d) ===\n', ...
        cfg.Kp, cfg.Kd, cfg.Kv, cfg.dz);
for k = 1:size(scens,1)
    name = scens{k,1};
    sc   = scens{k,2};
    r    = simulate_nonlinear(BODY, WHEELS_M, R, AX, sc, cfg);
    ok   = (~r.fell) && (r.maxth < 30) && (r.rms_tail < 3.0);
    pass_cnt = pass_cnt + ok;
    fprintf('  %-4s %-32s maxTh=%5.1f deg  rms=%4.2f  x=%6.1f cm  Irms=%.2f A  Imax=%.2f A\n', ...
            tern(ok,'OK','FAIL'), name, r.maxth, r.rms_tail, r.x(end)*100, r.Irms, r.Imax);
end
fprintf('TOTAL LULUS: %d / %d skenario.\n', pass_cnt, size(scens,1));

%% ==================== FUNGSI BANTU ====================
function phys = compute_physics(BODY, WHEELS_M, R, AX, mass_scale)
    m_arr  = cell2mat(BODY(:,2)) * mass_scale;
    z_arr  = cell2mat(BODY(:,3));
    dy_arr = cell2mat(BODY(:,4));
    dz_arr = cell2mat(BODY(:,5));
    mb = sum(m_arr) / 1000.0;
    zc = sum(m_arr .* z_arr) / sum(m_arr);
    l  = (zc - AX) / 1000.0;
    J_axle = 0;
    for i = 1:numel(m_arr)
        mk = m_arr(i) / 1000.0;
        I_self = mk * (dy_arr(i)^2 + dz_arr(i)^2) / 12.0;
        J_axle = J_axle + I_self + mk * ((z_arr(i) - AX)/1000.0)^2;
    end
    Ib = J_axle - mb * l^2;
    mw = WHEELS_M / 1000.0;
    Iw = 2 * 0.8 * (WHEELS_M / 2000.0) * R^2;
    Jr = 2 * 1.8e-7 * 48^2;
    phys.mb = mb; phys.zc = zc; phys.l = l; phys.Ib = Ib;
    phys.mw = mw; phys.Iw = Iw; phys.Jr = Jr;
    phys.mTotal = mb + mw;
    phys.A = (mw + mb)*R^2 + Iw + Jr;
    phys.B = mb*R*l - Jr;
    phys.C = Ib + mb*l^2 + Jr;
end

function sc = default_scenario()
    sc.mass_scale  = 1.0;
    sc.Tstall6     = 0.0785;
    sc.w0_6        = 21.0;
    sc.Jr_scale    = 1.0;
    sc.vbat        = 7.4;
    sc.drop        = 2.6;   % L293D tipikal
    sc.fric        = 0.18;
    sc.trim_err    = 0.0;
    sc.gyro_bias   = 0.0;
    sc.delay_ms    = 2;
    sc.gyro_noise  = 0.1;
    sc.acc_noise   = 0.5;
    sc.init_tilt   = 3.0;
    sc.push        = 0.5;
    sc.remote_lean = 0.0;
    sc.t_end       = 20.0;
end

function res = simulate_nonlinear(BODY, WHEELS_M, R, AX, sc, cfg)
    rng(1);
    g = 9.81;
    pReal = compute_physics(BODY, WHEELS_M, R, AX, sc.mass_scale);
    pNom  = compute_physics(BODY, WHEELS_M, R, AX, 1.0);
    JrS = pReal.Jr * sc.Jr_scale;
    AS  = (pReal.mw + pReal.mb)*R^2 + pReal.Iw + JrS;
    CS  = pReal.Ib + pReal.mb*pReal.l^2 + JrS;

    k1S = sc.Tstall6 / 6.0; k2S = sc.Tstall6 / sc.w0_6; TcS = sc.fric * sc.Tstall6;
    k1N = 0.0785 / 6.0;     k2N = 0.0785 / 21.0;        TcN = 0.18 * 0.0785;

    dt = 0.001; ctrl_every = 5;
    N  = floor(sc.t_end / dt);
    th = deg2rad(sc.init_tilt + sc.trim_err);
    thd = 0; phid = 0; x = 0;
    est = th;
    alpha_cf = cfg.tau / (cfg.tau + ctrl_every*dt);
    integ = 0; trim_fw = deg2rad(sc.trim_err);
    q = zeros(1, max(sc.delay_ms, 1));
    u_cmd = 0; duty_app = 0; vhat = 0; adapt_trim = 0; lean = 0; acc_s = 0;
    fell = false; push_done = false; maxth = 0;

    M = floor(N / 5);
    res.t = zeros(1,M); res.th_deg = zeros(1,M); res.x = zeros(1,M);
    res.phid = zeros(1,M); res.vhat = zeros(1,M); res.duty = zeros(1,M);
    res.I_mot = zeros(1,M); res.P_ic = zeros(1,M);
    idx = 0; i2_sum = 0; imax = 0;

    for i = 1:N
        t = (i-1)*dt;
        if ~push_done && t >= 3.0
            thd = thd + sc.push;
            push_done = true;
        end
        if mod(i-1, ctrl_every) == 0
            gyro = rad2deg(thd) + sc.gyro_bias + randn()*sc.gyro_noise;
            acc_ang = th - acc_s/g + deg2rad(randn()*sc.acc_noise);
            est = alpha_cf*(est + deg2rad(gyro)*ctrl_every*dt) + (1 - alpha_cf)*acc_ang;

            % Remote lean (t=3..7s jika aktif)
            wantLean = 0;
            if sc.remote_lean ~= 0 && t >= 3.0 && t <= 7.0
                wantLean = sc.remote_lean;
            end
            maxStep = 15.0 * ctrl_every * dt;
            lean = lean + max(-maxStep, min(maxStep, wantLean - lean));

            % Estimator vhat
            if duty_app ~= 0
                Vh = duty_app * max(sc.vbat - cfg.dropFw, 2.5);
            else
                Vh = 0;
            end
            wr = vhat - deg2rad(gyro);
            Th = 2*(k1N*Vh - k2N*wr) - 2*TcN*tanh(wr/0.3);
            vhat = max(-15, min(15, vhat + (Th / pNom.A)*ctrl_every*dt));

            % Auto-trim dibekukan saat dikendarai
            if abs(wantLean) < 0.05 && abs(lean) < 0.05
                adapt_trim = max(-3, min(3, adapt_trim + cfg.kt * vhat * ctrl_every * dt));
            end

            ang_deg = rad2deg(est);
            sp  = rad2deg(trim_fw) + adapt_trim + lean;
            err = ang_deg - sp;
            integ = max(-80, min(80, integ + cfg.Ki * err * ctrl_every * dt));
            out = cfg.Kp*err + integ + cfg.Kd*gyro + cfg.Kv*vhat;

            if abs(out) < 2
                u = 0;
            else
                u = max(-1, min(1, out/255));
            end
            a = abs(u);
            duty = 0;
            if a > 0.01
                duty = (cfg.dz + (255 - cfg.dz)*a) / 255;
                duty = min(1.0, duty * (7.4 - cfg.dropFw) / max(sc.vbat - cfg.dropFw, 2.5));
            end
            u_cmd = sign(u) * duty;
            duty_app = u_cmd;

            if abs(ang_deg - rad2deg(trim_fw) - adapt_trim) > 35
                fell = true; break;
            end
        end

        q = [q(2:end), u_cmd];
        u_app = q(1);
        if abs(u_app) > 0
            V = u_app * max(sc.vbat - sc.drop, 0);
        else
            V = 0;
        end
        wrel = phid - thd;
        I_mot = abs(V - (6.0/sc.w0_6)*wrel) / 7.5; % R_arm ~ 7.5 ohm (TT stall ~0.8A @6V)
        P_ic  = 2 * I_mot * sc.drop;               % total disipasi 2 kanal L293D
        i2_sum = i2_sum + I_mot^2;
        if I_mot > imax, imax = I_mot; end

        T = 2*(k1S*V - k2S*wrel) - 2*TcS*tanh(wrel/0.3);
        s = sin(th); c = cos(th);
        BS = pReal.mb*R*pReal.l*c - JrS;
        r1 = T + pReal.mb*R*pReal.l*s*thd^2;
        r2 = pReal.mb*g*pReal.l*s - T;
        detS = AS*CS - BS^2;
        phidd = (r1*CS - BS*r2)/detS;
        thdd  = (AS*r2 - BS*r1)/detS;
        phid = phid + phidd*dt;
        thd  = thd  + thdd*dt;
        th   = th   + thd*dt;
        x    = x    + R*phid*dt;
        acc_s = R*phidd + 0.0655*thdd;
        maxth = max(maxth, abs(th));
        if abs(th) > deg2rad(60), fell = true; break; end

        if mod(i-1, 5) == 0 && idx < M
            idx = idx + 1;
            res.t(idx) = t; res.th_deg(idx) = rad2deg(th); res.x(idx) = x;
            res.phid(idx) = phid; res.vhat(idx) = vhat; res.duty(idx) = u_app;
            res.I_mot(idx) = I_mot; res.P_ic(idx) = P_ic;
        end
    end

    res.t = res.t(1:idx); res.th_deg = res.th_deg(1:idx); res.x = res.x(1:idx);
    res.phid = res.phid(1:idx); res.vhat = res.vhat(1:idx); res.duty = res.duty(1:idx);
    res.I_mot = res.I_mot(1:idx); res.P_ic = res.P_ic(1:idx);
    res.fell = fell; res.maxth = rad2deg(maxth);
    res.Irms = sqrt(i2_sum / max(i,1)); res.Imax = imax;
    tail = res.th_deg(res.t > sc.t_end - 3.0);
    if isempty(tail), res.rms_tail = 99; else, res.rms_tail = sqrt(mean(tail.^2)); end
end

function scens = build_16_scenarios()
    d = @default_scenario;
    scens = {
        'nominal (L293D 2.6V)',       d();
        'motor lemah 0.4 kgf.cm',     setfield(d(),'Tstall6',0.0392);
        'motor kuat 1.0 kgf.cm',      setfield(d(),'Tstall6',0.098);
        'baterai 6.6 V',              setfield(d(),'vbat',6.6);
        'baterai 8.4 V',              setfield(d(),'vbat',8.4);
        'massa +20%',                 setfield(d(),'mass_scale',1.2);
        'massa -20%',                 setfield(d(),'mass_scale',0.8);
        'inersia rotor x2',           setfield(d(),'Jr_scale',2.0);
        'inersia rotor x0.5',         setfield(d(),'Jr_scale',0.5);
        'trim salah +1.5 deg',        setfield(d(),'trim_err',1.5);
        'trim salah -1.5 deg',        setfield(d(),'trim_err',-1.5);
        'bias gyro 0.5 dps',          setfield(d(),'gyro_bias',0.5);
        'delay 5 ms',                 setfield(d(),'delay_ms',5);
        'tilt awal 8 deg',            setfield(d(),'init_tilt',8.0);
        'dorongan 1.0 rad/s',         setfield(d(),'push',1.0);
        'L293D drop 3.2V + batt 6.8V',setfield(setfield(d(),'drop',3.2),'vbat',6.8);
    };
end

function print_poles(label, p)
    stab = all(real(p) < 0);
    fprintf('  %s : [', label);
    for i = 1:numel(p)
        if abs(imag(p(i))) > 1e-3
            fprintf('%.2f%+.2fj', real(p(i)), imag(p(i)));
        else
            fprintf('%.2f', real(p(i)));
        end
        if i < numel(p), fprintf(', '); end
    end
    fprintf('] -> %s\n', tern(stab, 'STABIL (LHP)', 'TIDAK STABIL (RHP!)'));
end

function out = tern(cond, a, b)
    if cond, out = a; else, out = b; end
end

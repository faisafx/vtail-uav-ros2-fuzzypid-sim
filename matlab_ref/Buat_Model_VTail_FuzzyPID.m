%% BUAT_MODEL_VTAIL_FUZZYPID.m
% =========================================================================
% SKRIP PEMBUAT MODEL SIMULINK BERBASIS BLOK MATEMATIKA MURNI (TANPA MATLAB FUNCTION):
% PENGEMBANGAN CUSTOM ATTITUDE CONTROLLER FUZZY-PID PADA LINGKUNGAN PIXHAWK 6C
% UNTUK OPTIMASI KESTABILAN DINAMIS UAV MIDDLE-WING V-TAIL
%
% SPESIFIKASI UAV MIDDLE-WING V-TAIL:
%   - Wingspan (WS / b)      : 1.40 m (1400 mm)
%   - Fuselage Length (Lf)   : 1.05 m (1050 mm)
%   - Frekuensi Sampling     : 250 Hz (Ts = 0.004 s, standar Pixhawk 6C)
%
% FITUR ARSITEKTUR SIMULINK:
%   - 100% Blok Matematika Primitif Simulink (Sum, Product, Gain, Integrator,
%     Transfer Fcn, MinMax, Abs, Saturation) -> TANPA BLOK MATLAB FUNCTION!
%   - Siap untuk Embedded Coder / PX4 Autopilot Support Package (Pixhawk 6C)
%   - Komparasi 3 Kontroler: PID Klasik, Pixhawk 6C ArduPilot, & Custom Fuzzy-PID
% =========================================================================
clear; clc; close all; bdclose all;

fprintf('=====================================================================\n');
fprintf('  PEMBANGUNAN MODEL SIMULINK MURNI (PURE MATH BLOCKS)                \n');
fprintf('  CUSTOM FUZZY-PID ATTITUDE CONTROLLER - PIXHAWK 6C                  \n');
fprintf('  UAV MIDDLE-WING V-TAIL (WS = 1.40 m | Fuselage = 1050 mm)          \n');
fprintf('=====================================================================\n');

%% 0. KONFIGURASI SIMULASI & PARAMETER FISIK UAV (WS = 1.4m, FUSELAGE = 1050mm)
cfg.ModelName   = 'Model_Simulink_VTail_FuzzyPID_MathBlocks';
cfg.Ts          = 0.004;      % 250 Hz (Loop attitude Pixhawk 6C)
cfg.StopTime    = 14;         % Durasi simulasi (detik)

% Skenario Uji Respons Sikap, Cross-Coupling, & Gangguan Angin (Gust):
cfg.PitchStep   = [1.0  deg2rad(15)];  % Pitch up 15 deg pada t = 1.0 s
cfg.YawStep     = [5.5  deg2rad(20)];  % Yaw 20 deg pada t = 5.5 s (uji cross-coupling)
cfg.Dist        = [9.5  0.6  0.20];    % Gangguan momen gust pitch [t_mulai, durasi, amplitudo]
cfg.UseNoise    = true;                % Noise sensor IMU Pixhawk 6C (ICM-42688-P)
cfg.NoisePower  = 4e-9;                % Kovariansi noise sensor gyro/attitude

% --- SPESIFIKASI GEOMETRI & FISIKA UAV MIDDLE-WING V-TAIL ---
uav.b         = 1.40;                  % Wingspan / Rentang sayap (m) -> 1.4 m
uav.L_fuse    = 1.050;                 % Panjang Fuselage (m) -> 1050 mm
uav.c_bar     = 0.215;                 % Mean Aerodynamic Chord / MAC (m) (AR ~ 6.51)
uav.S         = uav.b * uav.c_bar;     % Luas sayap referensi (m^2) = 0.301 m^2
uav.m         = 2.15;                  % Massa terbang total UAV + Pixhawk 6C (kg)
uav.g         = 9.81;                  % Percepatan gravitasi (m/s^2)
uav.V0        = 40.0;                  % Kecepatan jelajah nominal (m/s, rentang operasi 30-50 m/s)
uav.rho       = 1.225;                 % Densitas udara permukaan laut (kg/m^3)
uav.q_bar     = 0.5 * uav.rho * uav.V0^2; % Tekanan dinamis (Pa) = 980.00 Pa

% Momen Inersia Massa (Dikalibrasi untuk b = 1.40 m, L_fuse = 1.05 m, m = 2.15 kg):
uav.Ixx       = 0.098;                 % Inersia sumbu Roll (kg.m^2)
uav.Iyy       = 0.135;                 % Inersia sumbu Pitch (kg.m^2)
uav.Izz       = 0.210;                 % Inersia sumbu Yaw (kg.m^2)
uav.Ixz       = 0.011;                 % Produk inersia x-z (kg.m^2)

% Geometri Ekor V-Tail (Ruddervator):
uav.Gamma_deg = 36.0;                  % Sudut dihedral V-Tail (derajat)
uav.Gamma     = deg2rad(uav.Gamma_deg);
uav.l_vtail   = 0.55 * uav.L_fuse;     % Lengan momen V-Tail dari CG (0.5775 m)
uav.S_vtail   = 0.068;                 % Luas total permukaan V-Tail (m^2)

% --- DERIVATIF STABILITAS AERODINAMIKA NON-DIMENSIONAL ---
% Longitudinal (Short-Period Pitch Mode):
uav.CL_alpha  = 4.85;                  % Gradien gaya angkat terhadap AoA (rad^-1)
uav.Cm_alpha  = -1.15;                 % Kestabilan statis longitudinal / pitch stiffness (rad^-1)
uav.Cm_q      = -12.4;                 % Redaman laju pitch / pitch damping (rad^-1)
uav.Cm_de     = -1.35;                 % Efektivitas elevator ekivalen V-Tail (rad^-1)

% Lateral-Direksional (Dutch-Roll / Yaw Mode):
uav.CY_beta   = -0.42;                 % Gaya samping akibat sideslip (rad^-1)
uav.Cn_beta   = 0.145;                 % Kestabilan direksional / weathercock stability (rad^-1)
uav.Cn_r      = -0.185;                % Redaman laju yaw / yaw damping (rad^-1)
uav.Cn_dr     = -0.115;                % Efektivitas rudder ekivalen V-Tail (rad^-1)

% Kopling Aerodinamika Asimetris Ekor V-Tail (Cross-Coupling):
uav.Cm_dr     = -0.18;                 % Kopling defleksi yaw terhadap momen pitch
uav.Cn_de     = 0.045;                 % Kopling defleksi pitch terhadap momen yaw

% Karakteristik Aktuator Servo Digital Ruddervator:
cfg.ServoTau  = 0.040;                 % Konstanta waktu servo (s)
cfg.ServoRate = 300 / 45;              % Slew rate limit aktuator: 300 deg/s pada +-45 deg (unit norm/s)
cfg.AxisLimit = 1.0;                   % Batas saturasi sinyal kendali per sumbu [-1, 1] (U-03)

%% 1. PENURUNAN PERSAMAAN DINAMIKA PESAWAT (FUNGSI ALIH KONTINU & DISKRIT)
fprintf('--> Menghitung parameter turunan aerodinamika (WS = %.2f m, Lf = %.3f m)...\n', uav.b, uav.L_fuse);

% Derivatif Dimensional Longitudinal:
Z_alpha = (uav.q_bar * uav.S / (uav.m * uav.V0)) * uav.CL_alpha;
M_alpha = (uav.q_bar * uav.S * uav.c_bar / uav.Iyy) * uav.Cm_alpha;
M_q     = (uav.q_bar * uav.S * uav.c_bar^2 / (2 * uav.Iyy * uav.V0)) * uav.Cm_q;
M_de    = (uav.q_bar * uav.S * uav.c_bar / uav.Iyy) * uav.Cm_de;
M_dr    = (uav.q_bar * uav.S * uav.c_bar / uav.Iyy) * uav.Cm_dr;

% Derivatif Dimensional Lateral-Direksional:
Y_beta  = (uav.q_bar * uav.S / (uav.m * uav.V0)) * (-uav.CY_beta);
N_beta  = (uav.q_bar * uav.S * uav.b / uav.Izz) * uav.Cn_beta;
N_r     = (uav.q_bar * uav.S * uav.b^2 / (2 * uav.Izz * uav.V0)) * uav.Cn_r;
N_dr    = (uav.q_bar * uav.S * uav.b / uav.Izz) * uav.Cn_dr;
N_de    = (uav.q_bar * uav.S * uav.b / uav.Izz) * uav.Cn_de;

% Parameter Mode Osilasi Natural (Short-Period Pitch & Dutch-Roll Yaw):
wn_p   = sqrt(-M_alpha);
zeta_p = (Z_alpha - M_q) / (2 * wn_p);
kp_eff = abs(M_de) / (wn_p^2);

wn_y   = sqrt(N_beta);
zeta_y = (Y_beta - N_r) / (2 * wn_y);
ky_eff = abs(N_dr) / (wn_y^2);

% Matriks Fungsi Alih Plant 2x2:
G_pp = tf(kp_eff * wn_p^2, [1, 2*zeta_p*wn_p, wn_p^2]);
G_yy = tf(ky_eff * wn_y^2, [1, 2*zeta_y*wn_y, wn_y^2]);
G_py = tf(M_dr, [1, 2*zeta_p*wn_p, wn_p^2]);
G_yp = tf(N_de, [1, 2*zeta_y*wn_y, wn_y^2]);

% Diskritisasi ZOH pada Ts = 0.004 s:
Tsd = cfg.Ts;
plantSys.pp = c2d(G_pp, Tsd, 'zoh');
plantSys.yy = c2d(G_yy, Tsd, 'zoh');
plantSys.py = c2d(G_py, Tsd, 'zoh');
plantSys.yp = c2d(G_yp, Tsd, 'zoh');

fn = fieldnames(plantSys);
for k = 1:numel(fn)
    nm = fn{k};
    num = plantSys.(nm).Numerator{1};
    if num(1) ~= 0, num(1) = 0; end % Strictly proper (bebas algebraic loop)
    assignin('base', ['num_' nm '_d'], num);
    assignin('base', ['den_' nm '_d'], plantSys.(nm).Denominator{1});
end

% Fungsi Alih Diskrit Aktuator Servo Ruddervator:
servo = c2d(tf(1, [cfg.ServoTau 1]), Tsd, 'zoh');
assignin('base', 'num_servo_d', [0 servo.Numerator{1}(end)]);
assignin('base', 'den_servo_d', servo.Denominator{1});
assignin('base', 'Ts', cfg.Ts);

fprintf('  - Mode Short-Period Pitch : Wn = %.2f rad/s, Zeta = %.3f\n', wn_p, zeta_p);
fprintf('  - Mode Dutch-Roll Yaw     : Wn = %.2f rad/s, Zeta = %.3f\n', wn_y, zeta_y);

%% 2. PARAMETER KONTROLER: PID KLASIK, PIXHAWK ARDUPILOT, & FUZZY-PID
% A. Parameter Nominal PID Klasik (sekaligus Base Gain Fuzzy-PID, ditala untuk V0 = 40 m/s / rentang 30-50 m/s):
assignin('base', 'Kp0_p', 1.15);
assignin('base', 'Ki0_p', 3.10);
assignin('base', 'Kd0_p', 0.058);

assignin('base', 'Kp0_y', 0.90);
assignin('base', 'Ki0_y', 2.45);
assignin('base', 'Kd0_y', 0.048);

% B. Parameter Pixhawk 6C ArduPilot (Cascaded Angle P -> Rate PID + FF, disesuaikan ke V0 = 40 m/s):
% Nilai kalibrasi terukur untuk UAV Middle-Wing 1.4 m (m = 2.15 kg, Iyy = 0.135, Izz = 0.210)
assignin('base', 'AP_tau_p', 0.50);
assignin('base', 'AP_rate_kp_p', 0.14);
assignin('base', 'AP_rate_ki_p', 1.20);
assignin('base', 'AP_rate_kd_p', 0.003);
assignin('base', 'AP_rate_ff_p', 0.10);

assignin('base', 'AP_tau_y', 0.60);
assignin('base', 'AP_rate_kp_y', 0.10);
assignin('base', 'AP_rate_ki_y', 0.90);
assignin('base', 'AP_rate_kd_y', 0.002);
assignin('base', 'AP_rate_ff_y', 0.08);

% C. Parameter Filter, Anti-Windup, & Fuzzy Inference System (FIS):
cfg.Tf        = 0.015;          % Konstanta waktu filter turunan D (s)
cfg.TfImu     = 0.020;          % Konstanta waktu LPF IMU Pixhawk 6C (s)
cfg.Kb        = 12.0;           % Gain back-calculation anti-windup (1/s)
cfg.TfFuzzy   = 0.025;          % Konstanta waktu filter laju error Fuzzy (s)
cfg.ErrRange  = [-0.45 0.45];   % Rentang semesta pembicaraan Error (rad)
cfg.dErrRange = [-1.80 1.80];   % Rentang semesta pembicaraan dError (rad/s)
cfg.dKpRange  = 0.25;           % Rentang adaptasi online dKp (V0 = 40 m/s)
cfg.dKiRange  = 2.00;           % Rentang adaptasi online dKi (V0 = 40 m/s)
cfg.dKdRange  = 0.020;          % Rentang adaptasi online dKd (V0 = 40 m/s)

fis = buildEnhancedFIS(cfg);
assignin('base', 'fis_vtail', fis);
writeFIS(fis, 'FuzzyPID_VTail.fis');
fprintf('--> File FIS Mamdani 25-Rules tersimpan: FuzzyPID_VTail.fis\n');

%% 3. PERAKITAN MODEL SIMULINK MENGGUNAKAN BLOK MATEMATIKA MURNI
mdl = cfg.ModelName;
fprintf('--> Merakit Model Simulink "%s.slx" (Tanpa Blok MATLAB Function)...\n', mdl);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end

new_system(mdl);
open_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
               'FixedStep', 'Ts', 'StopTime', num2str(cfg.StopTime), ...
               'ReturnWorkspaceOutputs', 'on');

% --- Blok Input Setpoint, Gangguan Gust, & Sensor Noise IMU ---
add_block('simulink/Sources/Step', [mdl '/Setpoint_Pitch'], ...
    'Time', num2str(cfg.PitchStep(1)), 'Before', '0', ...
    'After', num2str(cfg.PitchStep(2)), 'SampleTime', 'Ts');
add_block('simulink/Sources/Step', [mdl '/Setpoint_Yaw'], ...
    'Time', num2str(cfg.YawStep(1)), 'Before', '0', ...
    'After', num2str(cfg.YawStep(2)), 'SampleTime', 'Ts');

add_block('simulink/Sources/Step', [mdl '/Gust_Start'], ...
    'Time', num2str(cfg.Dist(1)), 'Before', '0', ...
    'After', num2str(cfg.Dist(3)), 'SampleTime', 'Ts');
add_block('simulink/Sources/Step', [mdl '/Gust_End'], ...
    'Time', num2str(cfg.Dist(1) + cfg.Dist(2)), 'Before', '0', ...
    'After', num2str(cfg.Dist(3)), 'SampleTime', 'Ts');
add_block('simulink/Math Operations/Sum', [mdl '/Gangguan_Momen_Pitch'], 'Inputs', '+-');
add_line(mdl, 'Gust_Start/1', 'Gangguan_Momen_Pitch/1');
add_line(mdl, 'Gust_End/1',   'Gangguan_Momen_Pitch/2');

if cfg.UseNoise
    add_block('simulink/Sources/Band-Limited White Noise', [mdl '/Noise_Sensor_Pitch'], ...
        'Cov', num2str(cfg.NoisePower), 'Ts', 'Ts', 'seed', '[101]');
    add_block('simulink/Sources/Band-Limited White Noise', [mdl '/Noise_Sensor_Yaw'], ...
        'Cov', num2str(cfg.NoisePower), 'Ts', 'Ts', 'seed', '[202]');
else
    add_block('simulink/Sources/Constant', [mdl '/Noise_Sensor_Pitch'], 'Value', '0', 'SampleTime', 'Ts');
    add_block('simulink/Sources/Constant', [mdl '/Noise_Sensor_Yaw'],   'Value', '0', 'SampleTime', 'Ts');
end

% --- Membangun 3 Loop Sistem Kendali dengan Blok Matematika Murni ---
buildLoopSubsystem(mdl, 'Loop_PID',       'classic_pid', cfg, uav);
buildLoopSubsystem(mdl, 'Loop_ArduPilot', 'ardupilot',   cfg, uav);
buildLoopSubsystem(mdl, 'Loop_FuzzyPID',  'fuzzy_pid',   cfg, uav);

all_loops   = {'Loop_PID', 'Loop_ArduPilot', 'Loop_FuzzyPID'};
src_signals = {'Setpoint_Pitch', 'Setpoint_Yaw', 'Gangguan_Momen_Pitch', ...
               'Noise_Sensor_Pitch', 'Noise_Sensor_Yaw'};
for i = 1:numel(all_loops)
    for k = 1:numel(src_signals)
        add_line(mdl, [src_signals{k} '/1'], [all_loops{i} '/' num2str(k)], 'autorouting', 'on');
    end
end

% --- Akuisisi Data & Logging ke Workspace ---
addMuxBlock(mdl, 'Mux_Pitch', 4);
addMuxBlock(mdl, 'Mux_Yaw',   4);
add_line(mdl, 'Setpoint_Pitch/1',  'Mux_Pitch/1', 'autorouting', 'on');
add_line(mdl, 'Loop_PID/1',        'Mux_Pitch/2', 'autorouting', 'on');
add_line(mdl, 'Loop_ArduPilot/1',  'Mux_Pitch/3', 'autorouting', 'on');
add_line(mdl, 'Loop_FuzzyPID/1',   'Mux_Pitch/4', 'autorouting', 'on');

add_line(mdl, 'Setpoint_Yaw/1',    'Mux_Yaw/1',   'autorouting', 'on');
add_line(mdl, 'Loop_PID/2',        'Mux_Yaw/2',   'autorouting', 'on');
add_line(mdl, 'Loop_ArduPilot/2',  'Mux_Yaw/3',   'autorouting', 'on');
add_line(mdl, 'Loop_FuzzyPID/2',   'Mux_Yaw/4',   'autorouting', 'on');

addMuxBlock(mdl, 'Mux_RV_PID',   2);
addMuxBlock(mdl, 'Mux_RV_Ardu',  2);
addMuxBlock(mdl, 'Mux_RV_Fuzzy', 2);
add_line(mdl, 'Loop_PID/3',        'Mux_RV_PID/1',   'autorouting', 'on');
add_line(mdl, 'Loop_PID/4',        'Mux_RV_PID/2',   'autorouting', 'on');
add_line(mdl, 'Loop_ArduPilot/3',  'Mux_RV_Ardu/1',  'autorouting', 'on');
add_line(mdl, 'Loop_ArduPilot/4',  'Mux_RV_Ardu/2',  'autorouting', 'on');
add_line(mdl, 'Loop_FuzzyPID/3',   'Mux_RV_Fuzzy/1', 'autorouting', 'on');
add_line(mdl, 'Loop_FuzzyPID/4',   'Mux_RV_Fuzzy/2', 'autorouting', 'on');

logs = {
    'log_pitch',    'Mux_Pitch/1';
    'log_yaw',      'Mux_Yaw/1';
    'log_rv_pid',   'Mux_RV_PID/1';
    'log_rv_ardu',  'Mux_RV_Ardu/1';
    'log_rv_fuzzy', 'Mux_RV_Fuzzy/1';
    'log_gain_p',   'Loop_FuzzyPID/5';
    'log_gain_y',   'Loop_FuzzyPID/6'
};
for k = 1:size(logs, 1)
    add_block('simulink/Sinks/To Workspace', [mdl '/' logs{k,1}], ...
        'VariableName', logs{k,1}, 'SaveFormat', 'Array');
    add_line(mdl, logs{k,2}, [logs{k,1} '/1'], 'autorouting', 'on');
end

add_block('simulink/Sinks/Scope', [mdl '/Scope_Pitch_Comp'], 'NumInputPorts', '1');
add_block('simulink/Sinks/Scope', [mdl '/Scope_Yaw_Comp'],   'NumInputPorts', '1');
add_line(mdl, 'Mux_Pitch/1', 'Scope_Pitch_Comp/1', 'autorouting', 'on');
add_line(mdl, 'Mux_Yaw/1',   'Scope_Yaw_Comp/1',   'autorouting', 'on');

try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end
save_system(mdl);
fprintf('--> Model Simulink "%s.slx" berhasil dibangun 100%% dengan blok matematika!\n', mdl);

%% 4. EKSEKUSI SIMULASI & EVALUASI METRIK KESTABILAN DINAMIS
fprintf('--> Menjalankan Simulasi (0 s.d %.1f s pada frekuensi 250 Hz)...\n', cfg.StopTime);
simOut = sim(mdl);
fprintf('--> Menghitung metrik performa & membuat grafik komparasi...\n');
analyze3WayResults(simOut, cfg, uav);

fprintf('\n=====================================================================\n');
fprintf('  SIMULASI & PEMBUATAN MODEL SELESAI!                                \n');
fprintf('  - File Model Simulink : %s.slx\n', cfg.ModelName);
fprintf('  - File Fuzzy FIS      : FuzzyPID_VTail.fis\n');
fprintf('  - File Tabel Metrik   : Hasil_Metrik_VTail_1400mm.csv\n');
fprintf('  - File Grafik Hasil   : Perbandingan_Kontroler_VTail_1400mm.png\n');
fprintf('=====================================================================\n');

%% 5. PEMBUATAN MODEL KHUSUS EMBEDDED CODER (SIAP EXPORT KE C++ ARDUPILOT)
embedMdl = 'Pixhawk6C_FuzzyPID_VTail_Embed';
fprintf('\n--> Membuat Model Khusus Embedded Coder "%s.slx"...\n', embedMdl);
if bdIsLoaded(embedMdl), close_system(embedMdl, 0); end
if exist([embedMdl '.slx'], 'file'), delete([embedMdl '.slx']); end
new_system(embedMdl);
open_system(embedMdl);

% Salin isi Loop_FuzzyPID ke model embedded (menggunakan Simulink.SubSystem.copyContentsToBlockDiagram)
Simulink.SubSystem.copyContentsToBlockDiagram([mdl '/Loop_FuzzyPID'], embedMdl);
deleteBlocks = {'Dist_Pitch','Noise_Pitch','Noise_Yaw','Meas_Pitch','Meas_Yaw', ...
                'RateLim_L','RateLim_R','Servo_L','Servo_R','Inv_Mixer', ...
                'Sum_In_Pitch','G_pp','G_py','G_yp','G_yy', ...
                'Sum_Pitch_Coupled','Sum_Yaw_Coupled','Pitch','Yaw'};

% Hapus HANYA garis level atas (SearchDepth 1) agar kabel internal di dalam subsistem tidak terhapus
lines = find_system(embedMdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
delete_line(lines);
for k = 1:numel(deleteBlocks)
    try, delete_block([embedMdl '/' deleteBlocks{k}]); catch, end
end

% Tambahkan Input Sudut Aktual dari Sensor IMU/AHRS Pixhawk 6C (dalam satuan Radian)
add_block('simulink/Sources/In1', [embedMdl '/Meas_Pitch_Rad'], 'Port', '3');
add_block('simulink/Sources/In1', [embedMdl '/Meas_Yaw_Rad'],   'Port', '4');

% Tambahkan Gain Konversi ke Skala Servo ArduPilot (-4500 s.d +4500 centi-degrees)
add_block('simulink/Math Operations/Gain', [embedMdl '/Scale_AP_L'], 'Gain', '4500');
add_block('simulink/Math Operations/Gain', [embedMdl '/Scale_AP_R'], 'Gain', '4500');

% Sambungkan ulang jalur Input -> FuzzyPrep -> FLC -> Ctrl -> VTail_Mixer -> Output
L_emb = @(s,d) add_line(embedMdl, s, d, 'autorouting', 'on');
L_emb('R_Pitch/1',        'Ctrl_Pitch/1');
L_emb('Meas_Pitch_Rad/1', 'Ctrl_Pitch/2');
L_emb('G0_P/1',           'Ctrl_Pitch/3');
L_emb('R_Pitch/1',        'FuzzyPrep_P/1');
L_emb('Meas_Pitch_Rad/1', 'FuzzyPrep_P/2');
L_emb('FuzzyPrep_P/1',    'FLC_P/1');
L_emb('FLC_P/1',          'Ctrl_Pitch/4');

L_emb('R_Yaw/1',          'Ctrl_Yaw/1');
L_emb('Meas_Yaw_Rad/1',   'Ctrl_Yaw/2');
L_emb('G0_Y/1',           'Ctrl_Yaw/3');
L_emb('R_Yaw/1',          'FuzzyPrep_Y/1');
L_emb('Meas_Yaw_Rad/1',   'FuzzyPrep_Y/2');
L_emb('FuzzyPrep_Y/1',    'FLC_Y/1');
L_emb('FLC_Y/1',          'Ctrl_Yaw/4');

L_emb('Ctrl_Pitch/1',     'VTail_Mixer/1');
L_emb('Ctrl_Yaw/1',       'VTail_Mixer/2');
L_emb('VTail_Mixer/1',    'Scale_AP_L/1');
L_emb('VTail_Mixer/2',    'Scale_AP_R/1');
L_emb('Scale_AP_L/1',     'RV_L/1');
L_emb('Scale_AP_R/1',     'RV_R/1');
L_emb('Ctrl_Pitch/2',     'Gains_Pitch/1');
L_emb('Ctrl_Yaw/2',       'Gains_Yaw/1');

% Simpan parameter kunci ke Model Workspace agar model mandiri (self-contained)
hWS = get_param(embedMdl, 'ModelWorkspace');
hWS.assignin('fis_vtail', fis);
hWS.assignin('Ts', cfg.Ts);
hWS.assignin('Kp0_p', Kp0_p); hWS.assignin('Ki0_p', Ki0_p); hWS.assignin('Kd0_p', Kd0_p);
hWS.assignin('Kp0_y', Kp0_y); hWS.assignin('Ki0_y', Ki0_y); hWS.assignin('Kd0_y', Kd0_y);

% Set konfigurasi Embedded Coder (ANSI C standar avionik Pixhawk 6C / STM32H743 ARM Cortex-M / ArduPilot ChibiOS)
set_param(embedMdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
                    'FixedStep', 'Ts', 'ProdHWDeviceType', 'ARM Compatible->ARM Cortex-M', ...
                    'InstructionSetExtensions', 'None');
set_param(embedMdl, 'SystemTargetFile', 'ert.tlc', 'TargetLang', 'C', 'GenCodeOnly', 'on');
optParams = { ...
    'GenerateSampleERTMain',         'off'; ...
    'SupportNonFinite',              'off'; ...
    'LocalBlockOutputs',             'off'; ...
    'ZeroInternalMemoryAtStartup',   'on'; ...
    'ZeroExternalMemoryAtStartup',   'on'; ...
    'MaxStackSize',                  '512' ...
};
for pIdx = 1:size(optParams, 1)
    try, set_param(embedMdl, optParams{pIdx,1}, optParams{pIdx,2}); catch, end
end

try, Simulink.BlockDiagram.arrangeSystem(embedMdl); catch, end
save_system(embedMdl);
fprintf('--> Model khusus Embedded Coder tersimpan: %s.slx\n', embedMdl);

% Jalankan kompilasi kode C embedded secara otomatis & sanitasi untuk ChibiOS ArduPilot
fprintf('--> Menghasilkan kode C Embedded Coder Pixhawk 6C...\n');
try
    rtwbuild(embedMdl);
    sanitizeERTForArduPilotChibiOS(fullfile(pwd, [embedMdl '_ert_rtw']));
    fprintf('--> Kode C Pixhawk 6C BERHASIL dibuat & diselaraskan di "%s_ert_rtw"!\n', embedMdl);
catch ME
    fprintf('  [Catatan Build]: %s\n', ME.message);
end

% Verifikasi U-03 (Desaturasi Proporsional k_desat saat komando simultan penuh u_p=1, u_y=1):
rvL_raw_full = 1.0 * cos(uav.Gamma) - 1.0 * sin(uav.Gamma);
rvR_raw_full = 1.0 * cos(uav.Gamma) + 1.0 * sin(uav.Gamma);
k_desat_full = min(1.0, 1.0 / max(abs(rvL_raw_full), abs(rvR_raw_full)));
fprintf('--> Verifikasi U-03 (u_p=+1, u_y=+1): rv_raw=[%.4f, %.4f], k_desat=%.4f, rv_out=[%.4f, %.4f]\n', ...
    rvL_raw_full, rvR_raw_full, k_desat_full, k_desat_full * rvL_raw_full, k_desat_full * rvR_raw_full);

close_system(embedMdl, 0);
close_system(mdl, 0);
close all;

%% =========================================================================
%  FUNGSI PEMBANGUN SUBSISTEM MATEMATIKA MURNI (TANPA MATLAB FUNCTION)
%  =========================================================================

function addMuxBlock(mdl, name, n)
    add_block('simulink/Signal Routing/Mux', [mdl '/' name], 'Inputs', num2str(n));
end

function p = getFuzzyBlockPath()
    load_system('fuzblock');
    h = find_system('fuzblock', 'SearchDepth', 1, 'RegExp', 'on', ...
                    'Name', '^Fuzzy\s+Logic\s+Controller$');
    assert(~isempty(h), 'Fuzzy Logic Toolbox tidak ditemukan!');
    p = h{1};
end

function buildFuzzyPreprocMathSubsystem(parentSys, subName, cfg)
% Membangun Preprocessor Input Fuzzy (e & de) dengan Blok Matematika Simulink Murni:
%   e(k)  = sat(r(k) - y(k), e_min, e_max)
%   dyf(k)= (y(k) - yf(k-1)) / (TfFuzzy + Ts)
%   yf(k) = yf(k-1) + Ts * dyf(k)
%   de(k) = sat(-dyf(k), de_min, de_max)
    sys = [parentSys '/' subName];
    add_block('built-in/Subsystem', sys);
    Simulink.SubSystem.deleteContents(sys);
    B = @(n) [sys '/' n];
    L = @(s, d) add_line(sys, s, d, 'autorouting', 'on');

    add_block('simulink/Sources/In1', B('r'),      'Port', '1');
    add_block('simulink/Sources/In1', B('y'),      'Port', '2');
    add_block('simulink/Sinks/Out1',  B('in_fis'), 'Port', '1');

    % Cabang 1: Perhitungan Error Sikap e = r - y
    add_block('simulink/Math Operations/Sum',        B('Sum_Err'), 'Inputs', '+-');
    add_block('simulink/Discontinuities/Saturation', B('Sat_Err'), ...
        'UpperLimit', num2str(cfg.ErrRange(2)), 'LowerLimit', num2str(cfg.ErrRange(1)));

    % Cabang 2: Perhitungan Laju Error dari Pengukuran (Filtered Derivative)
    add_block('simulink/Math Operations/Sum',              B('Sum_LPF'),  'Inputs', '+-');
    add_block('simulink/Math Operations/Gain',             B('Gain_Tau'), 'Gain', num2str(1 / (cfg.TfFuzzy + cfg.Ts)));
    add_block('simulink/Discrete/Discrete-Time Integrator',B('Int_LPF'),  'SampleTime', 'Ts');
    add_block('simulink/Math Operations/Gain',             B('Gain_Neg'), 'Gain', '-1');
    add_block('simulink/Discontinuities/Saturation',       B('Sat_dErr'), ...
        'UpperLimit', num2str(cfg.dErrRange(2)), 'LowerLimit', num2str(cfg.dErrRange(1)));

    add_block('simulink/Signal Routing/Mux', B('Mux_FIS'), 'Inputs', '2');

    % Pengabelan (Wiring):
    L('r/1',        'Sum_Err/1');
    L('y/1',        'Sum_Err/2');
    L('Sum_Err/1',  'Sat_Err/1');
    L('Sat_Err/1',  'Mux_FIS/1');

    L('y/1',        'Sum_LPF/1');
    L('Int_LPF/1',  'Sum_LPF/2');
    L('Sum_LPF/1',  'Gain_Tau/1');
    L('Gain_Tau/1', 'Int_LPF/1');
    L('Gain_Tau/1', 'Gain_Neg/1');
    L('Gain_Neg/1', 'Sat_dErr/1');
    L('Sat_dErr/1', 'Mux_FIS/2');

    L('Mux_FIS/1',  'in_fis/1');
    try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
end

function buildFuzzyPIDMathSubsystem(parentSys, subName, cfg)
% Membangun Kontroler Enhanced Self-Tuning Fuzzy-PID dengan Blok Matematika Murni:
%   1. Online Gain Adaptation:
%      Kp(t) = max(0.2*Kp0, Kp0 + dKp(t))
%      Ki(t) = max(0.1*Ki0, Ki0 + dKi(t))
%      Kd(t) = max(0.1*Kd0, Kd0 + dKd(t))
%   2. Hukum Kendali PID dengan Filtered Derivative-on-Measurement & Anti-Windup:
%      u_P(t) = Kp(t) * e(t)
%      u_D(t) = Kd(t) * dyf(t)
%      I(t)   = Integrator( Ki(t)*e(t) + Kb*(u(t) - v(t)) )
%      v(t)   = u_P(t) + I(t) - u_D(t)
%      u(t)   = sat(v(t), -umax, umax)
    sys = [parentSys '/' subName];
    add_block('built-in/Subsystem', sys);
    Simulink.SubSystem.deleteContents(sys);
    B = @(n) [sys '/' n];
    L = @(s, d) add_line(sys, s, d, 'autorouting', 'on');

    add_block('simulink/Sources/In1', B('r'),  'Port', '1');
    add_block('simulink/Sources/In1', B('y'),  'Port', '2');
    add_block('simulink/Sources/In1', B('g0'), 'Port', '3');
    add_block('simulink/Sources/In1', B('dg'), 'Port', '4');
    add_block('simulink/Sinks/Out1',  B('u'),  'Port', '1');
    add_block('simulink/Sinks/Out1',  B('g'),  'Port', '2');

    % Demux Base Gain g0 = [Kp0; Ki0; Kd0] dan Fuzzy Delta Gain dg = [dKp; dKi; dKd]
    add_block('simulink/Signal Routing/Demux', B('Demux_g0'), 'Outputs', '3');
    add_block('simulink/Signal Routing/Demux', B('Demux_dg'), 'Outputs', '3');
    L('g0/1', 'Demux_g0/1');
    L('dg/1', 'Demux_dg/1');

    % Blok Adaptasi Online Gain Kp(t), Ki(t), Kd(t) dengan Batas Bawah Positif:
    gNames = {'Kp', 'Ki', 'Kd'};
    minFac = {'0.2', '0.1', '0.1'};
    add_block('simulink/Signal Routing/Mux', B('Mux_Gains'), 'Inputs', '3');
    for k = 1:3
        gn = gNames{k};
        add_block('simulink/Math Operations/Sum',    B(['Sum_' gn]), 'Inputs', '++');
        add_block('simulink/Math Operations/Gain',   B(['Min_' gn]), 'Gain', minFac{k});
        add_block('simulink/Math Operations/MinMax', B(['Max_' gn]), 'Function', 'max', 'Inputs', '2');

        L(['Demux_g0/' num2str(k)], ['Sum_' gn '/1']);
        L(['Demux_dg/' num2str(k)], ['Sum_' gn '/2']);
        L(['Demux_g0/' num2str(k)], ['Min_' gn '/1']);
        L(['Sum_' gn '/1'],         ['Max_' gn '/1']);
        L(['Min_' gn '/1'],         ['Max_' gn '/2']);
        L(['Max_' gn '/1'],         ['Mux_Gains/' num2str(k)]);
    end
    L('Mux_Gains/1', 'g/1');

    % 1. Suku Proporsional: u_P = Kp(t) * (r - y)
    add_block('simulink/Math Operations/Sum',     B('Sum_Err'), 'Inputs', '+-');
    add_block('simulink/Math Operations/Product', B('Prod_P'),  'Inputs', '**');
    L('r/1',       'Sum_Err/1');
    L('y/1',       'Sum_Err/2');
    L('Max_Kp/1',  'Prod_P/1');
    L('Sum_Err/1', 'Prod_P/2');

    % 2. Suku Turunan Terfilter pada Pengukuran: u_D = Kd(t) * dyf
    add_block('simulink/Math Operations/Sum',              B('Sum_D_LPF'),  'Inputs', '+-');
    add_block('simulink/Math Operations/Gain',             B('Gain_D_Tau'), 'Gain', num2str(1 / (cfg.Tf + cfg.Ts)));
    add_block('simulink/Discrete/Discrete-Time Integrator',B('Int_D_LPF'),  'SampleTime', 'Ts');
    add_block('simulink/Math Operations/Product',          B('Prod_D'),     'Inputs', '**');
    L('y/1',          'Sum_D_LPF/1');
    L('Int_D_LPF/1',  'Sum_D_LPF/2');
    L('Sum_D_LPF/1',  'Gain_D_Tau/1');
    L('Gain_D_Tau/1', 'Int_D_LPF/1');
    L('Max_Kd/1',     'Prod_D/1');
    L('Gain_D_Tau/1', 'Prod_D/2');

    % 3. Suku Integral dengan Back-Calculation Anti-Windup:
    add_block('simulink/Math Operations/Product',          B('Prod_I'),   'Inputs', '**');
    add_block('simulink/Math Operations/Sum',              B('Sum_AW'),   'Inputs', '+-');
    add_block('simulink/Math Operations/Gain',             B('Gain_Kb'),  'Gain', num2str(cfg.Kb));
    add_block('simulink/Math Operations/Sum',              B('Sum_I_In'), 'Inputs', '++');
    add_block('simulink/Discrete/Discrete-Time Integrator',B('Int_I'),    'SampleTime', 'Ts');

    L('Max_Ki/1',  'Prod_I/1');
    L('Sum_Err/1', 'Prod_I/2');
    L('Prod_I/1',  'Sum_I_In/1');
    L('Sum_AW/1',  'Gain_Kb/1');
    L('Gain_Kb/1', 'Sum_I_In/2');
    L('Sum_I_In/1','Int_I/1');

    % 4. Penjumlahan Total PID & Saturasi Aktuator: v = u_P + I - u_D
    add_block('simulink/Math Operations/Sum',        B('Sum_PID'), 'Inputs', '++-');
    add_block('simulink/Discontinuities/Saturation', B('Sat_Out'), ...
        'UpperLimit', num2str(cfg.AxisLimit), 'LowerLimit', num2str(-cfg.AxisLimit));

    L('Prod_P/1',  'Sum_PID/1');
    L('Int_I/1',   'Sum_PID/2');
    L('Prod_D/1',  'Sum_PID/3');
    L('Sum_PID/1', 'Sat_Out/1');
    L('Sat_Out/1', 'u/1');

    % Jalur Umpan Balik Anti-Windup (u - v):
    L('Sat_Out/1', 'Sum_AW/1');
    L('Sum_PID/1', 'Sum_AW/2');

    try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
end

function buildClassicPIDMathSubsystem(parentSys, subName, cfg)
% Membangun Kontroler PID Klasik Fixed-Gain dengan Blok Matematika Simulink Murni
    sys = [parentSys '/' subName];
    add_block('built-in/Subsystem', sys);
    Simulink.SubSystem.deleteContents(sys);
    B = @(n) [sys '/' n];
    L = @(s, d) add_line(sys, s, d, 'autorouting', 'on');

    add_block('simulink/Sources/In1', B('r'),  'Port', '1');
    add_block('simulink/Sources/In1', B('y'),  'Port', '2');
    add_block('simulink/Sources/In1', B('g0'), 'Port', '3');
    add_block('simulink/Sinks/Out1',  B('u'),  'Port', '1');
    add_block('simulink/Sinks/Out1',  B('g'),  'Port', '2');

    add_block('simulink/Signal Routing/Demux', B('Demux_g0'), 'Outputs', '3');
    L('g0/1', 'Demux_g0/1');
    L('g0/1', 'g/1');

    % Error & Proporsional:
    add_block('simulink/Math Operations/Sum',     B('Sum_Err'), 'Inputs', '+-');
    add_block('simulink/Math Operations/Product', B('Prod_P'),  'Inputs', '**');
    L('r/1',        'Sum_Err/1');
    L('y/1',        'Sum_Err/2');
    L('Demux_g0/1', 'Prod_P/1');
    L('Sum_Err/1',  'Prod_P/2');

    % Turunan Terfilter pada Pengukuran:
    add_block('simulink/Math Operations/Sum',              B('Sum_D_LPF'),  'Inputs', '+-');
    add_block('simulink/Math Operations/Gain',             B('Gain_D_Tau'), 'Gain', num2str(1 / (cfg.Tf + cfg.Ts)));
    add_block('simulink/Discrete/Discrete-Time Integrator',B('Int_D_LPF'),  'SampleTime', 'Ts');
    add_block('simulink/Math Operations/Product',          B('Prod_D'),     'Inputs', '**');
    L('y/1',          'Sum_D_LPF/1');
    L('Int_D_LPF/1',  'Sum_D_LPF/2');
    L('Sum_D_LPF/1',  'Gain_D_Tau/1');
    L('Gain_D_Tau/1', 'Int_D_LPF/1');
    L('Demux_g0/3',   'Prod_D/1');
    L('Gain_D_Tau/1', 'Prod_D/2');

    % Integral & Back-Calculation Anti-Windup:
    add_block('simulink/Math Operations/Product',          B('Prod_I'),   'Inputs', '**');
    add_block('simulink/Math Operations/Sum',              B('Sum_AW'),   'Inputs', '+-');
    add_block('simulink/Math Operations/Gain',             B('Gain_Kb'),  'Gain', num2str(cfg.Kb));
    add_block('simulink/Math Operations/Sum',              B('Sum_I_In'), 'Inputs', '++');
    add_block('simulink/Discrete/Discrete-Time Integrator',B('Int_I'),    'SampleTime', 'Ts');

    L('Demux_g0/2', 'Prod_I/1');
    L('Sum_Err/1',  'Prod_I/2');
    L('Prod_I/1',   'Sum_I_In/1');
    L('Sum_AW/1',   'Gain_Kb/1');
    L('Gain_Kb/1',  'Sum_I_In/2');
    L('Sum_I_In/1', 'Int_I/1');

    % Penjumlahan PID & Saturasi:
    add_block('simulink/Math Operations/Sum',        B('Sum_PID'), 'Inputs', '++-');
    add_block('simulink/Discontinuities/Saturation', B('Sat_Out'), ...
        'UpperLimit', num2str(cfg.AxisLimit), 'LowerLimit', num2str(-cfg.AxisLimit));

    L('Prod_P/1',  'Sum_PID/1');
    L('Int_I/1',   'Sum_PID/2');
    L('Prod_D/1',  'Sum_PID/3');
    L('Sum_PID/1', 'Sat_Out/1');
    L('Sat_Out/1', 'u/1');
    L('Sat_Out/1', 'Sum_AW/1');
    L('Sum_PID/1', 'Sum_AW/2');

    try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
end

function buildArduPilotMathSubsystem(parentSys, subName, cfg)
% Membangun Kontroler Standar Pixhawk 6C ArduPilot (Cascaded Angle P -> Rate PID + FF)
% Menggunakan 100% Blok Matematika Simulink Murni
    sys = [parentSys '/' subName];
    add_block('built-in/Subsystem', sys);
    Simulink.SubSystem.deleteContents(sys);
    B = @(n) [sys '/' n];
    L = @(s, d) add_line(sys, s, d, 'autorouting', 'on');

    inNames = {'r', 'y', 'tau', 'kp_r', 'ki_r', 'kd_r', 'k_ff'};
    for k = 1:numel(inNames)
        add_block('simulink/Sources/In1', B(inNames{k}), 'Port', num2str(k));
    end
    add_block('simulink/Sinks/Out1', B('u'), 'Port', '1');
    add_block('simulink/Sinks/Out1', B('g'), 'Port', '2');

    % Output logging gains [kp_r; ki_r; kd_r]:
    add_block('simulink/Signal Routing/Mux', B('Mux_Gains'), 'Inputs', '3');
    L('kp_r/1', 'Mux_Gains/1');
    L('ki_r/1', 'Mux_Gains/2');
    L('kd_r/1', 'Mux_Gains/3');
    L('Mux_Gains/1', 'g/1');

    % 1. Filter IMU Pixhawk 6C (LPF ~ 25 Hz) & Estimasi Laju Sudut (rate_meas):
    add_block('simulink/Math Operations/Sum',              B('Sum_IMU_LPF'),  'Inputs', '+-');
    add_block('simulink/Math Operations/Gain',             B('Gain_IMU_Tau'), 'Gain', num2str(1 / (cfg.TfImu + cfg.Ts)));
    add_block('simulink/Discrete/Discrete-Time Integrator',B('Int_IMU_LPF'),  'SampleTime', 'Ts');
    L('y/1',            'Sum_IMU_LPF/1');
    L('Int_IMU_LPF/1',  'Sum_IMU_LPF/2');
    L('Sum_IMU_LPF/1',  'Gain_IMU_Tau/1');
    L('Gain_IMU_Tau/1', 'Int_IMU_LPF/1');

    % 2. Outer Loop: Sudut Sikap ke Target Laju Sudut (rate_dem = sat((r - y)/tau))
    add_block('simulink/Math Operations/Sum',        B('Sum_AngErr'),  'Inputs', '+-');
    add_block('simulink/Math Operations/Product',    B('Div_Tau'),     'Inputs', '*/');
    add_block('simulink/Discontinuities/Saturation', B('Sat_RateDem'), 'UpperLimit', '1.0', 'LowerLimit', '-1.0');
    L('r/1',          'Sum_AngErr/1');
    L('y/1',          'Sum_AngErr/2');
    L('Sum_AngErr/1', 'Div_Tau/1');
    L('tau/1',        'Div_Tau/2');
    L('Div_Tau/1',    'Sat_RateDem/1');

    % 3. Inner Loop: Feedforward + Rate P + Rate Damping + Integrator Anti-Windup
    add_block('simulink/Math Operations/Product', B('Prod_FF'),     'Inputs', '**');
    add_block('simulink/Math Operations/Sum',     B('Sum_RateErr'), 'Inputs', '+-');
    add_block('simulink/Math Operations/Product', B('Prod_RateP'),  'Inputs', '**');
    add_block('simulink/Math Operations/Product', B('Prod_RateD'),  'Inputs', '**');

    L('Sat_RateDem/1',  'Prod_FF/1');
    L('k_ff/1',         'Prod_FF/2');
    L('Sat_RateDem/1',  'Sum_RateErr/1');
    L('Gain_IMU_Tau/1', 'Sum_RateErr/2');
    L('Sum_RateErr/1',  'Prod_RateP/1');
    L('kp_r/1',         'Prod_RateP/2');
    L('Gain_IMU_Tau/1', 'Prod_RateD/1');
    L('kd_r/1',         'Prod_RateD/2');

    % Integrator dengan Anti-Windup Back-Calculation (Kb = 1.5):
    add_block('simulink/Math Operations/Product',          B('Prod_RateI'), 'Inputs', '**');
    add_block('simulink/Math Operations/Sum',              B('Sum_AW'),     'Inputs', '+-');
    add_block('simulink/Math Operations/Gain',             B('Gain_Kb'),    'Gain', '1.5');
    add_block('simulink/Math Operations/Sum',              B('Sum_I_In'),   'Inputs', '++');
    add_block('simulink/Discrete/Discrete-Time Integrator',B('Int_RateI'),  'SampleTime', 'Ts');

    L('Sum_AngErr/1', 'Prod_RateI/1');
    L('ki_r/1',       'Prod_RateI/2');
    L('Prod_RateI/1', 'Sum_I_In/1');
    L('Sum_AW/1',     'Gain_Kb/1');
    L('Gain_Kb/1',    'Sum_I_In/2');
    L('Sum_I_In/1',   'Int_RateI/1');

    % Penjumlahan Total Inner Loop: v = u_FF + u_P + u_I - u_D
    add_block('simulink/Math Operations/Sum',        B('Sum_Total'), 'Inputs', '+++-');
    add_block('simulink/Discontinuities/Saturation', B('Sat_Out'), ...
        'UpperLimit', num2str(cfg.AxisLimit), 'LowerLimit', num2str(-cfg.AxisLimit));

    L('Prod_FF/1',    'Sum_Total/1');
    L('Prod_RateP/1', 'Sum_Total/2');
    L('Int_RateI/1',  'Sum_Total/3');
    L('Prod_RateD/1', 'Sum_Total/4');
    L('Sum_Total/1',  'Sat_Out/1');
    L('Sat_Out/1',    'u/1');
    L('Sat_Out/1',    'Sum_AW/1');
    L('Sum_Total/1',  'Sum_AW/2');

    try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
end

function buildVTailMixerMathSubsystem(parentSys, subName, uav)
% Membangun V-Tail Mixer Berdasarkan Sudut Dihedral Ekor-V (Gamma = 36 deg)
% Menggunakan Blok Matematika Simulink Murni:
%   rv_L_raw = u_p * cos(Gamma) - u_y * sin(Gamma)
%   rv_R_raw = u_p * cos(Gamma) + u_y * sin(Gamma)
%   m        = max(1.0, |rv_L_raw|, |rv_R_raw|)
%   rv_L     = rv_L_raw / m
%   rv_R     = rv_R_raw / m
    sys = [parentSys '/' subName];
    add_block('built-in/Subsystem', sys);
    Simulink.SubSystem.deleteContents(sys);
    B = @(n) [sys '/' n];
    L = @(s, d) add_line(sys, s, d, 'autorouting', 'on');

    add_block('simulink/Sources/In1', B('u_p'),  'Port', '1');
    add_block('simulink/Sources/In1', B('u_y'),  'Port', '2');
    add_block('simulink/Sinks/Out1',  B('rv_L'), 'Port', '1');
    add_block('simulink/Sinks/Out1',  B('rv_R'), 'Port', '2');

    % Proyeksi Trigonometri Sudut Dihedral Gamma:
    add_block('simulink/Math Operations/Gain', B('Gain_cosG'), 'Gain', num2str(cos(uav.Gamma)));
    add_block('simulink/Math Operations/Gain', B('Gain_sinG'), 'Gain', num2str(sin(uav.Gamma)));
    add_block('simulink/Math Operations/Sum',  B('Sum_L'),     'Inputs', '+-');
    add_block('simulink/Math Operations/Sum',  B('Sum_R'),     'Inputs', '++');

    % Desaturasi Proporsional: m = max(1.0, |rv_L_raw|, |rv_R_raw|)
    add_block('simulink/Math Operations/Abs',    B('Abs_L'));
    add_block('simulink/Math Operations/Abs',    B('Abs_R'));
    add_block('simulink/Sources/Constant',       B('Const_One'), 'Value', '1.0', 'SampleTime', 'Ts');
    add_block('simulink/Math Operations/MinMax', B('Max_Desat'), 'Function', 'max', 'Inputs', '3');
    add_block('simulink/Math Operations/Product',B('Div_L'),     'Inputs', '*/');
    add_block('simulink/Math Operations/Product',B('Div_R'),     'Inputs', '*/');

    L('u_p/1',       'Gain_cosG/1');
    L('u_y/1',       'Gain_sinG/1');
    L('Gain_cosG/1', 'Sum_L/1');
    L('Gain_sinG/1', 'Sum_L/2');
    L('Gain_cosG/1', 'Sum_R/1');
    L('Gain_sinG/1', 'Sum_R/2');

    L('Sum_L/1',     'Abs_L/1');
    L('Sum_R/1',     'Abs_R/1');
    L('Abs_L/1',     'Max_Desat/1');
    L('Abs_R/1',     'Max_Desat/2');
    L('Const_One/1', 'Max_Desat/3');

    L('Sum_L/1',     'Div_L/1');
    L('Max_Desat/1', 'Div_L/2');
    L('Sum_R/1',     'Div_R/1');
    L('Max_Desat/1', 'Div_R/2');

    L('Div_L/1',     'rv_L/1');
    L('Div_R/1',     'rv_R/1');

    try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
end

function buildVTailInvMixerMathSubsystem(parentSys, subName, uav)
% Membangun Rekonstruksi Defleksi Efektif Elevator & Rudder dari Ruddervator
% Menggunakan Blok Matematika Simulink Murni:
%   d_pitch = (rv_L + rv_R) / (2 * cos(Gamma))
%   d_yaw   = (-rv_L + rv_R) / (2 * sin(Gamma))
    sys = [parentSys '/' subName];
    add_block('built-in/Subsystem', sys);
    Simulink.SubSystem.deleteContents(sys);
    B = @(n) [sys '/' n];
    L = @(s, d) add_line(sys, s, d, 'autorouting', 'on');

    add_block('simulink/Sources/In1', B('rv_L'),    'Port', '1');
    add_block('simulink/Sources/In1', B('rv_R'),    'Port', '2');
    add_block('simulink/Sinks/Out1',  B('d_pitch'), 'Port', '1');
    add_block('simulink/Sinks/Out1',  B('d_yaw'),   'Port', '2');

    add_block('simulink/Math Operations/Sum',  B('Sum_Pitch'),     'Inputs', '++');
    add_block('simulink/Math Operations/Sum',  B('Sum_Yaw'),       'Inputs', '-+');
    add_block('simulink/Math Operations/Gain', B('Gain_Inv2CosG'), 'Gain', num2str(1 / (2 * cos(uav.Gamma))));
    add_block('simulink/Math Operations/Gain', B('Gain_Inv2SinG'), 'Gain', num2str(1 / (2 * sin(uav.Gamma))));

    L('rv_L/1',          'Sum_Pitch/1');
    L('rv_R/1',          'Sum_Pitch/2');
    L('Sum_Pitch/1',     'Gain_Inv2CosG/1');
    L('Gain_Inv2CosG/1', 'd_pitch/1');

    L('rv_L/1',          'Sum_Yaw/1');
    L('rv_R/1',          'Sum_Yaw/2');
    L('Sum_Yaw/1',       'Gain_Inv2SinG/1');
    L('Gain_Inv2SinG/1', 'd_yaw/1');

    try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
end

function buildLoopSubsystem(mdl, name, mode, cfg, uav)
% Merakit Subsistem Loop Tertutup Lengkap (Kontroler + Mixer + Servo + Plant Aerodinamika)
    sys = [mdl '/' name];
    add_block('built-in/Subsystem', sys);
    Simulink.SubSystem.deleteContents(sys);
    B = @(n) [sys '/' n];
    L = @(src, dst) add_line(sys, src, dst, 'autorouting', 'on');

    inPorts  = {'R_Pitch','R_Yaw','Dist_Pitch','Noise_Pitch','Noise_Yaw'};
    outPorts = {'Pitch','Yaw','RV_L','RV_R','Gains_Pitch','Gains_Yaw'};
    for k = 1:numel(inPorts)
        add_block('simulink/Sources/In1', B(inPorts{k}), 'Port', num2str(k));
    end
    for k = 1:numel(outPorts)
        add_block('simulink/Sinks/Out1', B(outPorts{k}), 'Port', num2str(k));
    end

    % Penjumlahan Feedback Sensor + Noise IMU:
    add_block('simulink/Math Operations/Sum', B('Meas_Pitch'), 'Inputs', '++');
    add_block('simulink/Math Operations/Sum', B('Meas_Yaw'),   'Inputs', '++');

    % Perakitan Kontroler Berdasarkan Mode:
    switch mode
        case 'classic_pid'
            buildClassicPIDMathSubsystem(sys, 'Ctrl_Pitch', cfg);
            buildClassicPIDMathSubsystem(sys, 'Ctrl_Yaw',   cfg);
            add_block('simulink/Sources/Constant', B('G0_P'), 'Value', '[Kp0_p; Ki0_p; Kd0_p]', 'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('G0_Y'), 'Value', '[Kp0_y; Ki0_y; Kd0_y]', 'SampleTime', 'Ts');

        case 'ardupilot'
            buildArduPilotMathSubsystem(sys, 'Ctrl_Pitch', cfg);
            buildArduPilotMathSubsystem(sys, 'Ctrl_Yaw',   cfg);
            add_block('simulink/Sources/Constant', B('Tau_P'), 'Value', 'AP_tau_p',     'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('KpR_P'), 'Value', 'AP_rate_kp_p', 'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('KiR_P'), 'Value', 'AP_rate_ki_p', 'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('KdR_P'), 'Value', 'AP_rate_kd_p', 'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('FF_P'),  'Value', 'AP_rate_ff_p', 'SampleTime', 'Ts');

            add_block('simulink/Sources/Constant', B('Tau_Y'), 'Value', 'AP_tau_y',     'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('KpR_Y'), 'Value', 'AP_rate_kp_y', 'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('KiR_Y'), 'Value', 'AP_rate_ki_y', 'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('KdR_Y'), 'Value', 'AP_rate_kd_y', 'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('FF_Y'),  'Value', 'AP_rate_ff_y', 'SampleTime', 'Ts');

        case 'fuzzy_pid'
            buildFuzzyPIDMathSubsystem(sys, 'Ctrl_Pitch', cfg);
            buildFuzzyPIDMathSubsystem(sys, 'Ctrl_Yaw',   cfg);
            add_block('simulink/Sources/Constant', B('G0_P'), 'Value', '[Kp0_p; Ki0_p; Kd0_p]', 'SampleTime', 'Ts');
            add_block('simulink/Sources/Constant', B('G0_Y'), 'Value', '[Kp0_y; Ki0_y; Kd0_y]', 'SampleTime', 'Ts');

            buildFuzzyPreprocMathSubsystem(sys, 'FuzzyPrep_P', cfg);
            buildFuzzyPreprocMathSubsystem(sys, 'FuzzyPrep_Y', cfg);
            add_block(getFuzzyBlockPath(), B('FLC_P'));
            add_block(getFuzzyBlockPath(), B('FLC_Y'));
            set_param(B('FLC_P'), 'FIS', 'fis_vtail');
            set_param(B('FLC_Y'), 'FIS', 'fis_vtail');
    end

    % Subsistem Matematika V-Tail Mixer & Inverse Mixer:
    buildVTailMixerMathSubsystem(sys,    'VTail_Mixer', uav);
    buildVTailInvMixerMathSubsystem(sys, 'Inv_Mixer',   uav);

    % Dinamika Aktuator Servo Ruddervator (Slew Rate Limiter + First Order Lag):
    sides = {'L', 'R'};
    for s = 1:2
        add_block('simulink/Discontinuities/Rate Limiter', B(['RateLim_' sides{s}]), ...
            'RisingSlewLimit', num2str(cfg.ServoRate), 'FallingSlewLimit', num2str(-cfg.ServoRate));
        add_block('simulink/Discrete/Discrete Transfer Fcn', B(['Servo_' sides{s}]), ...
            'Numerator', 'num_servo_d', 'Denominator', 'den_servo_d', 'SampleTime', 'Ts');
    end

    % Model Plant Aerodinamika 2x2 dengan Cross-Coupling Ekor-V:
    add_block('simulink/Math Operations/Sum', B('Sum_In_Pitch'), 'Inputs', '++');
    pBlocks = {'G_pp', 'pp'; 'G_py', 'py'; 'G_yp', 'yp'; 'G_yy', 'yy'};
    for k = 1:4
        add_block('simulink/Discrete/Discrete Transfer Fcn', B(pBlocks{k,1}), ...
            'Numerator', ['num_' pBlocks{k,2} '_d'], 'Denominator', ['den_' pBlocks{k,2} '_d'], 'SampleTime', 'Ts');
    end
    add_block('simulink/Math Operations/Sum', B('Sum_Pitch_Coupled'), 'Inputs', '++');
    add_block('simulink/Math Operations/Sum', B('Sum_Yaw_Coupled'),   'Inputs', '++');

    % --- Pengabelan Internal Loop ---
    L('Sum_Pitch_Coupled/1', 'Meas_Pitch/1'); L('Noise_Pitch/1', 'Meas_Pitch/2');
    L('Sum_Yaw_Coupled/1',   'Meas_Yaw/1');   L('Noise_Yaw/1',   'Meas_Yaw/2');

    L('R_Pitch/1',    'Ctrl_Pitch/1');
    L('Meas_Pitch/1', 'Ctrl_Pitch/2');
    L('R_Yaw/1',      'Ctrl_Yaw/1');
    L('Meas_Yaw/1',   'Ctrl_Yaw/2');

    switch mode
        case 'classic_pid'
            L('G0_P/1', 'Ctrl_Pitch/3');
            L('G0_Y/1', 'Ctrl_Yaw/3');
        case 'ardupilot'
            L('Tau_P/1', 'Ctrl_Pitch/3');
            L('KpR_P/1', 'Ctrl_Pitch/4');
            L('KiR_P/1', 'Ctrl_Pitch/5');
            L('KdR_P/1', 'Ctrl_Pitch/6');
            L('FF_P/1',  'Ctrl_Pitch/7');
            L('Tau_Y/1', 'Ctrl_Yaw/3');
            L('KpR_Y/1', 'Ctrl_Yaw/4');
            L('KiR_Y/1', 'Ctrl_Yaw/5');
            L('KdR_Y/1', 'Ctrl_Yaw/6');
            L('FF_Y/1',  'Ctrl_Yaw/7');
        case 'fuzzy_pid'
            L('G0_P/1',        'Ctrl_Pitch/3');
            L('G0_Y/1',        'Ctrl_Yaw/3');
            L('R_Pitch/1',     'FuzzyPrep_P/1');
            L('Meas_Pitch/1',  'FuzzyPrep_P/2');
            L('FuzzyPrep_P/1', 'FLC_P/1');
            L('FLC_P/1',       'Ctrl_Pitch/4');
            L('R_Yaw/1',       'FuzzyPrep_Y/1');
            L('Meas_Yaw/1',    'FuzzyPrep_Y/2');
            L('FuzzyPrep_Y/1', 'FLC_Y/1');
            L('FLC_Y/1',       'Ctrl_Yaw/4');
    end

    L('Ctrl_Pitch/1',  'VTail_Mixer/1');
    L('Ctrl_Yaw/1',    'VTail_Mixer/2');
    L('VTail_Mixer/1', 'RateLim_L/1');
    L('VTail_Mixer/2', 'RateLim_R/1');
    L('RateLim_L/1',   'Servo_L/1');
    L('RateLim_R/1',   'Servo_R/1');
    L('Servo_L/1',     'Inv_Mixer/1');
    L('Servo_R/1',     'Inv_Mixer/2');

    L('Inv_Mixer/1',    'Sum_In_Pitch/1');
    L('Dist_Pitch/1',   'Sum_In_Pitch/2');
    L('Sum_In_Pitch/1', 'G_pp/1');
    L('Inv_Mixer/1',    'G_yp/1');
    L('Inv_Mixer/2',    'G_py/1');
    L('Inv_Mixer/2',    'G_yy/1');

    L('G_pp/1', 'Sum_Pitch_Coupled/1');
    L('G_py/1', 'Sum_Pitch_Coupled/2');
    L('G_yp/1', 'Sum_Yaw_Coupled/1');
    L('G_yy/1', 'Sum_Yaw_Coupled/2');

    L('Sum_Pitch_Coupled/1', 'Pitch/1');
    L('Sum_Yaw_Coupled/1',   'Yaw/1');
    L('Servo_L/1',           'RV_L/1');
    L('Servo_R/1',           'RV_R/1');
    L('Ctrl_Pitch/2',        'Gains_Pitch/1');
    L('Ctrl_Yaw/2',          'Gains_Yaw/1');

    try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
end

function fis = buildEnhancedFIS(cfg)
% Membangun FIS Mamdani 5x5 untuk Online Self-Tuning Gain PID
    fis = mamfis('Name', 'Enhanced_FuzzyPID_VTail');

    eR = cfg.ErrRange;
    fis = addInput(fis, eR, 'Name', 'Error');
    fis = addMF(fis, 'Error', 'trapmf', [-eR(2) -eR(2) 0.6*eR(1) 0.3*eR(1)], 'Name', 'NB');
    fis = addMF(fis, 'Error', 'trimf',  [0.6*eR(1) 0.3*eR(1) 0],              'Name', 'NS');
    fis = addMF(fis, 'Error', 'trimf',  [0.3*eR(1) 0 0.3*eR(2)],              'Name', 'ZE');
    fis = addMF(fis, 'Error', 'trimf',  [0 0.3*eR(2) 0.6*eR(2)],              'Name', 'PS');
    fis = addMF(fis, 'Error', 'trapmf', [0.3*eR(2) 0.6*eR(2) eR(2) eR(2)],    'Name', 'PB');

    deR = cfg.dErrRange;
    fis = addInput(fis, deR, 'Name', 'dError');
    fis = addMF(fis, 'dError', 'trapmf', [-deR(2) -deR(2) 0.6*deR(1) 0.3*deR(1)], 'Name', 'NB');
    fis = addMF(fis, 'dError', 'trimf',  [0.6*deR(1) 0.3*deR(1) 0],                'Name', 'NS');
    fis = addMF(fis, 'dError', 'trimf',  [0.3*deR(1) 0 0.3*deR(2)],                'Name', 'ZE');
    fis = addMF(fis, 'dError', 'trimf',  [0 0.3*deR(2) 0.6*deR(2)],                'Name', 'PS');
    fis = addMF(fis, 'dError', 'trapmf', [0.3*deR(2) 0.6*deR(2) deR(2) deR(2)],   'Name', 'PB');

    outVars   = {'dKp', 'dKi', 'dKd'};
    outLimits = [cfg.dKpRange, cfg.dKiRange, cfg.dKdRange];
    for k = 1:3
        lim = outLimits(k);
        fis = addOutput(fis, [-lim lim], 'Name', outVars{k});
        fis = addMF(fis, outVars{k}, 'trimf', [-lim -lim 0],        'Name', 'Turun');
        fis = addMF(fis, outVars{k}, 'trimf', [-0.5*lim 0 0.5*lim], 'Name', 'Tetap');
        fis = addMF(fis, outVars{k}, 'trimf', [0 lim lim],          'Name', 'Naik');
    end

    ruleList = [
        1 1  3 1 2  1 1;
        1 2  3 1 3  1 1;
        1 3  3 1 3  1 1;
        1 4  2 2 3  1 1;
        1 5  1 3 2  1 1;
        2 1  3 1 2  1 1;
        2 2  3 1 3  1 1;
        2 3  2 2 3  1 1;
        2 4  2 2 2  1 1;
        2 5  1 3 2  1 1;
        3 1  2 1 3  1 1;
        3 2  2 2 3  1 1;
        3 3  1 3 1  1 1;
        3 4  2 2 3  1 1;
        3 5  2 1 3  1 1;
        4 1  1 3 2  1 1;
        4 2  2 2 2  1 1;
        4 3  2 2 3  1 1;
        4 4  3 1 3  1 1;
        4 5  3 1 2  1 1;
        5 1  1 3 2  1 1;
        5 2  2 2 3  1 1;
        5 3  3 1 3  1 1;
        5 4  3 1 3  1 1;
        5 5  3 1 2  1 1
    ];
    fis = addRule(fis, ruleList);
end

function analyze3WayResults(out, cfg, uav)
    t   = out.tout;
    yp  = out.get('log_pitch');
    yy  = out.get('log_yaw');
    rvP = out.get('log_rv_pid');
    rvA = out.get('log_rv_ardu');
    rvF = out.get('log_rv_fuzzy');
    gp  = out.get('log_gain_p');
    if ndims(gp) == 3, gp = squeeze(gp).'; end

    t1p = cfg.PitchStep(1); Ap = cfg.PitchStep(2);
    t1y = cfg.YawStep(1);   Ay = cfg.YawStep(2);
    td  = cfg.Dist(1);

    ctrlNames  = {'PID Klasik', 'Pixhawk ArduPilot', 'Enhanced Fuzzy-PID'};
    cols       = [2 3 4];
    all_rv     = {rvP, rvA, rvF};
    metricData = zeros(3, 16);
    sm         = max(1, round(0.08 / cfg.Ts));

    for c = 1:3
        pitch = yp(:, cols(c));
        yaw   = yy(:, cols(c));
        rv    = all_rv{c};
        mp    = computeStepMetrics(t, movmean(pitch, sm), Ap, t1p, t1y);
        my    = computeStepMetrics(t, movmean(yaw,   sm), Ay, t1y, td);
        win_c = (t >= t1y & t < td);
        win_d = (t >= td);
        cross = max(abs(pitch(win_c) - Ap));
        dist  = max(abs(pitch(win_d) - Ap));
        iaeD  = trapz(t(win_d), abs(pitch(win_d) - Ap));
        tv    = sum(abs(diff(rv(:,1)))) + sum(abs(diff(rv(:,2))));
        metricData(c, :) = [mp.OS, my.OS, mp.Tr, my.Tr, mp.Ts, my.Ts, ...
                            mp.IAE, my.IAE, mp.ITAE, my.ITAE, mp.SSE, my.SSE, ...
                            rad2deg(cross), rad2deg(dist), iaeD, tv];
    end

    varHeaders = {
        'OS_Pitch_pct', 'OS_Yaw_pct', ...
        'Tr_Pitch_s',   'Tr_Yaw_s', ...
        'Ts2_Pitch_s',  'Ts2_Yaw_s', ...
        'IAE_Pitch',    'IAE_Yaw', ...
        'ITAE_Pitch',   'ITAE_Yaw', ...
        'SSE_Pitch_deg','SSE_Yaw_deg', ...
        'CrossCouple_deg', 'GustPeak_deg', ...
        'Gust_IAE',     'Actuator_TV'
    };
    T_metrics = array2table(metricData, 'VariableNames', varHeaders, 'RowNames', ctrlNames);
    fprintf('\n======== TABEL KOMPARASI KESTABILAN DINAMIS (WS = %.2f m, Lf = %.0f mm) ========\n', ...
            uav.b, uav.L_fuse*1000);
    disp(T_metrics);

    writetable(T_metrics, 'Hasil_Metrik_VTail_1400mm.csv', 'WriteRowNames', true);
    assignin('base', 'Tabel_Hasil_Metrik', T_metrics);

    fig = figure('Name', 'Komparasi Kontrol Sikap UAV Middle-Wing V-Tail (WS 1.4m)', ...
                 'Color', 'w', 'Position', [40 40 1350 850]);
    tl  = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    nexttile;
    plot(t, rad2deg(yp(:,1)), 'k--', 'LineWidth', 1.4); hold on;
    plot(t, rad2deg(yp(:,2)), 'b',   'LineWidth', 1.2);
    plot(t, rad2deg(yp(:,3)), 'm',   'LineWidth', 1.2);
    plot(t, rad2deg(yp(:,4)), 'r',   'LineWidth', 1.4);
    grid on; title('Respons Sudut Sikap Pitch (\theta)');
    ylabel('Pitch (deg)'); xlabel('Waktu (s)');
    legend({'Setpoint', 'PID Klasik', 'Pixhawk ArduPilot', 'Enhanced Fuzzy-PID'}, 'Location', 'best');

    nexttile;
    plot(t, rad2deg(yy(:,1)), 'k--', 'LineWidth', 1.4); hold on;
    plot(t, rad2deg(yy(:,2)), 'b',   'LineWidth', 1.2);
    plot(t, rad2deg(yy(:,3)), 'm',   'LineWidth', 1.2);
    plot(t, rad2deg(yy(:,4)), 'r',   'LineWidth', 1.4);
    grid on; title('Respons Sudut Sikap Yaw (\psi)');
    ylabel('Yaw (deg)'); xlabel('Waktu (s)');
    legend({'Setpoint', 'PID Klasik', 'Pixhawk ArduPilot', 'Enhanced Fuzzy-PID'}, 'Location', 'best');

    nexttile;
    plot(t, rad2deg(yp(:,2) - yp(:,1)), 'b', 'LineWidth', 1.1); hold on;
    plot(t, rad2deg(yp(:,3) - yp(:,1)), 'm', 'LineWidth', 1.1);
    plot(t, rad2deg(yp(:,4) - yp(:,1)), 'r', 'LineWidth', 1.3);
    grid on; title('Error Pitch (Cross-Coupling t=5.5s & Gust t=9.5s)');
    ylabel('Error (deg)'); xlabel('Waktu (s)');
    legend({'PID Klasik', 'Pixhawk ArduPilot', 'Enhanced Fuzzy-PID'}, 'Location', 'best');

    nexttile;
    plot(t, rad2deg(yy(:,2) - yy(:,1)), 'b', 'LineWidth', 1.1); hold on;
    plot(t, rad2deg(yy(:,3) - yy(:,1)), 'm', 'LineWidth', 1.1);
    plot(t, rad2deg(yy(:,4) - yy(:,1)), 'r', 'LineWidth', 1.3);
    grid on; title('Error Yaw');
    ylabel('Error (deg)'); xlabel('Waktu (s)');
    legend({'PID Klasik', 'Pixhawk ArduPilot', 'Enhanced Fuzzy-PID'}, 'Location', 'best');

    nexttile;
    plot(t, rvP(:,1), 'b', 'LineWidth', 1.0); hold on;
    plot(t, rvA(:,1), 'm', 'LineWidth', 1.0);
    plot(t, rvF(:,1), 'r', 'LineWidth', 1.2);
    grid on; title('Defleksi Ruddervator Kiri (Ternormalisasi -1 s.d 1)');
    ylabel('Defleksi'); xlabel('Waktu (s)');
    legend({'PID Klasik', 'Pixhawk ArduPilot', 'Enhanced Fuzzy-PID'}, 'Location', 'best');

    nexttile;
    plot(t, gp(:,1), 'r', 'LineWidth', 1.3); hold on;
    plot(t, gp(:,2), 'g', 'LineWidth', 1.3);
    plot(t, gp(:,3), 'b', 'LineWidth', 1.3);
    grid on; title('Adaptasi Online Gain Kp(t), Ki(t), Kd(t) (Fuzzy-PID Pitch)');
    ylabel('Nilai Gain'); xlabel('Waktu (s)');
    legend({'Kp(t)', 'Ki(t)', 'Kd(t)'}, 'Location', 'best');

    title(tl, sprintf('KONTROL ATTITUDE UAV MIDDLE-WING V-TAIL (WS = %.2f m, V0 = %.0f m/s [30-50 m/s])', ...
          uav.b, uav.V0), 'FontSize', 12, 'FontWeight', 'bold');
    try
        exportgraphics(fig, 'Perbandingan_Kontroler_VTail_1400mm.png', 'Resolution', 200);
    catch
    end
end

function m = computeStepMetrics(t, y, A, t0, t1)
    idx = (t >= t0 & t < t1);
    tt  = t(idx) - t0;
    yy  = y(idx);
    m.OS = max(0, (max(yy) - A) / abs(A) * 100);
    i10  = find(yy >= 0.10*A, 1);
    i90  = find(yy >= 0.90*A, 1);
    if isempty(i10) || isempty(i90), m.Tr = NaN; else, m.Tr = tt(i90) - tt(i10); end
    out = find(abs(yy - A) > 0.02*abs(A), 1, 'last');
    if isempty(out), m.Ts = 0; elseif out == numel(yy), m.Ts = NaN; else, m.Ts = tt(out + 1); end
    e      = abs(A - yy);
    m.IAE  = trapz(tt, e);
    m.ITAE = trapz(tt, tt .* e);
    n_end  = max(1, round(0.4 / (t(2) - t(1))));
    m.SSE  = rad2deg(mean(abs(A - yy(end-n_end+1:end))));
end

function sanitizeERTForArduPilotChibiOS(ertDir)
% Menyelaraskan kode C keluaran Embedded Coder (ert.tlc) dengan aturan kompilator
% ChibiOS/Waf ArduPilot Plane-4.7.3 pada Pixhawk 6C (STM32H743xx):
%   1) Menghapus ert_main.c/h agar tidak bentrok dengan main() milik ArduPilot.
%   2) Menghapus file rt_nonfinite/rtGetNaN/rtGetInf usang jika SupportNonFinite='off'.
%   3) Memindahkan array lokal >= 8 elemen ke static agar stack frame < 1300 byte.
%   4) Mengganti perbandingan ==/!= pada trimf/trapmf serta membungkus pragma GCC.
%   5) Menambahkan fungsi Pixhawk6C_FuzzyPID_VTail_Embed_reset_states() untuk
%      bumpless transfer saat transisi MANUAL <-> FBWA/STABILIZE atau kondisi darat.
    if ~isfolder(ertDir), return; end

    cPath = fullfile(ertDir, 'Pixhawk6C_FuzzyPID_VTail_Embed.c');
    hPath = fullfile(ertDir, 'Pixhawk6C_FuzzyPID_VTail_Embed.h');
    if ~isfile(cPath) || ~isfile(hPath), return; end

    for fn = {'ert_main.c', 'ert_main.h'}
        f = fullfile(ertDir, fn{1});
        if isfile(f), delete(f); end
    end

    cTxt = fileread(cPath);
    hTxt = fileread(hPath);

    hasNonFinite = ~isempty(regexp(cTxt, 'rtIsNaN|rtIsInf|rt_InitInfAndNaN|rtGetNaN|rtGetInf', 'once')) || ...
                   ~isempty(regexp(hTxt, 'rtIsNaN|rtIsInf|rt_InitInfAndNaN|rtGetNaN|rtGetInf', 'once'));
    if ~hasNonFinite
        for fn = {'rt_nonfinite.c', 'rt_nonfinite.h', 'rtGetNaN.c', 'rtGetNaN.h', 'rtGetInf.c', 'rtGetInf.h'}
            f = fullfile(ertDir, fn{1});
            if isfile(f), delete(f); end
        end
    end

    % 1. Ubah deklarasi array lokal berukuran >= 8 elemen menjadi static agar stack ringan
    lines = regexp(cTxt, '\r?\n', 'split');
    inFunc = false;
    braceDepth = 0;
    for k = 1:numel(lines)
        ln = lines{k};
        tok = regexp(ln, '^(\s+)(real(?:32|64)?_T|int(?:8|16|32)_T|uint(?:8|16|32)_T)\s+(\w+)\[(\d+)\];', 'tokens', 'once');
        if ~isempty(tok) && braceDepth >= 1
            arrLen = str2double(tok{4});
            if arrLen >= 8
                lines{k} = sprintf('%sstatic %s %s[%s];', tok{1}, tok{2}, tok{3}, tok{4});
            end
        end
        nOpen  = count(ln, '{');
        nClose = count(ln, '}');
        braceDepth = braceDepth + nOpen - nClose;
        if braceDepth < 0, braceDepth = 0; end
        inFunc = braceDepth > 0; %#ok<NASGU>
    end
    cTxt = strjoin(lines, sprintf('\n'));

    % 2. Hindari -Wfloat-equal di trimf/trapmf serta pastikan <math.h> tersedia
    cTxt = strrep(cTxt, 'if (a != b)',                   'if (fabs(a - b) > 1e-12)');
    cTxt = strrep(cTxt, 'if (b != c)',                   'if (fabs(b - c) > 1e-12)');
    cTxt = strrep(cTxt, 'if (x[i] == b)',                'if (fabs(x[i] - b) <= 1e-12)');
    cTxt = strrep(cTxt, '(params[0] != params[1])',      '(fabs(params[0] - params[1]) > 1e-12)');
    cTxt = strrep(cTxt, '(params[2] != params[3])',      '(fabs(params[2] - params[3]) > 1e-12)');
    cTxt = strrep(cTxt, '(params[1] != params[2])',      '(fabs(params[1] - params[2]) > 1e-12)');
    cTxt = strrep(cTxt, 'if (x == params[1])',           'if (fabs(x - params[1]) <= 1e-12)');

    % 3. Bungkus pragma GCC di .c agar warning -Wdouble-promotion/-Wfloat-equal/-Wmissing-declarations aman
    pragmaStart = sprintf(['#if defined(__GNUC__)\n' ...
                           '#pragma GCC diagnostic push\n' ...
                           '#pragma GCC diagnostic ignored "-Wfloat-equal"\n' ...
                           '#pragma GCC diagnostic ignored "-Wdouble-promotion"\n' ...
                           '#pragma GCC diagnostic ignored "-Wmissing-declarations"\n' ...
                           '#endif\n']);
    pragmaEnd   = sprintf('#if defined(__GNUC__)\n#pragma GCC diagnostic pop\n#endif\n');
    if ~contains(cTxt, '#pragma GCC diagnostic ignored "-Wdouble-promotion"')
        cTxt = regexprep(cTxt, '(#include\s+"Pixhawk6C_FuzzyPID_VTail_Embed_private\.h")', ...
            ['$1' sprintf('\n') pragmaStart], 'once');
        if ~contains(cTxt, pragmaStart)
            cTxt = [pragmaStart cTxt];
        end
    end
    if ~contains(cTxt, '<math.h>')
        cTxt = regexprep(cTxt, '(#pragma GCC diagnostic push)', ['#include <math.h>' sprintf('\n') '$1'], 'once');
    end

    % 4. Petakan DW state secara dinamis dari struct DW_Pixhawk6C_FuzzyPID_VTail_E_T saja
    cTxt = regexprep(cTxt, '\n/\* Bumpless-transfer & safety state reset helper for ArduPlane \*/.*?#endif\s*$', '', 'dotall');
    dwInitLines = {};
    subMap = containers.Map();
    hierMatches = regexp(hTxt, '''(<S\d+>)''\s*:\s*''Pixhawk6C_FuzzyPID_VTail_Embed/([^'']+)''', 'tokens');
    for i = 1:numel(hierMatches)
        subMap(hierMatches{i}{1}) = hierMatches{i}{2};
    end
    dwBlock = regexp(hTxt, 'typedef\s+struct\s*\{([^}]*)\}\s*DW_Pixhawk6C_FuzzyPID_VTail_E_T;', 'tokens', 'once');
    if ~isempty(dwBlock)
        dwFields = regexp(dwBlock{1}, 'real\w*_T\s+(\w+);\s*/\*\s*''(<S\d+>)/([^'']+)''', 'tokens');
        for i = 1:numel(dwFields)
            fld  = dwFields{i}{1};
            sTag = dwFields{i}{2};
            blk  = dwFields{i}{3};
            sPath = '';
            if isKey(subMap, sTag), sPath = subMap(sTag); end
            if strcmp(blk, 'Int_I')
                dwInitLines{end+1} = sprintf('  Pixhawk6C_FuzzyPID_VTail_Emb_DW.%s = 0.0;', fld); %#ok<AGROW>
            elseif contains(sPath, 'Pitch') || strcmp(sPath, 'FuzzyPrep_P')
                dwInitLines{end+1} = sprintf('  Pixhawk6C_FuzzyPID_VTail_Emb_DW.%s = pitch_rad;', fld); %#ok<AGROW>
            elseif contains(sPath, 'Yaw') || strcmp(sPath, 'FuzzyPrep_Y')
                dwInitLines{end+1} = sprintf('  Pixhawk6C_FuzzyPID_VTail_Emb_DW.%s = yaw_rad;', fld); %#ok<AGROW>
            else
                dwInitLines{end+1} = sprintf('  Pixhawk6C_FuzzyPID_VTail_Emb_DW.%s = 0.0;', fld); %#ok<AGROW>
            end
        end
    end

    resetFnBody = sprintf(['\n/* Bumpless-transfer & safety state reset helper for ArduPlane */\n' ...
        'void Pixhawk6C_FuzzyPID_VTail_Embed_reset_states(real_T pitch_rad, real_T yaw_rad)\n{\n%s\n}\n'], ...
        strjoin(dwInitLines, sprintf('\n')));

    if ~contains(cTxt, 'Pixhawk6C_FuzzyPID_VTail_Embed_reset_states')
        cTxt = [cTxt resetFnBody];
    end
    if ~contains(cTxt, '#pragma GCC diagnostic pop')
        cTxt = [cTxt sprintf('\n') pragmaEnd];
    end

    fid = fopen(cPath, 'w'); fprintf(fid, '%s', cTxt); fclose(fid);

    if ~contains(hTxt, 'Pixhawk6C_FuzzyPID_VTail_Embed_reset_states')
        hTxt = regexprep(hTxt, '(extern void Pixhawk6C_FuzzyPID_VTail_Embed_terminate\(void\);)', ...
            ['$1' sprintf('\n') 'extern void Pixhawk6C_FuzzyPID_VTail_Embed_reset_states(real_T pitch_rad, real_T yaw_rad);'], 'once');
        fid = fopen(hPath, 'w'); fprintf(fid, '%s', hTxt); fclose(fid);
    end
end
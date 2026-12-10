%% Pitch halkalari Simulink'te: model, otopilotun gercek ucustaki komutuyla ucagi tahmin ediyor mu?
%
% Kullanim:
%   1) Bu betigin 1. bolumunu calistir (veri + parametreler workspace'e).
%   2) Simulink modelini kur (pitch_halka.slx; tarif asagida) ya da cevap
%      anahtarini kullan: model_adi = 'pitch_halka_ref' (pitch_simulink_ref.m kurar).
%   3) 2. bolumu calistir: simule et, ucusla karsilastir.
%
% Ucus: sil_seed42_20261118_184828 (Rascal, SIL, +50 m irtifa adimi 40. s'de).
% Pencere 35-90 s: kanatlar duz (yatis < 1,2 deg), otopilotun dis halkasi
% pitch komutu uretiyor (-1,6 ... +4,7 deg). Bu komut modele girdi olarak
% verilir; model kendi theta'sini uretir, ucusun gercek theta'siyla kiyaslanir.
%
% Modelin yapisi (otopilot autopilot/control/cascade.c ile ayni):
%
%  pitch_cmd -->(+)--> pitch_kp --> sinir +-q_max --> ZOH 0,02 s (50 Hz)
%                -^                                        |
%                |                                       q_cmd
%                |                                         v
%                |                         (+)--> PI (q_kp, q_ki, 100 Hz) --> -1 --> 1 tik gecikme
%                |                          -^                                          |
%                |                          |                                       elevator
%                |                          |                                           v
%              theta <-- 1/s (integrator) <-- q <-------- ucak G(s) (tanilama_pitch.m)
%
% Sapma bicimi: girdi ve cikti ucusun pencere basindaki theta'sina gore; trim
% elevator'u PI'nin integrali tutar (modelde 0'dan baslar).

kok = fileparts(fileparts(fileparts(mfilename('fullpath'))));
% Ctrl+Enter (bolum calistirma) betigi gecici bir kopyadan kosturur; o zaman
% mfilename yanlis klasoru verir: editorde acik dosyanin yolu ya da pwd denenir.
if ~isfolder(fullfile(kok, 'data', 'sil'))
    try
        kok = fileparts(fileparts(fileparts(matlab.desktop.editor.getActiveFilename)));
    catch
    end
end
if ~isfolder(fullfile(kok, 'data', 'sil')), kok = pwd; end
if ~isfolder(fullfile(kok, 'data', 'sil'))
    error('Repo koku bulunamadi: MATLAB''da once  cd C:\graduation  yaz.');
end

% --- ucus verisi
ucus = load(fullfile(kok, 'data', 'sil', 'sil_seed42_20261118_184828.mat'));
m = ucus.t >= 35 & ucus.t < 90;
t_u = ucus.t(m) - ucus.t(find(m, 1));          % 0'dan baslasin
theta0 = ucus.theta(find(m, 1));
pitch_cmd_in = [t_u, ucus.pitch_cmd(m) - theta0];   % [zaman, deger]: From Workspace bicimi
theta_ucus = ucus.theta(m) - theta0;
ele_ucus = ucus.u_ele(m);
T_son = t_u(end);

% --- ucak modeli (tanilama_pitch.m'nin ciktisi)
pm = load(fullfile(kok, 'data', 'sil', 'sil_seed42_20261210_135436_pitch_model.mat'), 'p');
K = pm.p(1); zeta = pm.p(2); wn = pm.p(3);
ucak_pay = K * wn^2;                    % Transfer Fcn bloğu: pay
ucak_payda = [1, 2*zeta*wn, wn^2];      % Transfer Fcn bloğu: payda

% --- otopilot kazanclari (aircraft/rascal110.yaml)
q_kp = 2.0;
q_ki = 1.5;
pitch_kp = 1.5;
q_max = deg2rad(15);
Ts_ic = 0.01;     % ic halka 100 Hz
Ts_orta = 0.02;   % orta halka 50 Hz

if ~exist('model_adi', 'var'), model_adi = 'pitch_halka'; end
fprintf('Veri hazir: %.0f s, pitch_cmd %.1f ... %.1f deg. Model: %s.slx\n', T_son, ...
        rad2deg(min(pitch_cmd_in(:,2))), rad2deg(max(pitch_cmd_in(:,2))), model_adi);

%% 2) Simule et ve karsilastir
% Model ciktilari "To Workspace" bloklariyla: theta_sim ve ele_sim (Array, Ts 0,01).
cd(fullfile(kok, 'analysis', 'matlab'));
if ~isfile([model_adi '.slx']) && ~bdIsLoaded(model_adi)
    fprintf('%s.slx henuz yok: once modeli kur (ya da model_adi = ''pitch_halka_ref'').\n', model_adi);
    return
end
out = sim(model_adi, 'StopTime', num2str(T_son));
theta_sim = out.theta_sim(:);
ele_sim = out.ele_sim(:);
n = min(numel(theta_sim), numel(theta_ucus));
ts = (0:n-1)' * Ts_ic;

fitp = @(y, yh) 100 * (1 - norm(y - yh) / norm(y - mean(y)));
hata = rad2deg(theta_sim(1:n) - theta_ucus(1:n));
fprintf('theta: fit %.1f %%, hata RMS %.2f deg, en buyuk %.2f deg\n', ...
        fitp(theta_ucus(1:n), theta_sim(1:n)), sqrt(mean(hata.^2)), max(abs(hata)));

figure('Name', 'Simulink vs ucus');
subplot(2,1,1);
plot(t_u, rad2deg(pitch_cmd_in(:,2)), ':', t_u, rad2deg(theta_ucus), ts, rad2deg(theta_sim(1:n)), '--');
legend('pitch komutu (otopilot)', 'theta: ucak (FlightGear)', 'theta: Simulink modeli');
ylabel('deg (pencere basina gore)'); grid on;
title(sprintf('+50 m irtifa adimi, pitch: fit %.0f %%', fitp(theta_ucus(1:n), theta_sim(1:n))));
subplot(2,1,2);
plot(t_u, ele_ucus - ele_ucus(1), ts, ele_sim(1:n), '--');
legend('elevator: ucus (trimden sapma)', 'elevator: Simulink'); ylabel('elevator'); xlabel('t [s]'); grid on;

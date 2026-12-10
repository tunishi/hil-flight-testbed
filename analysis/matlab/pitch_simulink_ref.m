%% Cevap anahtari: pitch_halka_ref.slx modelini kodla kurar
% Kendi modelini (pitch_halka.slx) elle kurarken takilirsan bununla karsilastir:
%   pitch_simulink_ref            % modeli kurar ve acar
%   model_adi = 'pitch_halka_ref'; pitch_simulink   % onunla calistirir
% Blok parametreleri workspace degiskenleri (pitch_simulink.m 1. bolum).

mdl = 'pitch_halka_ref';
klasor = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
if isfile(fullfile(klasor, [mdl '.slx'])), delete(fullfile(klasor, [mdl '.slx'])); end
new_system(mdl);
set_param(mdl, 'Solver', 'ode4', 'FixedStep', '0.001', 'StopTime', 'T_son');

b = @(ad) [mdl '/' ad];
ekle = @(kaynak, ad, konum, varargin) add_block(kaynak, b(ad), 'Position', konum, varargin{:});

% Orta halka (50 Hz): theta hatasi -> q komutu
ekle('simulink/Sources/From Workspace', 'pitch_cmd', [20 100 110 130], ...
     'VariableName', 'pitch_cmd_in', 'Interpolate', 'off', 'SampleTime', 'Ts_ic', ...
     'OutputAfterFinalValue', 'Holding final value');
ekle('simulink/Math Operations/Sum', 'e_theta', [150 105 170 125], 'Inputs', '+-', 'IconShape', 'round');
ekle('simulink/Math Operations/Gain', 'pitch_kp', [200 100 240 130], 'Gain', 'pitch_kp');
ekle('simulink/Discontinuities/Saturation', 'q_max', [270 100 310 130], ...
     'UpperLimit', 'q_max', 'LowerLimit', '-q_max');
ekle('simulink/Discrete/Zero-Order Hold', '50 Hz', [340 100 380 130], 'SampleTime', 'Ts_orta');

% Ic halka (100 Hz): q hatasi -> elevator
ekle('simulink/Math Operations/Sum', 'e_q', [420 105 440 125], 'Inputs', '+-', 'IconShape', 'round');
ekle('simulink/Discrete/Discrete PID Controller', 'PI q', [470 95 550 135], ...
     'Controller', 'PI', 'P', 'q_kp', 'I', 'q_ki', 'SampleTime', 'Ts_ic', ...
     'IntegratorMethod', 'Forward Euler');
ekle('simulink/Math Operations/Gain', 'isaret', [580 100 620 130], 'Gain', '-1');
ekle('simulink/Discrete/Unit Delay', '1 tik', [650 100 690 130], 'SampleTime', 'Ts_ic');

% Ucak
ekle('simulink/Continuous/Transfer Fcn', 'ucak G', [720 95 820 135], ...
     'Numerator', 'ucak_pay', 'Denominator', 'ucak_payda');
ekle('simulink/Continuous/Integrator', 'q -> theta', [860 100 890 130]);

% Ciktilar
ekle('simulink/Sinks/To Workspace', 'theta_sim', [940 100 1010 130], ...
     'VariableName', 'theta_sim', 'SaveFormat', 'Array', 'SampleTime', 'Ts_ic');
ekle('simulink/Sinks/To Workspace', 'ele_sim', [720 20 790 50], ...
     'VariableName', 'ele_sim', 'SaveFormat', 'Array', 'SampleTime', 'Ts_ic');

ac = {'autorouting', 'on'};
add_line(mdl, 'pitch_cmd/1', 'e_theta/1', ac{:});
add_line(mdl, 'e_theta/1', 'pitch_kp/1', ac{:});
add_line(mdl, 'pitch_kp/1', 'q_max/1', ac{:});
add_line(mdl, 'q_max/1', '50 Hz/1', ac{:});
add_line(mdl, '50 Hz/1', 'e_q/1', ac{:});
add_line(mdl, 'e_q/1', 'PI q/1', ac{:});
add_line(mdl, 'PI q/1', 'isaret/1', ac{:});
add_line(mdl, 'isaret/1', '1 tik/1', ac{:});
add_line(mdl, '1 tik/1', 'ucak G/1', ac{:});
add_line(mdl, 'ucak G/1', 'q -> theta/1', ac{:});
add_line(mdl, 'q -> theta/1', 'theta_sim/1', ac{:});
add_line(mdl, '1 tik/1', 'ele_sim/1', ac{:});
add_line(mdl, 'ucak G/1', 'e_q/2', ac{:});          % q geri beslemesi
add_line(mdl, 'q -> theta/1', 'e_theta/2', ac{:});  % theta geri beslemesi

save_system(mdl, fullfile(klasor, [mdl '.slx']));
open_system(mdl);
fprintf('%s.slx kuruldu.\n', mdl);

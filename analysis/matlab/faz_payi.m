%% Pitch hizi (q) halkasinin kararlilik paylari: ucus modeli + otopilotun PI kazanclari
%
% Once tanilama_pitch.m calismis olmali (..._pitch_model.mat icinde G).
% Gerekli: Control System Toolbox.
%
% Otopilottaki halka (autopilot/control/cascade.c, 100 Hz):
%     elevator = -( q_kp*e + q_ki*integral(e) ),   e = q_cmd - q
% Eksi isaret: FlightGear'da elevator + = burun asagi. Ucak modeli G de negatif
% kazancli; ikisi carpilinca halka kazanci pozitif olur (negatif geri besleme).
%
% Acik halka kazanci L(s) = C(s) * (-G(s)) * gecikme
%   C(s) = q_kp + q_ki/s
%   gecikme: sensorden kumandanin ucaga ulasmasina kadar gecen sure
%
% Faz payi: L'nin genligi 1 oldugu frekansta fazin -180 dereceye uzakligi.
%   Sezgi: halka sinyali bir tur dolasip ayni buyuklukte geri geliyor; faz
%   -180'e ulasirsa geri gelen sinyal duzeltme yerine itme olur ve salinim
%   kendini besler. Faz payi "ne kadar ek gecikmeyi kaldirir" demektir.
%   Kural: 45-60 derece iyi, 30'un alti tehlikeli, 0 = surekli salinim.
% Kazanc payi: faz -180 iken genligin 1'e uzakligi [dB]; kazanci kac kat
%   artirirsak kararsiz olur.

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
model_dosya = fullfile(kok, 'data', 'sil', 'sil_seed42_20261210_135436_pitch_model.mat');
load(model_dosya, 'G');

% aircraft/rascal110.yaml ap_config
q_kp = 2.0;
q_ki = 1.5;

s = tf('s');
C = q_kp + q_ki / s;

%% 1) Gecikmesiz ve nominal gecikmeli halka
% Nominal gecikme varsayimi: 10 ms (bir tik: sensor bu tikte, kumanda FG'ye
% bir sonraki tikte uygulanir) + 5 ms (100 Hz'de sifirinci derece tutmanin
% ortalama gecikmesi, yarim periyot) = 15 ms.
tau_nom = 0.015;
tau_test = 0.015 + 0.050;     % paket_gecikmesi senaryosu: +50 ms

L0   = C * (-G);
Lnom = L0 * exp(-tau_nom * s);
Ltst = L0 * exp(-tau_test * s);

figure('Name', 'Faz payi: nominal');
margin(Lnom); grid on;
% margin() grafigin basligina paylari yazar: Gm = kazanc payi, Pm = faz payi

[gm, pm, wcg, wcp] = margin(Lnom);
fprintf('\nNominal (%.0f ms): faz payi %.1f deg (kesim %.2f Hz), kazanc payi %.1f dB\n', ...
        tau_nom*1e3, pm, wcp/2/pi, 20*log10(gm));
[gm2, pm2, ~, wcp2] = margin(Ltst);
fprintf('+50 ms (%.0f ms):  faz payi %.1f deg (kesim %.2f Hz), kazanc payi %.1f dB\n', ...
        tau_test*1e3, pm2, wcp2/2/pi, 20*log10(gm2));

%% 2) Uc durumu ayni Bode'da karsilastir
figure('Name', 'Bode: gecikmenin etkisi');
bode(L0, Lnom, Ltst, {1, 300}); grid on;
legend('gecikmesiz', sprintf('%.0f ms (nominal)', tau_nom*1e3), ...
       sprintf('%.0f ms (+50 ms paket gecikmesi)', tau_test*1e3), 'Location', 'southwest');
title('Acik halka L = C\cdot(-G)\cdote^{-\taus}: genlik ayni, faz gecikmeyle duser');

%% 3) Kapali halka: q komutuna adim cevabi
% Otopilot "burnu 5 deg/s kaldir" dediginde ucak ne yapar?
T0   = feedback(L0, 1);
Tnom = feedback(Lnom, 1);
Ttst = feedback(Ltst, 1);
figure('Name', 'Kapali halka adim');
step(T0, Tnom, Ttst, 3); grid on;
legend('gecikmesiz', 'nominal', '+50 ms', 'Location', 'southeast');
title('q komutuna adim cevabi (1 = komut)');

%% 4) Hangi gecikmede kararsiz? (gecikme taramasi)
tau = (0:2:100) * 1e-3;
pm_t = zeros(size(tau));
ws = warning('off', 'Control:analysis:MarginUnstable');   % kararsiz bolgede beklenen uyari
for k = 1:numel(tau)
    [~, pm_t(k)] = margin(L0 * exp(-tau(k) * s));
end
warning(ws);
figure('Name', 'Gecikme taramasi');
plot(tau * 1e3, pm_t, 'LineWidth', 1.5); hold on; grid on;
yline(0, 'r', 'kararsiz');
yline(45, '--', 'iyi tasarim siniri');
xline(tau_nom * 1e3, ':', 'nominal');
xline(tau_test * 1e3, ':', '+50 ms');
xlabel('toplam gecikme [ms]'); ylabel('faz payi [deg]');
title('q halkasi: gecikme arttikca faz payi');
i0 = find(pm_t <= 0, 1);
if ~isempty(i0)
    fprintf('Faz payi %.0f ms toplam gecikmede sifira iniyor (ek gecikme %.0f ms).\n', ...
            tau(i0)*1e3, (tau(i0) - tau_nom)*1e3);
end

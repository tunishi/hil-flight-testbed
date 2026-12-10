%% Rascal 110: elevator -> pitch hizi (q) modeli, ucus kaydindan sistem tanilama
%
% Girdi : analysis/matlab_aktar.py'nin urettigi .mat (tests/tanilama/ ucusu).
% Gerekli: yalniz Control System Toolbox (tf, lsim, bode, step).
%          System Identification Toolbox GEREKMEZ: model, simulasyon hatasini
%          fminsearch ile kuculterek uydurulur (output-error yontemi;
%          tfest'in yaptigi da budur).
%
% Fikir: ucagi kara kutu sayiyoruz. Bilinen girdi (exc_ele: trimin ustune
% eklenen elevator sinyali) ve olculen cikti (q: gercek pitch hizi) elimizde.
% Icinde su denklem olan bir kutu ariyoruz:
%
%            K * wn^2
%   G(s) = -----------------------      (kisa donem: 2 kutup)
%          s^2 + 2*zeta*wn*s + wn^2
%
% K   : sabit elevator'de oturdugu pitch hizi / elevator [rad/s birim basina]
% wn  : dogal frekans [rad/s]; burnun ne kadar cabuk tepki verdigi
% zeta: sonum; 1'e yakin = salinimsiz oturur, 0'a yakin = cok salinir
%
% Kestirim icin chirp (genis frekans), dogrulama icin 3211 (model hic gormedi).
% Isaret: FlightGear'da elevator + = burun asagi, yani K negatif cikar.

dosya = 'data\sil\sil_seed42_20261210_135436.mat';
if ~exist('dosya', 'var')
    [f, p] = uigetfile('*.mat', 'Tanilama kaydini sec (data/sil/*.mat)');
    dosya = fullfile(p, f);
end
% Goreli yol repo kokune gore (betik analysis/matlab/ altinda; run() klasoru degistirir)
if ~isfile(dosya)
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
    dosya = fullfile(kok, dosya);
end
d = load(dosya);
Ts = d.Ts;
fprintf('%s\n%d ornek, %.1f s\n', dosya, numel(d.t), d.t(end));

%% 1) Bolumleri ayir
% seg: her tanilama olayinin baslangic/bitis indeksi (matlab_aktar.py yazar)
[t_est, u_est, y_est] = parca(d, bul(d.seg, 'elevator', 'chirp'));
[t_val, u_val, y_val] = parca(d, bul(d.seg, 'elevator', '3211'));

figure('Name', 'Ham veri');
subplot(2,2,1); plot(t_est, u_est); title('Kestirim girdisi: elevator chirp'); ylabel('elevator');
subplot(2,2,3); plot(t_est, rad2deg(y_est)); ylabel('q [deg/s]'); xlabel('t [s]');
subplot(2,2,2); plot(t_val, u_val); title('Dogrulama girdisi: elevator 3211');
subplot(2,2,4); plot(t_val, rad2deg(y_val)); xlabel('t [s]');

%% 2) Modeli uydur
% p = [K, zeta, wn]. Maliyet: modelin simule ettigi q ile olculen q arasindaki
% farkin karelerinin toplami. fminsearch bu maliyeti en kucuk yapan p'yi arar.
model = @(p) tf(p(1) * p(3)^2, [1, 2*p(2)*p(3), p(3)^2]);
maliyet = @(p) sum((lsim(model(p), u_est, t_est) - y_est).^2);

p0 = [-1, 0.7, 8];                      % baslangic tahmini
opt = optimset('Display', 'off', 'TolX', 1e-6, 'TolFun', 1e-10, 'MaxFunEvals', 4000);
p = fminsearch(maliyet, p0, opt);
G = model(p);
G.InputName = 'elevator'; G.OutputName = 'q';

fprintf('\nModel: K = %.3f (rad/s)/birim, zeta = %.2f, wn = %.2f rad/s (%.2f Hz)\n', ...
        p(1), p(2), p(3), p(3)/2/pi);
G

%% 3) Ne kadar tutuyor? (fit %: 100 birebir, 0 = ortalamayi cizmek kadar)
fitp = @(y, yh) 100 * (1 - norm(y - yh) / norm(y - mean(y)));
yh_est = lsim(G, u_est, t_est);
yh_val = lsim(G, u_val, t_val);
fprintf('fit: kestirim verisi %.1f %%, dogrulama verisi (3211, hic gormedi) %.1f %%\n', ...
        fitp(y_est, yh_est), fitp(y_val, yh_val));

figure('Name', 'Dogrulama');
subplot(2,1,1); plot(t_est, rad2deg(y_est), t_est, rad2deg(yh_est), '--');
title(sprintf('Kestirim (chirp): fit %.0f %%', fitp(y_est, yh_est)));
legend('ucak (FlightGear)', 'model'); ylabel('q [deg/s]');
subplot(2,1,2); plot(t_val, rad2deg(y_val), t_val, rad2deg(yh_val), '--');
title(sprintf('Dogrulama (3211, model gormedi): fit %.0f %%', fitp(y_val, yh_val)));
legend('ucak (FlightGear)', 'model'); ylabel('q [deg/s]'); xlabel('t [s]');

%% 4) Frekans ve adim cevabi
figure('Name', 'Bode'); bode(G); grid on;
title('Elevator -> q frekans cevabi');
figure('Name', 'Adim'); step(G, 2); grid on;
title('Elevator +1 adim -> q (burun asagi, q negatif)');

[klasor, ad] = fileparts(dosya);
save(fullfile(klasor, [ad '_pitch_model.mat']), 'G', 'p');

%% --- yerel fonksiyonlar (MATLAB'da betik icindeki fonksiyonlar dosyanin sonunda olmali)
function s = bul(seg, eksen, bicim)
    % matlab_aktar.py'nin seg dizisinden eksen + bicime uyan ilk bolum
    if ~iscell(seg), seg = num2cell(seg); end
    for k = 1:numel(seg)
        if strcmp(strtrim(seg{k}.axis), eksen) && strcmp(strtrim(seg{k}.shape), bicim)
            s = seg{k}; return
        end
    end
    error('bolum yok: %s %s', eksen, bicim);
end

function [t, u, y] = parca(d, s)
    % Girdi: trimin ustune eklenen sinyal (acik dongude trimden sapmanin kendisi).
    % Cikti: q'nun bolumden hemen onceki 0,2 s'lik ortalamadan sapmasi.
    i0 = double(s.i0); i1 = double(s.i1);
    u = d.exc_ele(i0:i1);
    y = d.q(i0:i1) - mean(d.q(i0 - 20 : i0 - 1));
    t = (0:i1 - i0)' * d.Ts;
end

"""
Allan sapması (overlapping Allan deviation).

Sezgi: sensör durağanken çıktıyı tau saniyelik pencerelerde ortala, art arda
iki pencerenin ortalaması ne kadar farklı? Bunu tau'ya karşı log-log çizince
her hata türü kendi eğimiyle görünür:
  eğim -1/2  beyaz gürültü (ARW):   sigma(tau) = N / √tau      -> tau = 1 s'de N okunur
  eğim  0    bias kararsızlığı:      eğrinin dibi
  eğim +1/2  rastgele yürüyüş (RRW): sigma(tau) = K * √(tau/3)  -> tau = 3 s'de K okunur
Kısa pencerede gürültü baskın (ortalama aldıkça azalır), uzun pencerede
sürüklenme baskın (beklerken bias kayar). Dip, "en iyi ortalama süresi"dir.
"""
import numpy as np


def allan_deviation(x, fs, n_taus=40, min_clusters=9):
    """
    x: durağan sensör çıktısı (1B), fs: örnekleme frekansı [Hz].
    (tau [s], adev) döndürür; tau log aralıklı, her tau'da en az
    `min_clusters` bağımsız küme kalacak kadar.
    """
    x = np.asarray(x, dtype=float)
    n = len(x)
    theta = np.concatenate(([0.0], np.cumsum(x))) / fs   # açı gibi entegre büyüklük
    m_max = (n - 1) // min_clusters
    ms = np.unique(np.logspace(0, np.log10(m_max), n_taus).astype(int))
    taus = ms / fs
    adev = np.empty(len(ms))
    for i, m in enumerate(ms):
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        adev[i] = np.sqrt(np.sum(d * d) / (2 * taus[i] ** 2 * (n + 1 - 2 * m)))
    return taus, adev

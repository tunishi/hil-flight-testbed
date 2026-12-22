"""
Eğitilmiş seyir politikasını (stable-baselines3 PPO, MlpPolicy) C başlığına çevirir.

Politika: 15 girdi -> 64 tanh -> 64 tanh -> 3 (deterministik eylem = Gauss
dağılımının ortalaması). Değer ağı ve log_std kartta gerekmez, yazılmaz.
Ağırlıklar float32 olarak, geri okununca bit bit aynı çıkacak şekilde
(%.9g) yazılır.

Çıktılar:
  autopilot/control/nn_weights.h           C çekirdeğinin derlediği ağırlıklar
  autopilot/tests/data/nn_policy_ref.npz   test için: rastgele girdiler ve
                                           torch'un o girdilere verdiği eylem

torch ve stable-baselines3 yalnız bu betiği koşturmak için gerekir; derleme
ve testler başlığı ve .npz'yi kullanır.

Kullanım:
  python autopilot/nn_export.py <final.zip>
"""
import argparse
import hashlib
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
HEADER = os.path.join(HERE, "control", "nn_weights.h")
REF = os.path.join(HERE, "tests", "data", "nn_policy_ref.npz")


def c_array(name, a):
    flat = np.asarray(a, np.float32).ravel()
    for x in flat:  # %.9g float32'yi kayıpsız taşır
        assert np.float32(float("%.9g" % x)) == x
    body = ",\n".join("    " + ", ".join("%.9gf" % x for x in flat[i:i + 6]) for i in range(0, flat.size, 6))
    return f"static const float {name}[{flat.size}] = {{\n{body}\n}};\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("model", help="stable-baselines3 PPO final.zip")
    args = ap.parse_args()

    import torch
    from stable_baselines3 import PPO

    model = PPO.load(args.model, device="cpu")
    p = model.policy
    sd = {k: v.detach().numpy().astype(np.float32) for k, v in p.state_dict().items()}
    w1, b1 = sd["mlp_extractor.policy_net.0.weight"], sd["mlp_extractor.policy_net.0.bias"]
    w2, b2 = sd["mlp_extractor.policy_net.2.weight"], sd["mlp_extractor.policy_net.2.bias"]
    w3, b3 = sd["action_net.weight"], sd["action_net.bias"]
    n_in, n_h = w1.shape[1], w1.shape[0]
    n_out = w3.shape[0]
    assert (n_in, n_h, n_out) == (15, 64, 3) and w2.shape == (64, 64), "beklenen mimari 15-64-64-3"
    assert isinstance(p.mlp_extractor.policy_net[1], torch.nn.Tanh)

    digest = hashlib.sha256(open(args.model, "rb").read()).hexdigest()[:16]
    n_par = w1.size + b1.size + w2.size + b2.size + w3.size + b3.size
    txt = (
        "/* Seyir politikasının ağırlıkları (autopilot/nn_export.py üretti, elle düzenlenmez).\n"
        f" * Kaynak modelin SHA-256'sının başı: {digest}\n"
        f" * {n_in} -> {n_h} tanh -> {n_h} tanh -> {n_out}, {n_par} parametre ({4 * n_par} B, flash'ta).\n"
        " * Satır düzeni: W[i][j] = W[i * girdi + j] (çıkış i, girdi j). */\n"
        "#ifndef NN_WEIGHTS_H\n#define NN_WEIGHTS_H\n\n"
        f"#define NN_IN {n_in}\n#define NN_H {n_h}\n#define NN_OUT {n_out}\n\n"
        + c_array("NN_W1", w1) + c_array("NN_B1", b1) + c_array("NN_W2", w2) + c_array("NN_B2", b2)
        + c_array("NN_W3", w3) + c_array("NN_B3", b3) + "\n#endif\n"
    )
    with open(HEADER, "w", encoding="utf-8", newline="\n") as f:
        f.write(txt)

    # Referans: eğitimde görülen aralıkta rastgele girdiler, torch'un ortalama eylemi.
    rng = np.random.default_rng(0)
    obs = rng.uniform(-3, 3, (200, n_in)).astype(np.float32)
    with torch.no_grad():
        act = p.action_net(p.mlp_extractor.forward_actor(torch.from_numpy(obs))).numpy().astype(np.float32)
    os.makedirs(os.path.dirname(REF), exist_ok=True)
    np.savez_compressed(REF, obs=obs, act=act, model_sha=np.array(digest))
    print(f"{n_par} parametre -> {os.path.relpath(HEADER)}; referans {len(obs)} girdi -> {os.path.relpath(REF)}")


if __name__ == "__main__":
    main()

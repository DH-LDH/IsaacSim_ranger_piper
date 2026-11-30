"""끝단이 팔 평면(x = 팔 앞뒤, z = 위아래)에서 사각형을 도는 기준 궤적을 만든다 — 실기 `--stage traj --traj <파일>`용.

쓰임: 국방로봇학회 발표 전에 AMR이 오지 않을 때의 실기(piper_ws FW191_PLAN 9절 2026-11-30). 모서리마다 멈추므로
"움직였다 멈출 때의 끝단 진동"이 한 시행에 모서리 수만큼 나온다. 위치 모드, 입력 성형 없음 / ZVD 두 파일을 짝으로 쓴다.

궤적: 자세 A(사각형의 가운데)에서 2 s 정지 → 모서리 P1으로 부드럽게(5차 다항식) → P1에서 정지 → 변을 따라 P2, P3, P4, P1 …
(변마다 사다리꼴 속도, 모서리마다 --dwell s 정지) → 가운데로 부드럽게 돌아와 정지. 관절 1–3만으로 위치를 맞춘다(gen_line.py와 같음).
P1 = (−h, −h), P2 = (+h, −h), P3 = (+h, +h), P4 = (−h, +h), h = 한 변의 절반. 도는 순서는 +x → +z → −x → −z.

입력 성형(--shape zvd): 관절 기준의 "첫 줄 대비 변위"에 임펄스열을 곱한다(piper_ws tools/vib_probe.py 의 shaper()와 같은 식).
명령이 감쇠 주기 하나(7.0 Hz·ζ 0.10이면 144 ms)만큼 늦게 끝난다.

--tacc: 변의 가속·감속 시간[s]. 0이면 속도를 한 표본에 올리고 내린다(급출발·급정지 — 기존 ramp stage의 등속 후 정지와 같은 모양).
  급정지 파일은 tools/traj_ref.py 의 가속도 상한(60 °/s²)에 걸려 지금 도구로는 읽히지 않는다.

출력 열: t, qref1..qref6 [deg], x_mm, z_mm(성형 전 기준의 끝단 자리), seg(구간 이름). 곁에 <이름>.json(구간 시각, 모서리 정지 시각).

사용: python3 gen_square.py --side 0.04 --speed 0.016 --tacc 0.07                 → ref/square_xz40.csv.gz
      python3 gen_square.py --side 0.04 --speed 0.016 --tacc 0.07 --shape zvd     → ref/square_xz40_zvd.csv.gz
      python3 gen_square.py --side 0.04 --speed 0.04 --tacc 0 --tag sharp         → ref/square_xz40_sharp.csv.gz
"""
import argparse, gzip, json, math, os
import numpy as np
from gen_line import load_chain, fk, ik3, POSE_A, HERE


def shaper(kind, f, zeta):  # piper_ws tools/vib_probe.py 와 같은 식
    if kind == "none":
        return [(1.0, 0.0)]
    r = math.sqrt(1 - zeta * zeta); K = math.exp(-zeta * math.pi / r); half = 0.5 / (f * r)
    amp = [1.0, K] if kind == "zv" else [1.0, 2 * K, K * K]
    return [(x / sum(amp), i * half) for i, x in enumerate(amp)]


def trap(L, v, tacc, dt):  # 길이 L을 사다리꼴 속도로 — 표본마다의 이동 거리 s(0..L)
    if tacc <= 0:  # 급출발·급정지
        n = int(round(L / v / dt)); return np.linspace(0.0, L, n + 1)
    T = L / v + tacc; n = int(round(T / dt)); t = np.arange(n + 1) * dt; s = np.zeros(n + 1); a = v / tacc; tc = T - tacc
    for i, ti in enumerate(t):
        s[i] = 0.5 * a * ti * ti if ti < tacc else (0.5 * a * tacc * tacc + v * (ti - tacc) if ti < tc else L - 0.5 * a * max(T - ti, 0.0) ** 2)
    return s


def residual(t, q, f=7.0, zeta=0.10, t_end=None):  # 관절 가속도가 f Hz 진동자를 흔든 뒤 남는 속도 진폭[deg/s] — 파일끼리의 가진 크기 비교용(모형 값 아님)
    dt = t[1] - t[0]; acc = np.gradient(np.gradient(q, dt), dt); w = 2 * math.pi * f; x = 0.0; v = 0.0; out = []
    for a in acc:
        v += (-a - 2 * zeta * w * v - w * w * x) * dt; x += v * dt; out.append((x, v))
    out = np.array(out); amp = np.hypot(out[:, 0] * w, out[:, 1])
    return amp


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", type=float, default=0.04, help="한 변[m]"); ap.add_argument("--speed", type=float, default=0.016, help="변을 도는 끝단 속도[m/s]")
    ap.add_argument("--tacc", type=float, default=0.07, help="변의 가속·감속 시간[s], 0이면 급출발·급정지"); ap.add_argument("--dwell", type=float, default=2.0, help="모서리 정지[s]")
    ap.add_argument("--laps", type=int, default=3); ap.add_argument("--rest", type=float, default=2.0, help="처음·끝 정지[s]"); ap.add_argument("--lead", type=float, default=2.0, help="가운데 ↔ P1 이동 시간[s]")
    ap.add_argument("--rate", type=float, default=100.0); ap.add_argument("--shape", choices=["none", "zv", "zvd"], default="none")
    ap.add_argument("--shape-f", type=float, default=7.0); ap.add_argument("--shape-zeta", type=float, default=0.10)
    ap.add_argument("--tag", default=""); ap.add_argument("--out", default="")
    a = ap.parse_args()
    dt = 1.0 / a.rate; h = a.side / 2; ch = load_chain(); p0 = fk(ch, POSE_A)
    C = [np.array([-h, -h]), np.array([h, -h]), np.array([h, h]), np.array([-h, h])]
    sm = lambda u: 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
    xz = []; seg = []; stops = []                                                        # 끝단 자리(x, z), 구간 이름, 모서리 정지(명령이 멈춘 시각)

    def add(points, name):
        for p in points: xz.append(p); seg.append(name)

    n_rest = int(round(a.rest / dt)); n_lead = int(round(a.lead / dt)); n_dw = int(round(a.dwell / dt))
    add([np.zeros(2)] * n_rest, "rest0")
    add([C[0] * sm(i / n_lead) for i in range(1, n_lead + 1)], "lead")
    add([C[0]] * n_dw, "hold_P1_start")
    k = 0
    for lap in range(a.laps):
        for e in range(4):
            A, B = C[e], C[(e + 1) % 4]; L = np.linalg.norm(B - A); s = trap(L, a.speed, a.tacc, dt); k += 1; d = "+x +z -x -z".split()[e]
            add([A + (B - A) * (si / L) for si in s[1:]], f"edge{k}_{d}")
            stops.append(dict(edge=k, dir=d, corner=f"P{(e + 1) % 4 + 1}", lap=lap + 1, t_cmd_stop=round(len(xz) * dt - dt, 4)))
            add([B] * n_dw, f"hold{k}_P{(e + 1) % 4 + 1}")
    add([C[0] * (1 - sm(i / n_lead)) for i in range(1, n_lead + 1)], "return")
    add([np.zeros(2)] * n_rest, "rest1")
    xz = np.array(xz); t = np.arange(len(xz)) * dt
    Q = np.zeros((len(t), 6)); q = POSE_A.copy()
    for i, (x, z) in enumerate(xz):
        q = ik3(ch, q, p0 + np.array([x, 0.0, z])); Q[i] = q
    Qd = np.degrees(Q); imp = shaper(a.shape, a.shape_f, a.shape_zeta); shift = imp[-1][1]
    if a.shape != "none":                                                                # 첫 줄 대비 변위에 임펄스열을 곱함(임펄스 시각은 표본 사이 — 직선 보간)
        n_ext = int(math.ceil(shift / dt)); t2 = np.arange(len(t) + n_ext) * dt; D = Qd - Qd[0]; S = np.zeros((len(t2), 6))
        for amp, ti in imp:
            for j in range(6): S[:, j] += amp * np.interp(t2 - ti, t, D[:, j], left=0.0, right=D[-1, j])
        Qs = Qd[0] + S; xz = np.vstack([xz, np.repeat(xz[-1:], n_ext, 0)]); seg = seg + [seg[-1]] * n_ext; t = t2
    else:
        Qs = Qd
    name = f"square_xz{int(round(a.side * 1000))}" + (f"_{a.tag}" if a.tag else "") + (f"_{a.shape}" if a.shape != "none" else "")
    out = a.out or f"{HERE}/ref/{name}.csv.gz"; os.makedirs(os.path.dirname(out), exist_ok=True)
    with gzip.open(out, "wt") as f:
        f.write("t," + ",".join(f"qref{j}" for j in range(1, 7)) + ",x_mm,z_mm,seg\n")
        for ti, qi, p, sg in zip(t, Qs, xz, seg):
            f.write(f"{ti:.4f}," + ",".join(f"{v:.5f}" for v in qi) + f",{p[0] * 1000:.3f},{p[1] * 1000:.3f},{sg}\n")
    v = np.gradient(Qs, dt, axis=0); acc = np.gradient(v, dt, axis=0); dq = Qs - Qs[0]
    P = np.array([fk(ch, np.radians(qi)) for qi in Qd[::5]]) - p0                           # 성형 전 기준의 끝단(역기구학 확인)
    i_stop = [min(int(round((st["t_cmd_stop"] + shift + 0.05) / dt)), len(t) - 1) for st in stops]                      # 명령이 멈춘 직후(+50 ms)의 남은 진폭
    res = {f"J{j + 1}": round(float(np.median(residual(t, Qs[:, j], a.shape_f, a.shape_zeta)[i_stop])), 3) for j in (1, 2)}
    info = dict(name=name, side_mm=a.side * 1000, speed_mm_s=a.speed * 1000, tacc_s=a.tacc, dwell_s=a.dwell, laps=a.laps, rate_hz=a.rate, T_s=round(float(t[-1] + dt), 2),
                shape=a.shape, shape_f=a.shape_f, shape_zeta=a.shape_zeta, shape_cmd_delay_s=round(shift, 4), pose_first_deg=[round(float(x), 3) for x in Qs[0]],
                amp_deg=[round(float(x), 3) for x in np.abs(dq).max(0)[:3]], vmax_dps=[round(float(x), 2) for x in np.abs(v).max(0)[:3]], amax_dps2=[round(float(x), 1) for x in np.abs(acc).max(0)[:3]],
                ee_range_mm=dict(x=[round(float(P[:, 0].min() * 1e3), 2), round(float(P[:, 0].max() * 1e3), 2)], y=[round(float(P[:, 1].min() * 1e3), 3), round(float(P[:, 1].max() * 1e3), 3)], z=[round(float(P[:, 2].min() * 1e3), 2), round(float(P[:, 2].max() * 1e3), 2)]),
                excite_dps=res, stops=stops, note="t_cmd_stop은 성형 전 명령이 모서리에서 멈춘 시각. 성형한 파일은 shape_cmd_delay_s만큼 늦게 멈춘다. excite_dps는 관절 가속도가 shape_f Hz·shape_zeta 진동자에 남기는 속도 진폭을 모서리마다 명령이 멈춘 50 ms 뒤에 읽은 값의 중앙(파일끼리 가진 크기를 견주는 값, 실측 예측이 아님).")
    json.dump(info, open(out.replace(".csv.gz", ".json"), "w"), ensure_ascii=False, indent=1)
    print(f"{name}: {len(t)}줄, {t[-1] + dt:.1f} s | 변위 J1–3 {info['amp_deg']}° | 최고 속도 {info['vmax_dps']} °/s | 최고 가속도 {info['amax_dps2']} °/s² | 끝단 x {info['ee_range_mm']['x']} z {info['ee_range_mm']['z']} mm | 가진 {res}")
    print("→", out)

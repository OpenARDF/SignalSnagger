"""Optimize the loaded sense response of each assembly across the 80m band."""

import argparse
import cmath
import csv
from dataclasses import asdict, dataclass, replace
from itertools import product
import json
from math import degrees, isclose, isfinite, log10, sqrt, tau
from pathlib import Path
import subprocess
import sys

from receiver_spice import circuit_lines, prepare, run_deck
from sense_spice import amplifier, static_switches

CENTER = 3.6e6
TANK = "Net-_J104-Pin_6_ Net-_J102-Pin_1_"
# Use the receiver's bias servo and actual input load. Stop at T101,
# before the clocked detector, with an assumed differential termination.
LOAD = """C104 L102 C120 C105 XQ103 L103 R107 C110 R103 R105 XQ102 C107
R104 R106 C106 XT101 R110 R111 R120 R121 R122 XU101 XU106 L101 C119 C126""".split()


@dataclass(frozen=True)
class Antenna:
    # Trial rod and windings. Replace with measured, assembled values.
    tank_uh: float = 20
    unloaded_q: float = 80
    stray_pf: float = 5
    sense_uh: float = 1
    pickup_uh: float = 0.5
    sense_ohm: float = 1
    pickup_ohm: float = 0.5
    sense_k: float = 0.20
    pickup_k: float = 0.30
    extra_k: float = 0
    antenna_pf: float = 15
    electric_height_m: float = 0.10
    magnetic_height_m: float = 0.010

    def __post_init__(self):
        for key, number in vars(self).items():
            if not isfinite(number) or (key != "extra_k" and number <= 0):
                raise ValueError(f"Invalid antenna parameter {key}={number}")
        # After removing common tank flux the two sense leakage terms
        # are independent. Keep the residual inductance matrix positive.
        if (max(self.sense_k, self.pickup_k) >= 1 or
                2 * self.extra_k**2 >= (1 - self.sense_k**2) * (1 - self.pickup_k**2)):
            raise ValueError("Nonphysical winding coupling")


def depth(magnetic, electric):
    # Signed front/back ratio. Keep a reversed indication negative and
    # bound ideal cancellation to avoid infinities in JSON and CSV.
    scale = max(abs(magnetic), abs(electric))
    if not scale:
        raise ValueError("No pickup signal")
    floor = scale * 1e-12
    return 20 * log10(max(abs(magnetic + electric), floor) /
                      max(abs(magnetic - electric), floor))


def best_direction(samples):
    return max((min(depth(h, sign * e) for h, e in samples), sign) for sign in (1, -1))


def windings(a, rail):
    # The isolated flux reference develops j*f/f0 per unit field. Each
    # series EMF follows its linked turns. Reversing the back winding
    # reverses both its dot and its incident EMF, never its DC return.
    loss = tau * CENTER * a.tank_uh * 1e-6 / a.unloaded_q
    hs = a.magnetic_height_m * a.sense_k * sqrt(a.sense_uh / a.tank_uh)
    hp = a.magnetic_height_m * a.pickup_k * sqrt(a.pickup_uh / a.tank_uh)
    cross = a.sense_k * a.pickup_k + a.extra_k
    return [
        "Iwave 0 flux DC 0 AC 1", f"Lscale flux 0 {1 / (tau * CENTER)}",
        f"Cstray {TANK} {a.stray_pf}p", "Rref Net-_J102-Pin_1_ 0 1T",
        f"Ltank Net-_J104-Pin_6_ tank_r {a.tank_uh}u", f"Rtank tank_r tank_h {loss}",
        f"Etank tank_h Net-_J102-Pin_1_ flux 0 {a.magnetic_height_m}",
        f"Lpick Net-_J105-Pin_1_ pick_r {a.pickup_uh}u", f"Rpick pick_r pick_h {a.pickup_ohm}",
        f"Epick pick_h 0 flux 0 {hp}",
        f"Lfront Net-_JP104-A_ front_r {a.sense_uh}u", f"Rfront front_r front_h {a.sense_ohm}",
        f"Efront front_h {rail} flux 0 {hs}",
        f"Lback back_r Net-_JP106-A_ {a.sense_uh}u", f"Rback back_r back_h {a.sense_ohm}",
        f"Eback {rail} back_h flux 0 {hs}",
        f"Ktp Ltank Lpick {a.pickup_k}", f"Ktf Ltank Lfront {a.sense_k}",
        f"Ktb Ltank Lback {a.sense_k}", f"Kfb Lfront Lback {a.sense_k**2}",
        f"Kfp Lfront Lpick {cross}", f"Kbp Lback Lpick {cross}",
    ]


@dataclass(frozen=True)
class Setting:
    device: str
    trim: float = 20
    c101_pf: int = 100
    r118: float = 49.9
    r114: int = 1000
    c109_pf: int = 1000


@dataclass
class Sweep:
    samples: list
    ma: float
    margin: float

    @property
    def active(self):
        return self.ma > 0.05 and self.margin > 0.25


def simulate(env, setting, antenna, tuning, name="trial", switch="front", points=21,
             supply=7.4, vp=3.5, idss=36, bf=255.9, check=False):
    ngspice, output, netlist = env
    parts, rail = amplifier(netlist, setting.device, setting.trim / 100, supply,
                            antenna.antenna_pf, idss, vp, bf, switch, drive=0)
    overrides = {"C101": f"{setting.c101_pf}p", "R118": setting.r118,
                 "R114": setting.r114, "C109": f"{setting.c109_pf}p"}
    for i, line in enumerate(parts):
        ref = line.split()[0]
        if ref in overrides:
            parts[i] = f"{line.rsplit(' ', 1)[0]} {overrides[ref]}"
    circuit = [
        *static_switches(parts), *windings(antenna, rail), *circuit_lines(netlist, LOAD),
        f"C103 {TANK} {tuning}p", "Vfive +5V 0 5", "Vref Vref 0 2.5",
        "Rdet Net-_T101-PA_ Net-_T101-PB_ 50", "Eread rx 0 Net-_J105-Pin_1_ 0 1",
    ]
    # Keep both paths connected for each basis excitation. A simultaneous
    # drive on the final sweeps checks the complex sum independently.
    ac = f"ac lin {points} 3.5meg 3.7meg"
    coil = "Lback" if switch == "back" else "Lfront"
    analysis = [
        ".control", "set noaskquit", "op", f"let bias = abs(i({coil}))",
        ac, "alter @iwave[acmag] = 0", f"alter @vfield[acmag] = {antenna.electric_height_m}",
        ac, "let h = ac1.rx", "let e = rx",
    ]
    if check:
        analysis += ["alter @iwave[acmag] = 1", ac, "let h = ac1.rx", "let e = ac2.rx"]
    analysis += ["let dc = op1.bias + 0 * real(frequency)",
                 "let headroom = op1.diff + 0 * real(frequency)"]
    # Trial names are reused to bound disk space. Never accept stale data.
    (output / f"{name}.dat").unlink(missing_ok=True)
    data = run_deck(output, ngspice, name, circuit, analysis,
                    "dc headroom real(h) imag(h) real(e) imag(e)" +
                    (" real(rx) imag(rx)" if check else ""))
    if len(data) != points:
        raise ValueError(f"Incomplete sweep in {name}")
    samples = []
    for i, (hz, bias, margin, hr, hi, er, ei, *both) in enumerate(data):
        if not isclose(hz, 3.5e6 + i * 2e5 / (points - 1)):
            raise ValueError(f"Wrong frequency in {name}")
        h, e = complex(hr, hi), complex(er, ei)
        if check and abs(complex(*both) - h - e) > 1e-6 * max(abs(h), abs(e)):
            raise ValueError(f"Superposition failed at {hz} in {name}")
        samples.append((h, e))
    return Sweep(samples, bias * 1000, margin - (vp if setting.device == "Q104" else 0))


def rank(trims, trial):
    candidates = []
    for trim in trims:
        sweep = trial(trim)
        if sweep.active:
            score, sign = best_direction(sweep.samples)
            candidates.append((score, trim, sign))
    return max(candidates, default=None)


def tune(env, antenna):
    # Center the loaded tank with sense disabled. Never re-peak between
    # frequencies or let a cancellation point choose the receiver tuning.
    def response(pf):
        sweep = simulate(env, Setting("Q101"), antenna, pf, switch="off", points=3)
        return abs(sweep.samples[1][0])

    coarse = max([8.5, *range(9, 101)], key=response)
    return max((i / 10 for i in range(85, 1001) if abs(i / 10 - coarse) <= 1), key=response)


def variants(device):
    # Include the 0.4.8 population and both sides of its component values.
    caps = (22, 33, 47, 100, 220) if device == "Q101" else (47, 100, 220, 1000)
    for cap in caps:
        if device == "Q101":
            for r in (22, 33, 39, 49.9, 56, 68, 82, 100):
                yield Setting(device, c101_pf=cap, r118=r)
        else:
            for r, c in product((680, 820, 1000, 1200, 1500, 1800, 2200),
                                (470, 1000, 4700, 22000, 100000, 220000)):
                yield Setting(device, c101_pf=cap, r114=r, c109_pf=c)


def supply_score(sweeps, sign):
    if not all(sweep.active for sweep in sweeps):
        return None
    return min(depth(h, sign * e) for sweep in sweeps for h, e in sweep.samples)


def optimize(env, antenna, tuning, device):
    results = []
    for setting in variants(device):
        def trial(trim):
            return simulate(env, replace(setting, trim=trim), antenna, tuning)

        # Use the same 21 frequencies and one physical wiper setting
        # throughout. Refine around each part combination's best sample.
        best = rank(range(0, 101, 5), trial)
        if not best:
            continue
        for step in (1, 0.1):
            near = (round(best[1] + n * step, 1) for n in range(-4, 5) if n)
            refined = rank((w for w in near if 0 <= w <= 100), trial)
            if refined:
                best = max(best, refined)
        # Rank every finalist on the dense grid. Hold the nominal trim
        # and polarity for the two battery endpoints as well.
        finalist = replace(setting, trim=best[1])
        runs = [simulate(env, finalist, antenna, tuning, points=201, supply=v)
                for v in (7.4, 6, 8.4)]
        score, sign = best_direction(runs[0].samples)
        results.append((score, finalist, sign, supply_score(runs, sign)))
    if not results:
        raise ValueError(f"No usable {device} bias point")
    return sorted(results, key=lambda result: result[0], reverse=True)


def band_rows(sweep, sign):
    for i, (h, raw) in enumerate(sweep.samples):
        e = sign * raw
        yield dict(hz=round(3.5e6 + 2e5 * i / (len(sweep.samples) - 1)),
                   magnetic_v=abs(h), electric_v=abs(e), phase_deg=degrees(cmath.phase(e / h)),
                   forward_v=abs(h + e), rear_v=abs(h - e), fb_db=depth(h, e))


def verify(env, setting, antenna, tuning, sign, label):
    # Holding the wiring fixed, selecting the other switch must exchange
    # the strong and weak directions. Check the driven sum for each.
    rows, runs = [], []
    for switch in ("front", "back"):
        name = f"{setting.device}-{label}-{switch}"
        run = simulate(env, setting, antenna, tuning, name, switch, points=201, check=True)
        if not run.active or any(abs(e) < 1e-12 or abs(h) < 1e-12 for h, e in run.samples):
            raise ValueError(f"Invalid bias or missing excitation in {name}")
        runs.append(run)
        rows.append(list(band_rows(run, sign if switch == "front" else -sign)))
    for front, back in zip(*rows):
        for key in ("forward_v", "rear_v"):
            if not isclose(front[key], back[key], rel_tol=1e-5, abs_tol=1e-12):
                raise ValueError(f"Check winding reversal at {front['hz']} Hz")
    return rows[0], runs[0]


def sensitivity(env, setting, a, tuning, sign, label):
    # Keep the nominal adjustment except when testing the wiper itself.
    cases = {
        "supply-low": (a, {"supply": 6}), "supply-high": (a, {"supply": 8.4}),
        "whip-5p": (replace(a, antenna_pf=5), {}), "whip-30p": (replace(a, antenna_pf=30), {}),
        "body": (replace(a, stray_pf=a.stray_pf + 2), {}),
        "low-Q": (replace(a, unloaded_q=a.unloaded_q / 2), {}),
    }
    for name, change in (("sense-k-low", dict(sense_k=a.sense_k * 0.9)),
                         ("sense-k-high", dict(sense_k=a.sense_k * 1.1)),
                         ("direct-coupling", dict(extra_k=a.extra_k + 0.02))):
        try:
            cases[name] = (replace(a, **change), {})
        except ValueError as error:
            print(f"Skipping {name} for this antenna. {error}", file=sys.stderr)
    if setting.device == "Q101":
        cases.update({"low-bf": (a, {"bf": 120}), "high-bf": (a, {"bf": 350})})
    else:
        cases.update({"low-vp": (a, {"vp": 2, "idss": 24}),
                      "high-vp": (a, {"vp": 6, "idss": 60})})
    trials = [(case, setting, antenna, params) for case, (antenna, params) in cases.items()]
    for delta in (-0.5, 0.5):
        if 0 <= setting.trim + delta <= 100:
            trials.append((f"wiper{delta:+}", replace(setting, trim=setting.trim + delta), a, {}))
    for case, candidate, antenna, params in trials:
        response = simulate(env, candidate, antenna, tuning, points=201, **params)
        yield dict(device=setting.device, setup=label, case=case, active=response.active,
                   margin_v=response.margin, winding_ma=response.ma,
                   worst_db=min(r["fb_db"] for r in band_rows(response, sign)))


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def study(antenna):
    version, ngspice, output, netlist = prepare("sense-null-")
    print(f"Loaded antenna study in {output}", flush=True)
    env = ngspice, output, netlist
    # Detect stale component substitutions or disconnected terminal names
    # before claiming that the baseline matches the board.
    expected = {"C101": "100p", "R118": "49.9", "R114": "1k", "C109": "1n",
                "C103": "8.5-100pF", "C104": "51p"}
    parts = circuit_lines(netlist, expected)
    terminals = ("C101 Net-_J108-Pin_1_ Net-_Q101-B_", f"C103 {TANK}",
                 "C104 Net-_J102-Pin_1_ Net-_J104-Pin_6_", "L102 Net-_J105-Pin_1_ 0",
                 "C120 Net-_J105-Pin_1_ 0", "XU104 +VSW Net-_JP105-B_ 0 0 Net-_JP104-A_",
                 "XU105 +VSW Net-_JP105-B_ 0 0 Net-_JP106-A_")
    lines = circuit_lines(netlist, [prefix.split()[0] for prefix in terminals])
    if (any(line.split()[-1] != expected[line.split()[0]] for line in parts)
            or any(not any(line.startswith(prefix + " ") for line in lines) for prefix in terminals)):
        raise ValueError("Reconcile the component search with the exported schematic")
    tuning = tune(env, antenna)
    print(f"Fixed C103 at {tuning} pF", flush=True)
    summary = dict(kicad=version, antenna=asdict(antenna), c103_pf=tuning, results=[])
    bands, stress, ranking = [], [], []
    for device in ("Q101", "Q104"):
        stock = Setting(device)
        off = simulate(env, stock, antenna, tuning, device + "-off", "off", 201, check=True)
        if any(abs(e) > 1e-6 * abs(h) for h, e in off.samples):
            raise ValueError("Electric field leakage with both switches off")
        results = optimize(env, antenna, tuning, device)
        for score, setting, sign, battery in results:
            ranking.append(dict(**asdict(setting), polarity=sign, worst_db=score,
                                supply_min_db=battery))
        adjusted = next((r for r in results if replace(r[1], trim=20) == stock), None)
        if adjusted is None:
            raise ValueError(f"Stock {device} has no active setting")
        initial = simulate(env, stock, antenna, tuning)
        _, initial_sign = best_direction(initial.samples)
        choices = [("original", (None, stock, initial_sign, None)),
                   ("trim", adjusted), ("optimized", results[0])]
        screened = [r for r in results if r[3] is not None]
        if screened:
            choices.append(("battery", max(screened, key=lambda r: r[3])))
        for label, (_, setting, sign, battery) in choices:
            rows, run = verify(env, setting, antenna, tuning, sign, label)
            worst = min(rows, key=lambda row: row["fb_db"])
            for row, (h, _) in zip(rows, off.samples):
                bands.append(dict(device=device, setup=label, **row, sense_off_v=abs(h)))
            report = dict(setup=label, **asdict(setting), polarity=sign, winding_ma=run.ma,
                          margin_v=run.margin, worst_db=worst["fb_db"], worst_hz=worst["hz"],
                          center_db=rows[100]["fb_db"], supply_min_db=battery)
            summary["results"].append(report)
            print(f"{device} {label}, RV101 {setting.trim}% at {run.ma:.3f} mA, "
                  f"worst {worst['fb_db']:.2f} dB at {worst['hz'] / 1e6:.3f} MHz", flush=True)
            if label in ("optimized", "battery"):
                stress.extend(sensitivity(env, setting, antenna, tuning, sign, label))
    write_csv(output / "band.csv", bands)
    write_csv(output / "sensitivity.csv", stress)
    write_csv(output / "candidates.csv", ranking)
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--antenna", type=Path, help="JSON overrides for the nominal antenna")
    args = parser.parse_args()
    try:
        study(Antenna(**json.loads(args.antenna.read_text())) if args.antenna else Antenna())
    except (OSError, RuntimeError, TypeError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))

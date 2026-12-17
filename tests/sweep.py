#!/usr/bin/env python3
"""Voltage sweep during one pulldown.

Warm-up: coolers off until the tower (T0) reaches WARM_C.
Sweep:   Static engine + voltage control, coolers on; the voltage changes
         every SLICE_S through VOLTS (shuffled order) until the tower reaches
         STOP_C, cooling stalls, or MAX_SWEEP_S passes.
Every POLL_S one CSV row. The original settings are put back at the end,
whatever happens (Ctrl-C / kill included).
"""
import csv, json, math, signal, sys, time, urllib.request

CTRL = "http://192.168.8.50"
METER = "http://192.168.8.54/api/power"
WARM_C = 15.0
STOP_C = -3.0
VOLTS = [6, 12, 8, 11, 7, 10, 9]
SLICE_S = 300
POLL_S = 10
MAX_WARM_S = 12 * 3600
MAX_SWEEP_S = 10 * 3600
STALL_C = 0.10          # less net cooling than this over a whole cycle = stalled
VREG_V_MAX, HEADROOM = 12.0, 1.0

out = sys.argv[1] if len(sys.argv) > 1 else "sweep.csv"

def get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return json.loads(r.read())

def getr(url, tries=3):
    for i in range(tries):
        try:
            return get(url)
        except Exception as e:
            err = e
            time.sleep(1)
    print(f"{time.strftime('%H:%M:%S')} read failed {url}: {err}", flush=True)
    return None

def post(body):
    data = json.dumps(body).encode()
    for i in range(5):
        try:
            req = urllib.request.Request(CTRL + "/api/config", data=data,
                                         headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=5) as r:
                r.read()
            print(f"{time.strftime('%H:%M:%S')} set {body}", flush=True)
            return True
        except Exception as e:
            print(f"{time.strftime('%H:%M:%S')} post failed ({e}), retrying", flush=True)
            time.sleep(2 + 2 * i)
    return False

orig = get(CTRL + "/api/config")
json.dump(orig, open(out.replace(".csv", "-original-config.json"), "w"), indent=1)
restore = {k: orig[k] for k in ("curEngine", "vregVctl", "vregAuto", "setPointT", "disableChan")}
restored = False

def do_restore(*_):
    global restored
    if not restored:
        restored = True
        post(restore)
        print(f"{time.strftime('%H:%M:%S')} original settings restored", flush=True)
    if _:
        sys.exit(1)

signal.signal(signal.SIGTERM, do_restore)
signal.signal(signal.SIGHUP, do_restore)

f = open(out, "a", newline="")
w = csv.writer(f)
if f.tell() == 0:
    w.writerow(["time", "elapsed_s", "phase", "cycle", "slice", "v_target", "slice_s",
                "T0", "T1", "T2", "T3", "T4", "T5", "T6", "T7",
                "vset", "vout", "iout", "reg_w", "vin", "cc",
                "meter_v", "meter_a", "meter_w", "meter_wh", "sw_duty", "engine_duty"])
t0 = time.time()
state = {"vin": 14.0}

def sample(phase, cycle="", slc="", vt="", slice_start=None):
    vals = getr(CTRL + "/values") or [None] * 8
    vr = getr(CTRL + "/api/vreg") or {}
    m = getr(METER) or {}
    cfg = getr(CTRL + "/api/config") or {}
    if vr.get("vin"):
        state["vin"] = vr["vin"]
    now = time.time()
    w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), round(now - t0), phase, cycle, slc, vt,
                round(now - slice_start) if slice_start else "", *vals,
                vr.get("vset"), vr.get("vout"), vr.get("iout"), vr.get("power"), vr.get("vin"), vr.get("cc"),
                m.get("voltage"), m.get("current"), m.get("power"), m.get("wattHours"),
                (cfg.get("dutySetting") or [None])[0], cfg.get("curDutyPercent")])
    f.flush()
    return vals[0]

def duty_for(v):
    vref = max(min(VREG_V_MAX, state["vin"] - HEADROOM), 6.0)
    return round(min(100.0, (v / vref) ** 2 * 100.0), 2)

try:
    # ---- warm-up
    print(f"{time.strftime('%H:%M:%S')} warm-up: coolers off until T0 >= {WARM_C}", flush=True)
    post({"disableChan": [True] * 5})
    start = time.time(); hits = 0
    while True:
        t = sample("warm")
        hits = hits + 1 if (t is not None and t >= WARM_C) else 0
        if hits >= 2:
            break
        if time.time() - start > MAX_WARM_S:
            raise SystemExit("warm-up took too long")
        time.sleep(POLL_S)

    # ---- sweep
    print(f"{time.strftime('%H:%M:%S')} sweep start", flush=True)
    post({"curEngine": 4, "vregVctl": True, "staticDuty": duty_for(VOLTS[0]), "disableChan": [False] * 5})
    sweep_start = time.time(); cycle = 0; done = None
    cycle_start_t = None
    while not done:
        cycle += 1
        for i, v in enumerate(VOLTS):
            post({"curEngine": 4, "staticDuty": duty_for(v)})
            s0 = time.time(); fixed = False
            while time.time() - s0 < SLICE_S:
                t = sample("sweep", cycle, i, v, s0)
                if i == 0 and cycle_start_t is None and t is not None:
                    cycle_start_t = t
                # vin sags with load: correct the duty once the reading has settled
                if not fixed and time.time() - s0 > 40:
                    post({"curEngine": 4, "staticDuty": duty_for(v)}); fixed = True
                if t is not None and t <= STOP_C:
                    done = f"tower reached {t} C"; break
                if time.time() - sweep_start > MAX_SWEEP_S:
                    done = "time limit"; break
                time.sleep(POLL_S)
            if done:
                break
        if not done:
            t = sample("sweep", cycle, "end", "")
            if cycle_start_t is not None and t is not None and cycle_start_t - t < STALL_C:
                done = f"stalled: {cycle_start_t} -> {t} C over a cycle"
            cycle_start_t = t
    print(f"{time.strftime('%H:%M:%S')} sweep end: {done}", flush=True)
finally:
    do_restore()
    f.close()

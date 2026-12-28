"""Engine Twin physics core: Cummins NT/G855 natural gas engine, 12 V electric starter, crank-angle resolved.

Standard library only. The same equations are ported line for line to web/engine_model.js (demo mode in the page);
scripts/model_parity.py runs both and compares. Change a number here, change it there.

What is modeled (all in one rotating-inertia equation, J dw/dt = sum of torques):
  - 6 cylinders in firing order 1-5-3-6-2-4, slider-crank kinematics, single-zone pressure (compression, Wiebe burn, expansion,
    blowdown, exhaust, intake), blow-by leak. Gas torque = (p - p_crankcase) dV/dtheta, so compression bounce while cranking
    and 3 pulses per revolution while running come out of the physics, they are not drawn in.
  - 12 V starter: battery + cable resistance, solenoid pull-in, pinion engagement, series motor back-EMF, overrunning clutch.
  - Ignition (CD200 stand-in): needs supply voltage, a pickup speed, and a flammable mixture. Gas carburetor (Impco style) meters
    fuel from airflow, so the mixture is too lean to burn at very low cranking speed.
  - Hydromechanical governor: proportional with droop, wide open at standstill (flyweights collapsed), setpoint from the actuator.
  - Friction (cold oil raises it), centrifugal pump load on the driveline, oil pressure, coolant temperature.

Every parameter carries a tag in SRC: 'published' (Cummins documents), 'derived' (computed from published values),
'estimate' (engineering guess, replace with the engine's own data when we have it) or 'owner' (from the owner).
"""
import math

CFG = {
    # --- geometry and cycle ---
    "n_cyl": 6, "bore": 0.140, "stroke": 0.152, "rod": 0.3048, "cr": 10.0,
    "firing": [1, 5, 3, 6, 2, 4],
    "ivc_abdc": 40.0, "evo_bbdc": 50.0,                 # valve events, degrees
    # --- thermodynamics ---
    "gamma": 1.30, "r_gas": 287.0, "t_charge": 320.0, "lhv": 47.0e6, "afr_stoich": 17.2,
    "phi_run": 1.00, "eta_comb": 0.93, "wiebe_a": 5.0, "wiebe_m": 2.0, "burn_deg": 60.0, "delay_deg": 8.0,
    "k_leak": 0.5, "p_atm": 1.0e5, "p_exh": 1.08e5, "p_crankcase": 1.0e5, "cyc_noise": 0.03,
    # --- ignition and carburetor ---
    "adv_run": 24.0, "adv_crank": 6.0, "ign_min_v": 8.0, "ign_min_rpm": 40.0, "ecm_sync_revs": 1.0, "trip_oil_psi": 10.0, "trip_water_f": 210.0,
    "carb_full_rpm": 220.0, "gas_min_rpm": 60.0, "phi_lean_limit": 0.55, "eta_vol": 0.85, "fuel_lag_s": 0.8, "fuel_off_s": 0.15,
    # --- rotating system ---
    "j_engine": 5.0, "j_driveline": 2.5, "fmep0": 1.6e5, "fmep_k": 0.5e5, "fric_cold_per_f": 0.012,
    "pump_kw_rated": 85.0, "pump_rpm_rated": 1800.0, "gear_ratio": 1.0,
    # --- governor ---
    "idle_rpm": 700.0, "rated_rpm": 1800.0, "rpm_at_half": 1800.0, "droop": 0.05, "gov_tau": 0.20, "rpm_filter_tau": 0.05, "gov_td": 0.20,
    "map_min": 0.18, "map_exp": 0.7,
    # --- starter and battery (12 V) ---
    "v_oc": 12.6, "r_batt": 0.0022, "r_motor": 0.0025, "k_e": 0.55, "start_eff": 0.9, "start_l_tau": 0.008,
    "ring_teeth": 163, "pinion_teeth": 11, "sol_pull_s": 0.030, "sol_release_s": 0.060, "sol_dropout_v": 6.5,
    # --- alternator, oil, coolant ---
    "alt_cut_in_rpm": 650.0, "alt_volts": 13.9, "alt_max_a": 40.0, "ign_load_a": 4.0,
    "oil_base_psi": 3.0, "oil_psi_per_rpm": 0.0235, "oil_tau_up": 1.2, "oil_tau_down": 1.8,
    "well_f": 60.0,
}
SRC = {
    "n_cyl": "published", "bore": "published", "stroke": "published", "rod": "estimate", "cr": "published",
    "firing": "published", "ivc_abdc": "estimate", "evo_bbdc": "estimate", "gamma": "estimate", "lhv": "published",
    "afr_stoich": "published", "phi_run": "estimate", "eta_comb": "estimate", "burn_deg": "estimate",
    "k_leak": "estimate", "adv_run": "estimate", "adv_crank": "estimate", "ign_min_v": "estimate", "ign_min_rpm": "estimate", "ecm_sync_revs": "estimate",
    "carb_full_rpm": "estimate", "gas_min_rpm": "estimate", "eta_vol": "estimate", "fuel_lag_s": "estimate", "j_driveline": "estimate", "phi_lean_limit": "published", "j_engine": "estimate", "fmep0": "estimate",
    "pump_kw_rated": "estimate", "gear_ratio": "estimate", "idle_rpm": "owner", "rated_rpm": "owner", "rpm_at_half": "owner", "droop": "estimate",
    "v_oc": "owner", "r_batt": "estimate", "r_motor": "estimate", "k_e": "estimate", "ring_teeth": "estimate",
    "pinion_teeth": "estimate", "oil_psi_per_rpm": "published", "oil_base_psi": "published", "trip_oil_psi": "estimate", "trip_water_f": "estimate",
}

DEG = math.pi / 180.0
TWO_PI = 2.0 * math.pi
FAULTS = ("stall", "lowoil", "overheat", "nowater", "foulhx", "weakbattery", "nostart", "overspeed", "nofuel", "misfire")


class Lcg:
    """Seeded generator, identical in Python and JS (32 bit integer math), used for cycle-to-cycle variation."""
    def __init__(self, seed=12345): self.x = seed & 0xFFFFFFFF
    def uniform(self):
        self.x = (self.x * 1664525 + 1013904223) & 0xFFFFFFFF
        return self.x / 4294967296.0


class Cyl:
    __slots__ = ("p", "reg", "th", "m", "lit", "q", "xb", "armed", "v", "torque", "fire_flag")
    def __init__(self):
        self.p = 1.0e5; self.reg = 0; self.th = 0.0; self.m = 0.0; self.lit = False; self.q = 0.0; self.xb = 0.0
        self.armed = False; self.v = 0.0; self.torque = 0.0; self.fire_flag = False


class EngineModel:
    def __init__(self, cfg=None, cold=True, seed=12345):
        self.c = dict(CFG if cfg is None else cfg)
        c = self.c
        self.area = math.pi * c["bore"] ** 2 / 4.0
        self.vd_cyl = self.area * c["stroke"]
        self.vc = self.vd_cyl / (c["cr"] - 1.0)
        self.r_crank = c["stroke"] / 2.0
        self.lam = self.r_crank / c["rod"]
        self.off = [0.0] * c["n_cyl"]
        for k, cyl_no in enumerate(c["firing"]):                    # cylinder cyl_no fires k*120 deg after cylinder 1
            self.off[cyl_no - 1] = -k * (4.0 * math.pi / c["n_cyl"])
        self.cyl = [Cyl() for _ in range(c["n_cyl"])]
        self.rng = Lcg(seed)
        self.theta = 0.0                                              # crank angle, rad, 0 = cylinder 1 firing TDC
        self.omega = 0.0                                              # rad/s
        self.rpm = 0.0; self.rpm_f = 0.0
        self.pump = 0.0
        self.plate = 0.0                                              # throttle plate opening 0..1
        self.map_p = c["p_atm"]
        self.cool = 140.0 if not cold else 70.0
        self.oil = 0.0
        self.sol = 0.0                                                # solenoid plunger 0..1
        self.i_start = 0.0; self.v_batt = c["v_oc"]; self.t_start = 0.0
        self.meshed = False; self.contacts = False
        self.t_gas = 0.0; self.t_fric = 0.0; self.t_load = 0.0
        self.g_lead = False; self.g_gauge = False; self.kill = False; self.override = False; self.pstart = False
        self.ign_ok = False; self.fuel_ok = False; self.phi = 0.0; self.fuel_avail = 0.0
        self.deficit = 0.0; self.i_batt = 0.0; self.ign_on = False; self.sync_rev = 0.0; self.ecm_sync = False        # amp-seconds taken out of the battery; net battery current for the ammeter
        self.starter_abuse = 0.0                                       # seconds the starter was held with the engine above 500 rpm
        self.fire_count = [0] * c["n_cyl"]
        self.misfire_count = 0
        self.fired = []                                                # cylinders that fired during the last step() call, for the exhaust animation
        self.ratio = c["ring_teeth"] / float(c["pinion_teeth"])
        self.thr = 0.0; self.stroke_pct_per_s = 8.0                   # throttle actuator position, %

    # ---- kinematics ----
    def vol(self, th):
        st = math.sin(th); ct = math.cos(th)
        root = math.sqrt(1.0 - self.lam * self.lam * st * st)
        x = self.r_crank * (1.0 - ct) + self.c["rod"] * (1.0 - root)
        dx = self.r_crank * st + self.c["rod"] * self.lam * self.lam * st * ct / root
        return self.vc + self.area * x, self.area * dx

    def region(self, thc):
        c = self.c
        if thc < (-math.pi + c["ivc_abdc"] * DEG): return 0          # intake stroke (valve open)
        if thc < (math.pi - c["evo_bbdc"] * DEG): return 1           # closed: compression, burn, expansion
        return 2                                                     # exhaust (valve open)

    def wiebe(self, thc, th0):
        c = self.c
        u = (thc - th0) / (c["burn_deg"] * DEG)
        if u <= 0.0: return 0.0
        return 1.0 - math.exp(-c["wiebe_a"] * u ** (c["wiebe_m"] + 1.0))

    # ---- one physics step (dt seconds) ----
    def step(self, dt, inp):
        """inp: starter(bool), ign(bool), fuel(bool), thr_open(bool), thr_close(bool), faults(set)."""
        c = self.c; faults = inp.get("faults", set()); self.ign_on = self.ecm_sync        # ECM is always powered; it enables spark only once it has synced to the flywheel
        # panel controls (owner, Dec 27): kill knob and the Murphy gauge switches (low oil, high water temp) both ground the G lead of the CD200, which stops the spark.
        # The override toggle bypasses the Murphy switches only (needed to crank, oil pressure is low until it runs); the kill knob always wins. Start pushbutton energizes the starter solenoid.
        self.kill = bool(inp.get("kill")); self.override = bool(inp.get("override")); self.pstart = bool(inp.get("pstart"))
        self.g_gauge = (self.oil < c["trip_oil_psi"] or self.cool > c["trip_water_f"]) and not self.override
        self.g_lead = self.kill or self.g_gauge
        if inp.get("thr_open") and not inp.get("thr_close"): self.thr = min(100.0, self.thr + self.stroke_pct_per_s * dt)
        if inp.get("thr_close") and not inp.get("thr_open"): self.thr = max(0.0, self.thr - self.stroke_pct_per_s * dt)
        # battery state this step
        v_oc = c["v_oc"] - (1.2 if "weakbattery" in faults else 0.0)
        r_b = c["r_batt"] + (0.003 if "weakbattery" in faults else 0.0)
        self.fired = []
        t_left = dt
        while t_left > 1e-9:
            w = max(self.omega, 0.0)
            h = min(1.0e-3, t_left, (3.0 * DEG) / max(w, 1.0))
            self._substep(h, inp, faults, v_oc, r_b)
            t_left -= h
        self.rpm = self.omega * 60.0 / TWO_PI
        self._slow(dt, faults)

    def _substep(self, h, inp, faults, v_oc, r_b):
        c = self.c
        w = self.omega
        rpm_now = w * 60.0 / TWO_PI
        # ECM flywheel sync (owner): ignition is always powered, the ECM only enables spark after it has seen the flywheel turn (estimate: one crank turn above ign_min_rpm); it forgets when the engine stops
        if rpm_now >= c["ign_min_rpm"]: self.sync_rev += rpm_now * h / 60.0
        elif rpm_now < 10.0: self.sync_rev = 0.0
        self.ecm_sync = self.sync_rev >= c["ecm_sync_revs"]
        self.rpm_f += (rpm_now - self.rpm_f) * min(1.0, h / c["rpm_filter_tau"])
        # --- starter: solenoid, pinion, contacts, series motor with back-EMF, overrunning clutch ---
        energized = (bool(inp.get("starter")) or self.pstart) and self.v_batt > c["sol_dropout_v"]
        if energized: self.sol = min(1.0, self.sol + h / c["sol_pull_s"])
        else: self.sol = max(0.0, self.sol - h / c["sol_release_s"])
        self.meshed = self.sol >= 0.7
        self.contacts = energized and self.sol >= 0.85 and "nostart" not in faults
        r_tot = r_b + c["r_motor"]
        if self.contacts:
            i_t = max(0.0, (v_oc - c["k_e"] * w * (1.0 if self.meshed else 0.0)) / r_tot) if self.meshed else 0.0
        else:
            i_t = 0.0
        self.i_start += (i_t - self.i_start) * (1.0 - math.exp(-h / c["start_l_tau"]))
        self.v_batt = v_oc - self.i_start * r_b
        if self.i_start > 0.0 and self.v_batt < 0.0: self.v_batt = 0.0
        self.t_start = c["k_e"] * self.i_start * c["start_eff"] if self.meshed else 0.0
        self.deficit += self.i_start * h
        # --- charging: alternator holds the bus up once it is turning fast enough ---
        if rpm_now > c["alt_cut_in_rpm"] and self.i_start < 1.0: self.v_batt = max(self.v_batt, c["alt_volts"])
        # --- governor (hydromechanical, proportional with droop) ---
        setpoint = c["idle_rpm"] + 2.0 * (c["rpm_at_half"] - c["idle_rpm"]) * self.thr / 100.0   # owner Dec 27: 50 % throttle = about 1750 rpm, 100 % would overspeed (setpoint keeps rising linearly)
        accel = (rpm_now - self.rpm_f) / c["rpm_filter_tau"]            # rpm per second, smooth (derivative of the filtered speed)
        plate_t = (setpoint - self.rpm_f - c["gov_td"] * accel) / (c["droop"] * setpoint)   # flyweight governor with a dashpot (rate term)
        plate_t = 0.0 if plate_t < 0.0 else (1.0 if plate_t > 1.0 else plate_t)
        if "overspeed" in faults: plate_t = 1.0
        if self.thr < 0.5 and "overspeed" not in faults: plate_t = 0.0                    # throttle lever at 0 = plate shut, the governor cannot open it (owner, Dec 27)
        self.plate += (plate_t - self.plate) * min(1.0, h / c["gov_tau"])
        self.map_p = c["p_atm"] * (c["map_min"] + (1.0 - c["map_min"]) * self.plate ** c["map_exp"])
        # --- ignition and mixture ---
        self.ign_ok = self.ecm_sync and not self.g_lead and self.v_batt >= c["ign_min_v"] and rpm_now >= c["ign_min_rpm"] and "stall" not in faults
        self.fuel_ok = bool(inp.get("fuel")) and "nofuel" not in faults
        tau_f = c["fuel_lag_s"] if self.fuel_ok else c["fuel_off_s"]
        self.fuel_avail += ((1.0 if self.fuel_ok else 0.0) - self.fuel_avail) * min(1.0, h / tau_f)    # gas line fills the carburetor, then drains
        air = (rpm_now - c["gas_min_rpm"]) / (c["carb_full_rpm"] - c["gas_min_rpm"])                 # regulator lifts once the venturi sees airflow
        air = 0.0 if air < 0.0 else (1.0 if air > 1.0 else air)
        self.phi = c["phi_run"] * air * self.fuel_avail
        adv = c["adv_crank"] + (c["adv_run"] - c["adv_crank"]) * min(1.0, max(0.0, (rpm_now - 250.0) / 300.0))
        # --- cylinders ---
        dth = w * h
        th_new = self.theta + dth
        tg = 0.0
        p_exh = c["p_exh"]; p_cc = c["p_crankcase"]; g = c["gamma"]
        for i in range(c["n_cyl"]):
            cy = self.cyl[i]
            thc_new = ((th_new - self.off[i] + TWO_PI) % (2.0 * TWO_PI)) - TWO_PI
            reg = self.region(thc_new)
            v_new, dv = self.vol(thc_new)
            cy.fire_flag = False
            if reg == 0:
                cy.p = self.map_p * 0.95; cy.armed = False; cy.lit = False
            elif reg == 1:
                if cy.reg != 1:                                        # intake valve just closed: trap the charge
                    cy.p = self.map_p * 0.95; cy.v = v_new; cy.armed = True; cy.lit = False; cy.xb = 0.0
                    cy.m = cy.p * v_new / (c["r_gas"] * c["t_charge"])
                else:
                    p = cy.p * (cy.v / v_new) ** g
                    spark = -adv * DEG
                    if cy.armed and cy.th < spark <= thc_new and cy.th < thc_new:
                        cy.armed = False
                        n = i + 1
                        if self.ign_ok and self.phi >= c["phi_lean_limit"] and not ("misfire" in faults and n == 3):
                            f_m = c["eta_vol"] * cy.m / (c["afr_stoich"] / self.phi + 1.0)
                            lean = min(1.0, (self.phi - c["phi_lean_limit"]) / 0.25)
                            noise = 1.0 + c["cyc_noise"] * (2.0 * self.rng.uniform() - 1.0)
                            cy.q = f_m * c["lhv"] * c["eta_comb"] * lean * noise
                            cy.lit = True; cy.xb = 0.0; cy.fire_flag = True
                            self.fire_count[i] += 1; self.fired.append(n)
                        else:
                            self.misfire_count += 1 if self.ign_ok and self.fuel_ok else 0
                    if cy.lit:
                        th0 = -adv * DEG + c["delay_deg"] * DEG
                        x1 = self.wiebe(thc_new, th0)
                        p += (g - 1.0) * cy.q * (x1 - cy.xb) / v_new
                        cy.xb = x1
                    p -= c["k_leak"] * (p - p_exh) * h
                    if p < p_exh: p = p_exh
                    cy.p = p
                cy.v = v_new
            else:
                cy.p = p_exh; cy.lit = False; cy.armed = False
            cy.reg = reg; cy.th = thc_new
            cy.torque = (cy.p - p_cc) * dv
            tg += cy.torque
        self.theta = th_new % (2.0 * TWO_PI)
        # --- friction, load ---
        cold = 1.0 + c["fric_cold_per_f"] * max(0.0, 120.0 - self.cool)
        fmep = (c["fmep0"] + c["fmep_k"] * (rpm_now / 1800.0)) * cold
        t_fric = fmep * (self.vd_cyl * c["n_cyl"]) / (4.0 * math.pi) if w > 0.0 else 0.0
        w_rated = c["pump_rpm_rated"] * TWO_PI / 60.0
        t_load = (c["pump_kw_rated"] * 1000.0 / w_rated) * (w / w_rated) ** 2 if w > 0.0 else 0.0
        self.t_gas = tg; self.t_fric = t_fric; self.t_load = t_load
        net = tg + self.t_start - t_fric - t_load
        self.omega = w + net / (c["j_engine"] + c["j_driveline"]) * h
        if self.omega < 0.0: self.omega = 0.0                           # no reverse rotation (ratchet at the pinion and compression stop)

    # ---- slow variables: oil, coolant, abuse counter ----
    def _slow(self, dt, faults):
        c = self.c
        rpm = self.rpm
        tgt = 0.0 if rpm < 15.0 else c["oil_base_psi"] + c["oil_psi_per_rpm"] * rpm
        if "lowoil" in faults: tgt *= 0.3
        tau = c["oil_tau_up"] if tgt > self.oil else c["oil_tau_down"]
        self.oil += (tgt - self.oil) * min(1.0, dt / tau)
        load = rpm / c["rated_rpm"]
        self.pump = min(1.0, max(0.0, (rpm - 1150.0) / 100.0))           # well turbine pump lifts water only above about 1200 rpm (owner, Dec 27): 0 below 1150, full at 1250
        flow = self.pump * (0.0 if "nowater" in faults else (0.35 if "foulhx" in faults else 1.0))
        heat_in = (0.63 * load + (0.2 if rpm > 0 else 0.0)) + (0.6 if ("overheat" in faults and rpm > 400) else 0.0)
        heat_out = 0.0067 * flow * (self.cool - c["well_f"]) * (1.0 if rpm > 0 else 0.1)   # no water moving past the exchanger when the pump is stopped
        self.cool += (heat_in - heat_out) * dt
        if self.contacts and rpm > 500.0: self.starter_abuse += dt
        load_a = c["ign_load_a"] if self.ign_on else 0.0
        if self.i_start > 1.0: self.i_batt = -self.i_start - load_a                  # cranking: the battery discharges
        elif rpm > c["alt_cut_in_rpm"]:                                                # alternator carries the loads and recharges the battery
            chg = min(c["alt_max_a"], 4.0 + self.deficit / 30.0)
            self.deficit = max(0.0, self.deficit - chg * dt)
            self.i_batt = chg
        else: self.i_batt = -load_a

    def snapshot(self):
        return {"rpm": self.rpm, "theta_deg": self.theta / DEG, "plate": self.plate, "map_kpa": self.map_p / 1000.0,
                "oil_psi": self.oil, "cool_f": self.cool, "v_batt": self.v_batt, "i_start": self.i_start,
                "ecm_sync": self.ecm_sync, "sol": self.sol, "kill": self.kill, "override": self.override, "pstart": self.pstart, "g_lead": self.g_lead, "g_gauge": self.g_gauge, "i_batt": self.i_batt, "i_amm": (self.i_batt + self.i_start) if self.i_start > 1.0 else self.i_batt, "vac_inhg": (self.c["p_atm"] - self.map_p) / 3386.39, "meshed": self.meshed, "contacts": self.contacts, "ign_ok": self.ign_ok,
                "fuel_ok": self.fuel_ok, "thr": self.thr, "pump": self.pump, "fires": sum(self.fire_count), "starter_abuse": self.starter_abuse, "t_gas": self.t_gas, "t_start": self.t_start}

/* Engine Twin physics core, JavaScript port of sim/engine_model.py (keep the two in step; scripts/model_parity.py compares them).
   Cummins NT/G855 natural gas engine, 12 V electric starter, crank-angle resolved. See the Python file for the full description
   and the source tag of every number. Works in the browser (window.EngineModel) and in node (module.exports). */
(function (root) {
  'use strict';
  const CFG = {
    n_cyl: 6, bore: 0.140, stroke: 0.152, rod: 0.3048, cr: 10.0, firing: [1, 5, 3, 6, 2, 4], ivc_abdc: 40.0, evo_bbdc: 50.0,
    gamma: 1.30, r_gas: 287.0, t_charge: 320.0, lhv: 47.0e6, afr_stoich: 17.2, phi_run: 1.00, eta_comb: 0.93, wiebe_a: 5.0, wiebe_m: 2.0,
    burn_deg: 60.0, delay_deg: 8.0, k_leak: 0.5, p_atm: 1.0e5, p_exh: 1.08e5, p_crankcase: 1.0e5, cyc_noise: 0.03,
    adv_run: 24.0, adv_crank: 6.0, ign_min_v: 8.0, ign_min_rpm: 40.0, ecm_sync_revs: 1.0, trip_oil_psi: 10.0, trip_water_f: 210.0, carb_full_rpm: 220.0, gas_min_rpm: 60.0, phi_lean_limit: 0.55,
    eta_vol: 0.85, fuel_lag_s: 0.8, fuel_off_s: 0.15,
    j_engine: 5.0, j_driveline: 2.5, fmep0: 1.6e5, fmep_k: 0.5e5, fric_cold_per_f: 0.012, pump_kw_rated: 85.0, pump_rpm_rated: 1800.0, gear_ratio: 1.0,
    idle_rpm: 700.0, rated_rpm: 1800.0, rpm_at_half: 1800.0, droop: 0.05, gov_tau: 0.20, rpm_filter_tau: 0.05, gov_td: 0.20, map_min: 0.18, map_exp: 0.7,
    v_oc: 12.6, r_batt: 0.0022, r_motor: 0.0025, k_e: 0.55, start_eff: 0.9, start_l_tau: 0.008, ring_teeth: 163, pinion_teeth: 11,
    sol_pull_s: 0.030, sol_release_s: 0.060, sol_dropout_v: 6.5,
    alt_cut_in_rpm: 650.0, alt_volts: 13.9, alt_max_a: 40.0, ign_load_a: 4.0,
    oil_base_psi: 3.0, oil_psi_per_rpm: 0.0235, oil_tau_up: 1.2, oil_tau_down: 1.8, well_f: 60.0,
  };
  const FAULTS = ['stall', 'lowoil', 'overheat', 'nowater', 'foulhx', 'weakbattery', 'nostart', 'overspeed', 'nofuel', 'misfire'];
  const DEG = Math.PI / 180.0, TWO_PI = 2.0 * Math.PI;
  const clamp01 = (x) => (x < 0.0 ? 0.0 : (x > 1.0 ? 1.0 : x));

  class Lcg {
    constructor(seed) { this.x = (seed === undefined ? 12345 : seed) >>> 0; }
    uniform() { this.x = (Math.imul(this.x, 1664525) + 1013904223) >>> 0; return this.x / 4294967296.0; }
  }

  class EngineModel {
    constructor(opts) {
      opts = opts || {};
      const cold = opts.cold === undefined ? true : opts.cold;
      const c = this.c = Object.assign({}, CFG, opts.cfg || {});
      this.area = Math.PI * c.bore * c.bore / 4.0; this.vd_cyl = this.area * c.stroke; this.vc = this.vd_cyl / (c.cr - 1.0);
      this.r_crank = c.stroke / 2.0; this.lam = this.r_crank / c.rod;
      this.off = new Array(c.n_cyl).fill(0.0);
      for (let k = 0; k < c.firing.length; k++) this.off[c.firing[k] - 1] = -k * (4.0 * Math.PI / c.n_cyl);
      this.cyl = []; for (let i = 0; i < c.n_cyl; i++) this.cyl.push({ p: 1.0e5, reg: 0, th: 0.0, m: 0.0, lit: false, q: 0.0, xb: 0.0, armed: false, v: 0.0, torque: 0.0 });
      this.rng = new Lcg(opts.seed);
      this.theta = 0.0; this.omega = 0.0; this.rpm = 0.0; this.rpm_f = 0.0; this.plate = 0.0; this.pump = 0.0; this.map_p = c.p_atm;
      this.cool = cold ? 70.0 : 140.0; this.oil = 0.0; this.sol = 0.0; this.i_start = 0.0; this.v_batt = c.v_oc; this.t_start = 0.0;
      this.meshed = false; this.contacts = false; this.t_gas = 0.0; this.t_fric = 0.0; this.t_load = 0.0;
      this.g_lead = false; this.g_gauge = false; this.kill = false; this.override = false; this.pstart = false;
      this.ign_ok = false; this.fuel_ok = false; this.phi = 0.0; this.fuel_avail = 0.0;
      this.deficit = 0.0; this.i_batt = 0.0; this.ign_on = false; this.sync_rev = 0.0; this.ecm_sync = false; this.starter_abuse = 0.0;
      this.fire_count = new Array(c.n_cyl).fill(0); this.misfire_count = 0; this.fired = [];
      this.ratio = c.ring_teeth / c.pinion_teeth; this.thr = 0.0; this.stroke_pct_per_s = 8.0;
    }
    vol(th) {
      const st = Math.sin(th), ct = Math.cos(th), root = Math.sqrt(1.0 - this.lam * this.lam * st * st);
      const x = this.r_crank * (1.0 - ct) + this.c.rod * (1.0 - root);
      const dx = this.r_crank * st + this.c.rod * this.lam * this.lam * st * ct / root;
      return [this.vc + this.area * x, this.area * dx];
    }
    region(thc) { const c = this.c; if (thc < (-Math.PI + c.ivc_abdc * DEG)) return 0; if (thc < (Math.PI - c.evo_bbdc * DEG)) return 1; return 2; }
    wiebe(thc, th0) { const c = this.c, u = (thc - th0) / (c.burn_deg * DEG); if (u <= 0.0) return 0.0; return 1.0 - Math.exp(-c.wiebe_a * Math.pow(u, c.wiebe_m + 1.0)); }

    /* inp: { starter, ign, fuel, thr_open, thr_close, faults:Set } */
    step(dt, inp) {
      const c = this.c, faults = inp.faults || new Set(); this.ign_on = this.ecm_sync;
      this.kill = !!inp.kill; this.override = !!inp.override; this.pstart = !!inp.pstart;
      this.g_gauge = (this.oil < c.trip_oil_psi || this.cool > c.trip_water_f) && !this.override;
      this.g_lead = this.kill || this.g_gauge;
      if (inp.thr_open && !inp.thr_close) this.thr = Math.min(100.0, this.thr + this.stroke_pct_per_s * dt);
      if (inp.thr_close && !inp.thr_open) this.thr = Math.max(0.0, this.thr - this.stroke_pct_per_s * dt);
      const weak = faults.has('weakbattery');
      const v_oc = c.v_oc - (weak ? 1.2 : 0.0), r_b = c.r_batt + (weak ? 0.003 : 0.0);
      this.fired = [];
      let t_left = dt;
      while (t_left > 1e-9) {
        const w = Math.max(this.omega, 0.0);
        const h = Math.min(1.0e-3, t_left, (3.0 * DEG) / Math.max(w, 1.0));
        this._substep(h, inp, faults, v_oc, r_b);
        t_left -= h;
      }
      this.rpm = this.omega * 60.0 / TWO_PI;
      this._slow(dt, faults);
    }

    _substep(h, inp, faults, v_oc, r_b) {
      const c = this.c, w = this.omega, rpm_now = w * 60.0 / TWO_PI;
      // ECM flywheel sync (owner): ignition always powered, spark enabled only after one crank turn above ign_min_rpm; forgets when stopped
      if (rpm_now >= c.ign_min_rpm) this.sync_rev += rpm_now * h / 60.0; else if (rpm_now < 10.0) this.sync_rev = 0.0;
      this.ecm_sync = this.sync_rev >= c.ecm_sync_revs;
      this.rpm_f += (rpm_now - this.rpm_f) * Math.min(1.0, h / c.rpm_filter_tau);
      const energized = (!!inp.starter || this.pstart) && this.v_batt > c.sol_dropout_v;
      if (energized) this.sol = Math.min(1.0, this.sol + h / c.sol_pull_s); else this.sol = Math.max(0.0, this.sol - h / c.sol_release_s);
      this.meshed = this.sol >= 0.7;
      this.contacts = energized && this.sol >= 0.85 && !faults.has('nostart');
      const r_tot = r_b + c.r_motor;
      let i_t = 0.0;
      if (this.contacts && this.meshed) i_t = Math.max(0.0, (v_oc - c.k_e * w * (this.meshed ? 1.0 : 0.0)) / r_tot);
      this.i_start += (i_t - this.i_start) * (1.0 - Math.exp(-h / c.start_l_tau));
      this.v_batt = v_oc - this.i_start * r_b;
      if (this.i_start > 0.0 && this.v_batt < 0.0) this.v_batt = 0.0;
      this.t_start = this.meshed ? c.k_e * this.i_start * c.start_eff : 0.0;
      this.deficit += this.i_start * h;
      if (rpm_now > c.alt_cut_in_rpm && this.i_start < 1.0) this.v_batt = Math.max(this.v_batt, c.alt_volts);
      const setpoint = c.idle_rpm + 2.0 * (c.rpm_at_half - c.idle_rpm) * this.thr / 100.0;
      const accel = (rpm_now - this.rpm_f) / c.rpm_filter_tau;
      let plate_t = (setpoint - this.rpm_f - c.gov_td * accel) / (c.droop * setpoint);
      plate_t = clamp01(plate_t);
      if (faults.has('overspeed')) plate_t = 1.0;
      if (this.thr < 0.5 && !faults.has('overspeed')) plate_t = 0.0;
      this.plate += (plate_t - this.plate) * Math.min(1.0, h / c.gov_tau);
      this.map_p = c.p_atm * (c.map_min + (1.0 - c.map_min) * Math.pow(this.plate, c.map_exp));
      this.ign_ok = this.ecm_sync && !this.g_lead && this.v_batt >= c.ign_min_v && rpm_now >= c.ign_min_rpm && !faults.has('stall');
      this.fuel_ok = !!inp.fuel && !faults.has('nofuel');
      const tau_f = this.fuel_ok ? c.fuel_lag_s : c.fuel_off_s;
      this.fuel_avail += ((this.fuel_ok ? 1.0 : 0.0) - this.fuel_avail) * Math.min(1.0, h / tau_f);
      const air = clamp01((rpm_now - c.gas_min_rpm) / (c.carb_full_rpm - c.gas_min_rpm));
      this.phi = c.phi_run * air * this.fuel_avail;
      const adv = c.adv_crank + (c.adv_run - c.adv_crank) * Math.min(1.0, Math.max(0.0, (rpm_now - 250.0) / 300.0));
      const th_new = this.theta + w * h;
      let tg = 0.0; const p_exh = c.p_exh, p_cc = c.p_crankcase, g = c.gamma;
      for (let i = 0; i < c.n_cyl; i++) {
        const cy = this.cyl[i];
        const thc_new = (((th_new - this.off[i] + TWO_PI) % (2.0 * TWO_PI)) - TWO_PI);
        const reg = this.region(thc_new), vv = this.vol(thc_new), v_new = vv[0], dv = vv[1];
        if (reg === 0) { cy.p = this.map_p * 0.95; cy.armed = false; cy.lit = false; }
        else if (reg === 1) {
          if (cy.reg !== 1) { cy.p = this.map_p * 0.95; cy.v = v_new; cy.armed = true; cy.lit = false; cy.xb = 0.0; cy.m = cy.p * v_new / (c.r_gas * c.t_charge); }
          else {
            let p = cy.p * Math.pow(cy.v / v_new, g);
            const spark = -adv * DEG;
            if (cy.armed && cy.th < spark && spark <= thc_new && cy.th < thc_new) {
              cy.armed = false; const n = i + 1;
              if (this.ign_ok && this.phi >= c.phi_lean_limit && !(faults.has('misfire') && n === 3)) {
                const f_m = c.eta_vol * cy.m / (c.afr_stoich / this.phi + 1.0);
                const lean = Math.min(1.0, (this.phi - c.phi_lean_limit) / 0.25);
                const noise = 1.0 + c.cyc_noise * (2.0 * this.rng.uniform() - 1.0);
                cy.q = f_m * c.lhv * c.eta_comb * lean * noise; cy.lit = true; cy.xb = 0.0;
                this.fire_count[i] += 1; this.fired.push(n);
              } else { this.misfire_count += (this.ign_ok && this.fuel_ok) ? 1 : 0; }
            }
            if (cy.lit) {
              const th0 = -adv * DEG + c.delay_deg * DEG, x1 = this.wiebe(thc_new, th0);
              p += (g - 1.0) * cy.q * (x1 - cy.xb) / v_new; cy.xb = x1;
            }
            p -= c.k_leak * (p - p_exh) * h;
            if (p < p_exh) p = p_exh;
            cy.p = p;
          }
          cy.v = v_new;
        } else { cy.p = p_exh; cy.lit = false; cy.armed = false; }
        cy.reg = reg; cy.th = thc_new; cy.torque = (cy.p - p_cc) * dv; tg += cy.torque;
      }
      this.theta = th_new % (2.0 * TWO_PI);
      const cold = 1.0 + c.fric_cold_per_f * Math.max(0.0, 120.0 - this.cool);
      const fmep = (c.fmep0 + c.fmep_k * (rpm_now / 1800.0)) * cold;
      const t_fric = w > 0.0 ? fmep * (this.vd_cyl * c.n_cyl) / (4.0 * Math.PI) : 0.0;
      const w_rated = c.pump_rpm_rated * TWO_PI / 60.0;
      const t_load = w > 0.0 ? (c.pump_kw_rated * 1000.0 / w_rated) * Math.pow(w / w_rated, 2) : 0.0;
      this.t_gas = tg; this.t_fric = t_fric; this.t_load = t_load;
      const net = tg + this.t_start - t_fric - t_load;
      this.omega = w + net / (c.j_engine + c.j_driveline) * h;
      if (this.omega < 0.0) this.omega = 0.0;
    }

    _slow(dt, faults) {
      const c = this.c, rpm = this.rpm;
      let tgt = rpm < 15.0 ? 0.0 : c.oil_base_psi + c.oil_psi_per_rpm * rpm;
      if (faults.has('lowoil')) tgt *= 0.3;
      const tau = tgt > this.oil ? c.oil_tau_up : c.oil_tau_down;
      this.oil += (tgt - this.oil) * Math.min(1.0, dt / tau);
      const load = rpm / c.rated_rpm;
      this.pump = Math.min(1.0, Math.max(0.0, (rpm - 1150.0) / 100.0));
      const flow = this.pump * (faults.has('nowater') ? 0.0 : (faults.has('foulhx') ? 0.35 : 1.0));
      const heat_in = (0.63 * load + (rpm > 0 ? 0.2 : 0.0)) + ((faults.has('overheat') && rpm > 400) ? 0.6 : 0.0);
      const heat_out = 0.0067 * flow * (this.cool - c.well_f) * (rpm > 0 ? 1.0 : 0.1);
      this.cool += (heat_in - heat_out) * dt;
      if (this.contacts && rpm > 500.0) this.starter_abuse += dt;
      const load_a = this.ign_on ? c.ign_load_a : 0.0;
      if (this.i_start > 1.0) this.i_batt = -this.i_start - load_a;
      else if (rpm > c.alt_cut_in_rpm) { const chg = Math.min(c.alt_max_a, 4.0 + this.deficit / 30.0); this.deficit = Math.max(0.0, this.deficit - chg * dt); this.i_batt = chg; }
      else this.i_batt = -load_a;
    }

    snapshot() {
      return { rpm: this.rpm, theta_deg: this.theta / DEG, plate: this.plate, map_kpa: this.map_p / 1000.0, oil_psi: this.oil, cool_f: this.cool,
        v_batt: this.v_batt, i_start: this.i_start, sol: this.sol, i_batt: this.i_batt, i_amm: this.i_start > 1.0 ? this.i_batt + this.i_start : this.i_batt, vac_inhg: (this.c.p_atm - this.map_p) / 3386.39,
        ecm_sync: this.ecm_sync, kill: this.kill, override: this.override, pstart: this.pstart, g_lead: this.g_lead, g_gauge: this.g_gauge, meshed: this.meshed, contacts: this.contacts, ign_ok: this.ign_ok, fuel_ok: this.fuel_ok, thr: this.thr, pump: this.pump,
        fires: this.fire_count.reduce((a, b) => a + b, 0), starter_abuse: this.starter_abuse, t_gas: this.t_gas, t_start: this.t_start };
    }
  }
  const api = { EngineModel, CFG, FAULTS, Lcg };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.EngineSim = api;
})(typeof window !== 'undefined' ? window : globalThis);

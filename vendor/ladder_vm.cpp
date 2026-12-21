#include "ladder_vm.h"
#include <stdlib.h>
#include <string.h>

static uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint32_t lvm_crc32(const uint8_t* data, size_t len) {
  uint32_t c = 0xffffffffu;
  for (size_t i = 0; i < len; i++) {
    c ^= data[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1u)));
  }
  return c ^ 0xffffffffu;
}

// Operand: kind(1) + 4 bytes. kind 0 slot, 1 const, 2 float slot, 3 float const.
static bool okOperand(const uint8_t* o, bool dest) {
  uint8_t k = o[0];
  if (k > 3) return false;
  if (dest && (k == 1 || k == 3)) return false;
  if ((k == 0 || k == 2) && rd16(o + 1) >= LVM_DT_SIZE) return false;
  return true;
}

// Walks one routine so the interpreter needs no bounds or stack checks.
static bool verify(const uint8_t* code, uint16_t len, int self, int nProg, uint16_t* calls, int nLib, uint16_t strLen) {
  int depth = 0;
  uint16_t pc = 0;
  *calls = 0;
  while (pc < len) {
    uint8_t op = code[pc++];
    switch (op) {
      case LVM_SOR: case LVM_EOR: case LVM_RET: break;
      case LVM_XIC: case LVM_XIO: case LVM_OTE: case LVM_OTL: case LVM_OTU: case LVM_ONS:
        if (pc + 2 > len || rd16(code + pc) >= LVM_DT_SIZE) return false;
        pc += 2;
        break;
      case LVM_BRS: depth += 2; if (depth > LVM_STACK) return false; break;
      case LVM_BRN: if (depth < 2) return false; break;
      case LVM_BRE: if (depth < 2) return false; depth -= 2; break;
      case LVM_EQU: case LVM_NEQ: case LVM_GRT: case LVM_LES: case LVM_GEQ: case LVM_LEQ:
        if (pc + 10 > len || !okOperand(code + pc, false) || !okOperand(code + pc + 5, false)) return false;
        pc += 10; break;
      case LVM_ADD: case LVM_SUB: case LVM_MUL: case LVM_DIV:
        if (pc + 15 > len || !okOperand(code + pc, false) || !okOperand(code + pc + 5, false) || !okOperand(code + pc + 10, true)) return false;
        pc += 15; break;
      case LVM_SCL:
        if (pc + 30 > len || !okOperand(code + pc, false) || !okOperand(code + pc + 5, false) || !okOperand(code + pc + 10, false) || !okOperand(code + pc + 15, false) || !okOperand(code + pc + 20, false) || !okOperand(code + pc + 25, true)) return false;
        pc += 30; break;
      case LVM_MOV:
        if (pc + 10 > len || !okOperand(code + pc, false) || !okOperand(code + pc + 5, true)) return false;
        pc += 10; break;
      case LVM_CLR:
        if (pc + 5 > len || !okOperand(code + pc, true)) return false;
        pc += 5; break;
      case LVM_TON: case LVM_TOF: case LVM_RTO:
        if (pc + 2 > len || rd16(code + pc) + 4 >= LVM_DT_SIZE) return false;
        pc += 2; break;
      case LVM_CTU: case LVM_CTD:
        if (pc + 2 > len || rd16(code + pc) + 6 >= LVM_DT_SIZE) return false;
        pc += 2; break;
      case LVM_RES:
        if (pc + 3 > len || code[pc + 2] > 1 || rd16(code + pc) + (code[pc + 2] ? 6 : 4) >= LVM_DT_SIZE) return false;
        pc += 3; break;
      case LVM_LIB: {
        if (pc + 4 > len) return false;
        int inst = code[pc], n = code[pc + 2], rt = code[pc + 3];
        if (inst >= nLib || n > LVM_LIB_ARGS || !(rt == 0 || rt == 1 || rt == 0xff)) return false;
        pc += 4;
        if (pc + n * 6 + 5 > len) return false;
        for (int i = 0; i < n; i++, pc += 6) {
          uint8_t type = code[pc], k = code[pc + 1];
          if (type > 2) return false;
          if (k == 4) { if (type != 2 || rd32(code + pc + 2) >= strLen) return false; }
          else { if (type == 2 || !okOperand(code + pc + 1, false)) return false; }
        }
        if (code[pc] != 0xff && (code[pc] > 3 || code[pc] == 1 || code[pc] == 3 || !okOperand(code + pc, true))) return false;
        pc += 5;
        break;
      }
      case LVM_JSR:
        if (pc + 1 > len || code[pc] >= nProg || code[pc] == self) return false;
        *calls |= (uint16_t)(1u << code[pc]);
        pc += 1; break;
      default: return false;
    }
  }
  return depth == 0;
}

// No routine may reach itself through JSR calls, and nesting stays within LVM_MAX_CALL.
static bool callsOk(const uint16_t* calls, int n) {
  uint8_t state[LVM_MAX_PROG] = {0};
  struct F { static bool go(const uint16_t* c, uint8_t* s, int i, int depth) {
    if (s[i] == 1 || depth > LVM_MAX_CALL) return false;
    if (s[i] == 2) return true;
    s[i] = 1;
    for (int j = 0; j < LVM_MAX_PROG; j++) if ((c[i] >> j) & 1) if (!go(c, s, j, depth + 1)) return false;
    s[i] = 2;
    return true;
  } };
  for (int i = 0; i < n; i++) if (!F::go(calls, state, i, 1)) return false;
  return true;
}

int lvm_parse(const uint8_t* b, size_t n, LvmProgram* p) {
  if (n < 24) return LVM_E_SHORT;
  const bool isV4 = (memcmp(b, "LDR4", 4) == 0 && b[4] == 4);
  const bool isV3 = (memcmp(b, "LDR3", 4) == 0 && b[4] == 3);
  if (!isV4 && !isV3) return LVM_E_MAGIC;
  if (isV4 && n < 28) return LVM_E_SHORT;
  if (rd32(b + n - 4) != lvm_crc32(b, n - 4)) return LVM_E_CRC;
  uint16_t scanMs = rd16(b + 6), nSlots = rd16(b + 8), nIn = rd16(b + 10), nOut = rd16(b + 12);
  uint16_t nInit = rd16(b + 14), nProg = rd16(b + 16), codeLen = rd16(b + 18), nLib = rd16(b + 20), strLen = rd16(b + 22);
  uint16_t nRetain = isV4 ? rd16(b + 24) : 0;
  uint16_t retainPeriodS = isV4 ? rd16(b + 26) : 0;
  if (nIn > LVM_MAX_IO || nOut > LVM_MAX_IO || nInit > LVM_MAX_INIT || nProg > LVM_MAX_PROG || nSlots > LVM_DT_SIZE || nLib > LVM_MAX_LIB || nRetain > LVM_MAX_RETAIN) return LVM_E_IO;
  size_t q = isV4 ? 28 : 24;
  LvmProgram* t = (LvmProgram*)calloc(1, sizeof(LvmProgram));
  if (!t) return LVM_E_MEM;
  int err = LVM_OK;
  int nReal = 0, nDev = 0;
  for (int i = 0; i < nIn; i++, q += 5) {
    uint16_t slot = rd16(b + q); uint8_t pin = b[q + 2];
    if (slot >= LVM_DT_SIZE) err = LVM_E_IO;
    if (pin >= LVM_DEV_BASE) {  // device tag: the firmware keeps it up to date, no GPIO
      if (nDev < LVM_MAX_DEV) { t->dev[nDev].slot = slot; t->dev[nDev].src = (uint8_t)(pin - LVM_DEV_BASE); nDev++; } else err = LVM_E_IO;
    } else { t->in[nReal].slot = slot; t->in[nReal].pin = pin; t->in[nReal].mode = b[q + 3]; t->in[nReal].invert = b[q + 4]; nReal++; }
  }
  for (int i = 0; i < nOut; i++, q += 4) {
    t->out[i].slot = rd16(b + q); t->out[i].pin = b[q + 2]; t->out[i].invert = b[q + 3];
    if (t->out[i].slot >= LVM_DT_SIZE) err = LVM_E_IO;
  }
  for (int i = 0; i < nInit; i++, q += 6) {
    t->init[i].slot = rd16(b + q); t->init[i].value = (int32_t)rd32(b + q + 2);
    if (t->init[i].slot >= LVM_DT_SIZE) err = LVM_E_IO;
  }
  for (int i = 0; i < nProg; i++, q += 9) {
    t->prog[i].mode = b[q]; t->prog[i].intervalMs = rd32(b + q + 1);
    t->prog[i].off = rd16(b + q + 5); t->prog[i].len = rd16(b + q + 7);
    if (t->prog[i].mode > LVM_M_OFF || (uint32_t)t->prog[i].off + t->prog[i].len > codeLen) err = LVM_E_CODE;
  }
  if (err) { free(t); return err; }
  for (int i = 0; i < nLib; i++) {
    if (q + 1 > n) { free(t); return LVM_E_SIZE; }
    size_t nl = b[q++];
    if (nl >= sizeof(t->lib[i].name) || q + nl + 4 + 1 > n) { free(t); return LVM_E_SIZE; }
    memcpy(t->lib[i].name, b + q, nl); t->lib[i].name[nl] = 0; q += nl;
    t->lib[i].hash = rd32(b + q); q += 4;
    size_t na = b[q++];
    if (na > LVM_LIB_ARGS || q + na * 4 + 4 > n) { free(t); return LVM_E_SIZE; }
    t->lib[i].nArgs = (uint8_t)na;
    for (size_t k = 0; k < na; k++, q += 4) t->lib[i].args[k] = (int32_t)rd32(b + q);
  }
  if (q + strLen + (size_t)nRetain * 2 + codeLen + 4u != n) { free(t); return LVM_E_SIZE; }
  if (strLen && b[q + strLen - 1] != 0) { free(t); return LVM_E_CODE; }
  for (int i = 0; i < nProg; i++) if ((uint32_t)t->prog[i].off + t->prog[i].len > codeLen) { free(t); return LVM_E_CODE; }
  // parse retain slot list (between strings and code in LDR4)
  const uint8_t* retainBuf = b + q + strLen;
  for (int i = 0; i < nRetain; i++) {
    uint16_t slot = rd16(retainBuf + i * 2);
    if (slot >= LVM_DT_SIZE) { free(t); return LVM_E_IO; }
    t->retain[i] = slot;
  }
  t->nRetain = nRetain; t->retainPeriodS = retainPeriodS;
  uint16_t calls[LVM_MAX_PROG] = {0};
  const uint8_t* codeStart = b + q + strLen + (size_t)nRetain * 2;
  for (int i = 0; i < nProg; i++) {
    if (!verify(codeStart + t->prog[i].off, t->prog[i].len, i, nProg, &calls[i], nLib, strLen)) { free(t); return LVM_E_CODE; }
  }
  if (!callsOk(calls, nProg)) { free(t); return LVM_E_CODE; }
  t->code = (uint8_t*)malloc((size_t)codeLen + strLen + 1);
  if (!t->code) { free(t); return LVM_E_MEM; }
  memcpy(t->code, codeStart, codeLen);
  memcpy(t->code + codeLen, b + q, strLen);
  t->strings = t->code + codeLen;
  t->strLen = strLen;
  t->nLib = (uint8_t)nLib;
  t->codeLen = codeLen;
  t->nIn = (uint8_t)nReal; t->nDev = (uint8_t)nDev; t->nOut = (uint8_t)nOut; t->nProg = (uint8_t)nProg; t->nInit = nInit;
  t->nSlots = nSlots;
  t->scanMs = scanMs < 1 ? 1 : (scanMs > 1000 ? 1000 : scanMs);
  *p = *t;
  free(t);
  return LVM_OK;
}

void lvm_free(LvmProgram* p) {
  if (p->code) free(p->code);
  p->code = nullptr;
  p->strings = nullptr;
  p->codeLen = 0;
}

void lvm_reset(const LvmProgram* p, int32_t* dt, LvmRuntime* rt) {
  memset(dt, 0, sizeof(int32_t) * LVM_DT_SIZE);
  for (int i = 0; i < p->nInit; i++) dt[p->init[i].slot] = p->init[i].value;
  memset(rt, 0, sizeof(*rt));
}

// Bumpless swap: keeps the running values of slots below oldSlots (the editor guarantees those tags did not move),
// clears and initialises only the new slots, keeps the start-once flag and timer based program counters.
void lvm_keep(const LvmProgram* p, int32_t* dt, LvmRuntime* rt, int oldSlots) {
  (void)rt;
  if (oldSlots < 0) oldSlots = 0;
  if (oldSlots > LVM_DT_SIZE) oldSlots = LVM_DT_SIZE;
  memset(dt + oldSlots, 0, sizeof(int32_t) * (LVM_DT_SIZE - oldSlots));
  for (int i = 0; i < p->nInit; i++) if (p->init[i].slot >= oldSlots) dt[p->init[i].slot] = p->init[i].value;
}

// Forces hold slots at a value whatever the program does. Mirrors applyForces in editor/js/vm.js.
void lvm_apply_forces(int32_t* dt, const LvmForce* f, int n, int nSlots) {
  if (!f || n <= 0 || nSlots <= 0) return;
  if (nSlots > LVM_DT_SIZE) nSlots = LVM_DT_SIZE;
  for (int i = 0; i < n; i++) if (f[i].slot < (uint16_t)nSlots) dt[f[i].slot] = f[i].value;
}

static inline float asF(int32_t v) { float f; memcpy(&f, &v, 4); return f; }
static inline int32_t asI(float f) { int32_t v; memcpy(&v, &f, 4); return v; }
static inline int32_t toInt(float f) {
  if (f != f) return 0;
  if (f >= 2147483648.0f) return INT32_MAX;
  if (f <= -2147483648.0f) return INT32_MIN;
  return (int32_t)f;
}

struct Opnd { int32_t i; float f; bool isF; };
static inline Opnd rdOp(const int32_t* dt, const uint8_t* o) {
  Opnd r; uint8_t k = o[0];
  int32_t raw = (int32_t)rd32(o + 1);
  if (k == 0) { r.i = dt[rd16(o + 1)]; r.f = 0; r.isF = false; }
  else if (k == 1) { r.i = raw; r.f = 0; r.isF = false; }
  else if (k == 2) { r.f = asF(dt[rd16(o + 1)]); r.i = 0; r.isF = true; }
  else { r.f = asF(raw); r.i = 0; r.isF = true; }
  return r;
}
static inline float asFloat(const Opnd& o) { return o.isF ? o.f : (float)o.i; }
static inline void wrOp(int32_t* dt, const uint8_t* o, int32_t iv, float fv, bool isF) {
  uint16_t s = rd16(o + 1);
  if (o[0] == 2) dt[s] = asI(isF ? fv : (float)iv);
  else dt[s] = isF ? toInt(fv) : iv;
}

static uint32_t (*g_clock)(void) = nullptr;
static uint32_t* g_accUs = nullptr;
static uint16_t* g_ran = nullptr;
static uint32_t g_kids = 0;
void lvm_set_clock(uint32_t (*fn)(void)) { g_clock = fn; }

static void runBody(const LvmProgram* p, int32_t* dt, int idx, uint32_t dtMs, int depth);
// Runs one routine and, when a clock is set, adds its own time (without the programs it called) to the scan's tally.
static void runRoutine(const LvmProgram* p, int32_t* dt, int idx, uint32_t dtMs, int depth) {
  if (!g_clock || !g_accUs) { runBody(p, dt, idx, dtMs, depth); return; }
  uint32_t outer = g_kids; g_kids = 0;
  uint32_t t0 = g_clock();
  runBody(p, dt, idx, dtMs, depth);
  uint32_t incl = g_clock() - t0;
  g_accUs[idx] += incl - (g_kids > incl ? incl : g_kids);
  *g_ran |= (uint16_t)(1u << idx);
  g_kids = outer + incl;
}

static void runBody(const LvmProgram* p, int32_t* dt, int idx, uint32_t dtMs, int depth) {
  const uint8_t* code = p->code + p->prog[idx].off;
  const uint16_t len = p->prog[idx].len;
  uint8_t acc = 1;
  uint8_t st[LVM_STACK];
  int sp = 0;
  for (uint16_t pc = 0; pc < len;) {
    uint8_t op = code[pc++];
    switch (op) {
      case LVM_SOR: acc = 1; break;
      case LVM_EOR: break;
      case LVM_XIC: acc &= dt[rd16(code + pc)] != 0 ? 1 : 0; pc += 2; break;
      case LVM_XIO: acc &= dt[rd16(code + pc)] != 0 ? 0 : 1; pc += 2; break;
      case LVM_OTE: dt[rd16(code + pc)] = acc; pc += 2; break;
      case LVM_OTL: if (acc) dt[rd16(code + pc)] = 1; pc += 2; break;
      case LVM_OTU: if (acc) dt[rd16(code + pc)] = 0; pc += 2; break;
      case LVM_BRS: st[sp++] = acc; st[sp++] = 0; break;
      case LVM_BRN: st[sp - 1] |= acc; acc = st[sp - 2]; break;
      case LVM_BRE: { uint8_t r = st[sp - 1] | acc; sp -= 2; acc = r; break; }
      case LVM_EQU: case LVM_NEQ: case LVM_GRT: case LVM_LES: case LVM_GEQ: case LVM_LEQ: {
        Opnd a = rdOp(dt, code + pc), b = rdOp(dt, code + pc + 5); pc += 10;
        bool r;
        if (a.isF || b.isF) {
          float x = asFloat(a), y = asFloat(b);
          r = op == LVM_EQU ? x == y : op == LVM_NEQ ? x != y : op == LVM_GRT ? x > y : op == LVM_LES ? x < y : op == LVM_GEQ ? x >= y : x <= y;
        } else {
          int32_t x = a.i, y = b.i;
          r = op == LVM_EQU ? x == y : op == LVM_NEQ ? x != y : op == LVM_GRT ? x > y : op == LVM_LES ? x < y : op == LVM_GEQ ? x >= y : x <= y;
        }
        acc &= r ? 1 : 0;
        break;
      }
      case LVM_ADD: case LVM_SUB: case LVM_MUL: case LVM_DIV: {
        Opnd a = rdOp(dt, code + pc), b = rdOp(dt, code + pc + 5);
        const uint8_t* d = code + pc + 10; pc += 15;
        if (!acc) break;
        if (a.isF || b.isF) {
          float x = asFloat(a), y = asFloat(b), r;
          volatile float t;
          if (op == LVM_ADD) t = x + y; else if (op == LVM_SUB) t = x - y; else if (op == LVM_MUL) t = x * y; else t = (y == 0.0f) ? 0.0f : x / y;
          r = t;
          if (r != r || r > 3.4028234663852886e38f || r < -3.4028234663852886e38f) r = 0.0f;
          wrOp(dt, d, 0, r, true);
        } else {
          int32_t r;
          uint32_t ux = (uint32_t)a.i, uy = (uint32_t)b.i;
          if (op == LVM_ADD) r = (int32_t)(ux + uy);
          else if (op == LVM_SUB) r = (int32_t)(ux - uy);
          else if (op == LVM_MUL) r = (int32_t)(ux * uy);
          else r = b.i == 0 ? 0 : b.i == -1 ? (int32_t)(0u - ux) : a.i / b.i;
          wrOp(dt, d, r, 0, false);
        }
        break;
      }
      case LVM_SCL: {
        Opnd a = rdOp(dt, code + pc), iLo = rdOp(dt, code + pc + 5), iHi = rdOp(dt, code + pc + 10), oLo = rdOp(dt, code + pc + 15), oHi = rdOp(dt, code + pc + 20);
        const uint8_t* d = code + pc + 25; pc += 30;
        if (!acc) break;
        float av = asFloat(a), ilo = asFloat(iLo), ihi = asFloat(iHi), olo = asFloat(oLo), ohi = asFloat(oHi);
        float span = ihi - ilo;
        float r = (span == 0.0f) ? olo : ((av - ilo) / span) * (ohi - olo) + olo;
        if (r != r || r > 3.4028234663852886e38f || r < -3.4028234663852886e38f) r = olo;
        wrOp(dt, d, 0, r, true);
        break;
      }
      case LVM_MOV: {
        Opnd a = rdOp(dt, code + pc); const uint8_t* d = code + pc + 5; pc += 10;
        if (acc) { if (d[0] == 2) wrOp(dt, d, a.i, a.f, a.isF); else wrOp(dt, d, a.i, a.f, a.isF); }
        break;
      }
      case LVM_CLR: if (acc) { dt[rd16(code + pc + 1)] = 0; } pc += 5; break;
      case LVM_TON: case LVM_TOF: case LVM_RTO: {
        int b = rd16(code + pc); pc += 2;
        int32_t *PRE = &dt[b], *ACC = &dt[b + 1], *EN = &dt[b + 2], *TT = &dt[b + 3], *DN = &dt[b + 4];
        if (op == LVM_TON) {
          if (acc) {
            *EN = 1;
            if (*ACC < *PRE) { int64_t v = (int64_t)*ACC + dtMs; *ACC = v > *PRE ? *PRE : (int32_t)v; }
            *TT = *ACC < *PRE; *DN = *ACC >= *PRE;
          } else { *EN = 0; *TT = 0; *DN = 0; *ACC = 0; }
        } else if (op == LVM_TOF) {
          if (acc) { *EN = 1; *DN = 1; *TT = 0; *ACC = 0; }
          else {
            *EN = 0;
            if (*DN) {
              int64_t v = (int64_t)*ACC + dtMs; *ACC = v > *PRE ? *PRE : (int32_t)v;
              if (*ACC >= *PRE) { *DN = 0; *TT = 0; } else *TT = 1;
            } else *TT = 0;
          }
        } else {
          if (acc) {
            *EN = 1;
            if (*ACC < *PRE) { int64_t v = (int64_t)*ACC + dtMs; *ACC = v > *PRE ? *PRE : (int32_t)v; }
            *TT = *ACC < *PRE; *DN = *ACC >= *PRE;
          } else { *EN = 0; *TT = 0; }
        }
        break;
      }
      case LVM_CTU: case LVM_CTD: {
        int b = rd16(code + pc); pc += 2;
        int32_t *PRE = &dt[b], *ACC = &dt[b + 1], *CU = &dt[b + 2], *CD = &dt[b + 3], *DN = &dt[b + 4], *OV = &dt[b + 5], *UN = &dt[b + 6];
        if (op == LVM_CTU) {
          if (acc && !*CU) { if (*ACC == INT32_MAX) { *ACC = INT32_MIN; *OV = 1; } else (*ACC)++; }
          *CU = acc; *DN = *ACC >= *PRE;
        } else {
          if (acc && !*CD) { if (*ACC == INT32_MIN) { *ACC = INT32_MAX; *UN = 1; } else (*ACC)--; }
          *CD = acc; *DN = *ACC <= *PRE;
        }
        break;
      }
      case LVM_RES: {
        int b = rd16(code + pc), kind = code[pc + 2]; pc += 3;
        if (acc) {
          dt[b + 1] = 0; dt[b + 2] = 0; dt[b + 3] = 0; dt[b + 4] = 0;
          if (kind) { dt[b + 5] = 0; dt[b + 6] = 0; }
        }
        break;
      }
      case LVM_ONS: {
        int s = rd16(code + pc); pc += 2;
        uint8_t out = (acc && !dt[s]) ? 1 : 0;
        dt[s] = acc; acc = out;
        break;
      }
      case LVM_LIB: {
        int inst = code[pc], fnx = code[pc + 1], na = code[pc + 2], rtype = code[pc + 3];
        pc += 4;
        LvmArg a[LVM_LIB_ARGS];
        for (int i = 0; i < na; i++, pc += 6) {
          uint8_t type = code[pc];
          a[i].s = nullptr; a[i].i = 0;
          if (code[pc + 1] == 4) a[i].s = (const char*)(p->strings + rd32(code + pc + 2));
          else {
            Opnd o = rdOp(dt, code + pc + 1);
            if (type == 1) a[i].i = asI(asFloat(o)); else a[i].i = o.isF ? toInt(o.f) : o.i;
          }
        }
        const uint8_t* rd = code + pc; pc += 5;
        if (acc) {
          int32_t r = 0;
          lvm_lib_call(inst, fnx, a, na, &r);
          if (rd[0] != 0xff) { if (rtype == 1) wrOp(dt, rd, 0, asF(r), true); else wrOp(dt, rd, r, 0, false); }
        }
        break;
      }
      case LVM_JSR: { uint8_t t = code[pc++]; if (acc && depth < LVM_MAX_CALL) runRoutine(p, dt, t, dtMs, depth + 1); break; }
      case LVM_RET: if (acc) return; break;
      default: return;
    }
  }
}

void lvm_scan(const LvmProgram* p, int32_t* dt, LvmRuntime* rt, uint32_t elapsedMs) {
  if (g_clock) { memset(rt->accUs, 0, sizeof rt->accUs); rt->ran = 0; g_accUs = rt->accUs; g_ran = &rt->ran; g_kids = 0; }
  if (!rt->started) {
    rt->started = true;
    for (int i = 0; i < p->nProg; i++) if (p->prog[i].mode == LVM_M_START) runRoutine(p, dt, i, elapsedMs, 1);
  }
  for (int i = 0; i < p->nProg; i++) {
    uint8_t m = p->prog[i].mode;
    if (m == LVM_M_SCAN) runRoutine(p, dt, i, elapsedMs, 1);
    else if (m == LVM_M_TIMER) {
      rt->acc[i] += elapsedMs;
      if (rt->acc[i] >= p->prog[i].intervalMs) { uint32_t d = rt->acc[i]; rt->acc[i] = 0; runRoutine(p, dt, i, d, 1); }
    }
  }
  if (g_clock) {
    for (int i = 0; i < p->nProg; i++) if (rt->ran & (1u << i)) { rt->us[i] = rt->accUs[i]; if (rt->accUs[i] > rt->usMax[i]) rt->usMax[i] = rt->accUs[i]; }
    g_accUs = nullptr; g_ran = nullptr;
  }
  lvm_lib_post();
}

int lvm_libs_attach(const LvmProgram* p) {
  lvm_lib_detach();
  for (int i = 0; i < p->nLib; i++) { int e = lvm_lib_attach(i, &p->lib[i]); if (e) { lvm_lib_detach(); return e; } }
  return 0;
}

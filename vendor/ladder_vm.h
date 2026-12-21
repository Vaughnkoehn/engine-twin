// Ladder bytecode VM. No Arduino dependency so it can be built and tested on a PC.
// Package format (LDR3) is documented in editor/js/package.js. Semantics mirror editor/js/vm.js.
#pragma once
#include <stdint.h>
#include <stddef.h>

#define LVM_DT_SIZE 1024
#define LVM_MAX_IO 64
#define LVM_MAX_INIT 256
#define LVM_MAX_PROG 16
#define LVM_STACK 16
#define LVM_MAX_CALL 8
#define LVM_MAX_LIB 8
#define LVM_LIB_ARGS 8
#define LVM_DEV_BASE 200  // an input entry with pin >= this is a device tag (value about the board), not a GPIO
#define LVM_MAX_DEV 16
#define LVM_MAX_FORCE 64  // forces installed at once (editor/js/force.js MAX_FORCES)
#define LVM_MAX_RETAIN 256  // retained slots (editor/js/compiler.js MAX_RETAIN)

enum LvmOp : uint8_t {
  LVM_SOR = 0x01, LVM_EOR = 0x02,
  LVM_XIC = 0x10, LVM_XIO = 0x11,
  LVM_OTE = 0x20, LVM_OTL = 0x21, LVM_OTU = 0x22,
  LVM_BRS = 0x30, LVM_BRN = 0x31, LVM_BRE = 0x32,
  LVM_EQU = 0x40, LVM_NEQ = 0x41, LVM_GRT = 0x42, LVM_LES = 0x43, LVM_GEQ = 0x44, LVM_LEQ = 0x45,
  LVM_ADD = 0x50, LVM_SUB = 0x51, LVM_MUL = 0x52, LVM_DIV = 0x53, LVM_MOV = 0x54, LVM_CLR = 0x55, LVM_SCL = 0x56,
  LVM_TON = 0x60, LVM_TOF = 0x61, LVM_RTO = 0x62, LVM_CTU = 0x63, LVM_CTD = 0x64, LVM_RES = 0x65, LVM_ONS = 0x66,
  LVM_JSR = 0x70, LVM_RET = 0x71,
  LVM_LIB = 0x80,
};

enum LvmMode : uint8_t { LVM_M_SCAN = 0, LVM_M_TIMER = 1, LVM_M_START = 2, LVM_M_CALL = 3, LVM_M_OFF = 4 };

enum LvmErr {
  LVM_OK = 0, LVM_E_SHORT = 1, LVM_E_MAGIC = 2, LVM_E_VERSION = 3, LVM_E_CRC = 4,
  LVM_E_SIZE = 5, LVM_E_IO = 6, LVM_E_CODE = 7, LVM_E_MEM = 8,
  LVM_E_LIBMISSING = 9,  // program uses a library that is not in this firmware
  LVM_E_LIBHASH = 10,    // the library in this firmware differs from the editor's (build and flash again)
};

// A force holds one data table slot at a value whatever the program does. Forces are not part of a package:
// they are sent on their own (POST /api/force) and kept by the runtime.
struct LvmForce { uint16_t slot; int32_t value; };

struct LvmInput { uint16_t slot; uint8_t pin; uint8_t mode; uint8_t invert; };
struct LvmOutput { uint16_t slot; uint8_t pin; uint8_t invert; };
struct LvmDev { uint16_t slot; uint8_t src; };
struct LvmInit { uint16_t slot; int32_t value; };
struct LvmLib { char name[24]; uint32_t hash; uint8_t nArgs; int32_t args[LVM_LIB_ARGS]; };
struct LvmArg { int32_t i; const char* s; };
struct LvmRoutine { uint8_t mode; uint32_t intervalMs; uint16_t off; uint16_t len; };

struct LvmProgram {
  uint16_t scanMs;
  uint16_t nSlots;
  uint8_t nIn, nOut, nProg, nDev;
  uint16_t nInit;
  LvmInput in[LVM_MAX_IO];
  LvmOutput out[LVM_MAX_IO];
  LvmDev dev[LVM_MAX_DEV];
  LvmInit init[LVM_MAX_INIT];
  LvmRoutine prog[LVM_MAX_PROG];
  uint8_t nLib;
  LvmLib lib[LVM_MAX_LIB];
  uint16_t strLen;
  const uint8_t* strings;  // points into the owned buffer below
  uint16_t nRetain;
  uint16_t retainPeriodS;
  uint16_t retain[LVM_MAX_RETAIN];
  uint16_t codeLen;
  uint8_t* code;  // owned, release with lvm_free (string constants follow the code)
};

// Per program run state (timer based routines and the start-once flag).
struct LvmRuntime {
  bool started;
  uint32_t acc[LVM_MAX_PROG];
  // Own run time of each program in microseconds (calls into other programs are counted for the callee), measured only when a clock is set.
  uint32_t accUs[LVM_MAX_PROG];  // being added up during the current scan
  uint32_t us[LVM_MAX_PROG];     // last scan in which the program ran
  uint32_t usMax[LVM_MAX_PROG];  // longest since load
  uint16_t ran;                  // bit per program that ran in the current scan
};
// Optional microsecond clock. With it set, lvm_scan fills LvmRuntime::us and usMax. Two clock reads per program run.
void lvm_set_clock(uint32_t (*fn)(void));

uint32_t lvm_crc32(const uint8_t* data, size_t len);
// Parses and statically verifies a package. Returns LVM_OK or an LvmErr.
int lvm_parse(const uint8_t* buf, size_t len, LvmProgram* p);
void lvm_free(LvmProgram* p);
// Clears the data table, applies initial values and resets the runtime. Call after loading and on restart.
void lvm_reset(const LvmProgram* p, int32_t* dt, LvmRuntime* rt);
// Bumpless program change: like lvm_reset but keeps the values of the first oldSlots slots and the runtime state.
void lvm_keep(const LvmProgram* p, int32_t* dt, LvmRuntime* rt, int oldSlots);
// Runs one scan. elapsedMs is the time since the previous scan. The program must have passed lvm_parse.
void lvm_scan(const LvmProgram* p, int32_t* dt, LvmRuntime* rt, uint32_t elapsedMs);
// Writes every force into the data table. Mirrors applyForces in editor/js/vm.js.
// Call it twice per scan: after the inputs are read (so the program sees the forced value) and again
// after lvm_scan, before the outputs are written (so a forced output reaches the pin).
void lvm_apply_forces(int32_t* dt, const LvmForce* f, int n, int nSlots);

// Library hooks. The firmware gets them from the generated lib_glue.cpp, tests provide their own.
// lvm_lib_attach: create the instance (inst = index in the package's library table), 0 or an LvmErr.
int lvm_lib_attach(int inst, const LvmLib* lib);
void lvm_lib_detach(void);
// Called for a LIB instruction whose rung is true. ret gets the result bits (int, or float bits).
void lvm_lib_call(int inst, int fn, const LvmArg* args, int nArgs, int32_t* ret);
// Called once after each scan (flush the display, and so on).
void lvm_lib_post(void);
// Detaches old instances and attaches the program's libraries. Returns 0 or an LvmErr.
int lvm_libs_attach(const LvmProgram* p);

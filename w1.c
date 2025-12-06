// y1.c
// Final corrected VM C file for persistent VM behavior (Option A).
// Compile: gcc -shared -o y1.dll y1.c -lm -Wl,--kill-at

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <time.h>

#if defined(_WIN32) || defined(_WIN64)
  #define EXPORT __declspec(dllexport)
#else
  #define EXPORT __attribute__((visibility("default")))
#endif

/* ---------- CONFIG ---------- */
#define VM_FRAME_MAX 4096
#define HOLDING_REGS_SIZE 512
#define STACK_MAX 512
#define CODE_MAX 4096
#define MAX_AI 8
#define MAX_AO 4
#define MAX_DI 32
#define MAX_DO 32
#define MAX_PID_INSTANCES 8
#define MAX_SCHEDULERS 8

/* ---------- OPCODES ---------- */
enum {
    OP_LOAD_AI           = 0x10,
    OP_LOAD_BI           = 0x11,
    OP_LOAD_CONST_F32    = 0x12,
    OP_STORE_AO          = 0x13,
    OP_STORE_BO          = 0x14,
    OP_LOAD_DATETIME     = 0x15,
    OP_LOAD_TIME_COMP    = 0x16,
    OP_MODBUS_READ       = 0x17,
    OP_MODBUS_WRITE      = 0x18,
    OP_BACNET_READ       = 0x19,
    OP_BACNET_WRITE      = 0x1A,
    OP_LOAD_CONST_BOOL   = 0x1B,
    OP_LOAD_AV           = 0x1C,
    OP_LOAD_BV           = 0x1D,

    OP_ADD               = 0x20,
    OP_SUB               = 0x21,
    OP_MUL               = 0x22,
    OP_DIV               = 0x23,
    OP_MOD               = 0x24,
    OP_ABS               = 0x25,
    OP_ROUND             = 0x26,
    OP_NEG               = 0x27,
    OP_CEIL              = 0x28,
    OP_SIN               = 0x29,
    OP_COS               = 0x2A,
    OP_TAN               = 0x2B,
    OP_ASIN              = 0x2C,
    OP_ACOS              = 0x2D,
    OP_ATAN              = 0x2E,
    OP_EXP               = 0x2F,
    OP_LOG               = 0x30,
    OP_LOG10             = 0x31,
    OP_POW               = 0x32,
    OP_SQRT              = 0x33,
    OP_SCALE             = 0x34,
    OP_SCALE_PARAMS      = 0x35,
    OP_AVG               = 0x36,

    OP_GT                = 0x40,
    OP_LT                = 0x41,
    OP_GTE               = 0x42,
    OP_LTE               = 0x43,
    OP_EQ                = 0x44,
    OP_NEQ               = 0x45,
    OP_AND               = 0x46,
    OP_OR                = 0x47,
    OP_NOT               = 0x48,
    OP_XOR               = 0x49,
    OP_HYSTERESIS        = 0x4A,
    OP_HYSTERESIS_PARAMS = 0x4B,
    OP_SR_LATCH          = 0x4C,
    OP_D_LATCH           = 0x4D,
    OP_BSW               = 0x4E,
    OP_ASW               = 0x4F,

    OP_MIN               = 0x50,
    OP_MAX               = 0x51,
    OP_MIN_N             = 0x52,
    OP_MAX_N             = 0x53,
    OP_SCHEDULER         = 0x54,
    OP_SCHEDULER_PARAMS  = 0x55,

    OP_ON_DELAY          = 0x60,
    OP_OFF_DELAY         = 0x61,
    OP_PULSE             = 0x62,
    OP_TIMER             = 0x63,
    OP_TIMER_PARAMS      = 0x64,
    OP_COUNTER           = 0x65,
    OP_COUNTER_PARAMS    = 0x66,
    OP_ACCUMULATOR       = 0x67,
    OP_RUNTIME           = 0x68,
    OP_RUNTIME_PARAMS    = 0x69,

    OP_PID               = 0x70,
    OP_PID_PARAMS        = 0x71,
    OP_LEADLAG           = 0x72,
    OP_LEADLAG_PARAMS    = 0x73,
    OP_RAMP              = 0x74,
    OP_RAMP_PARAMS       = 0x75,
    OP_INTEGRATOR        = 0x76,
    OP_INTEGRATOR_PARAMS = 0x77,
    OP_LIMITER           = 0x78,
    OP_LIMITER_PARAMS    = 0x79,

    OP_COMMENT           = 0x80,
    OP_DELAY             = 0x81,
    OP_NOOP              = 0x82,

    OP_ADD_N             = 0x90,
    OP_SUB_N             = 0x91,
    OP_MUL_N             = 0x92,
    OP_AVG_N             = 0x93,

    OP_BIT_AND           = 0xA0,
    OP_BIT_OR            = 0xA1,
    OP_BIT_XOR           = 0xA2,
    OP_BIT_NOT           = 0xA3,
    OP_BIT_SHIFT         = 0xA4,

    OP_INT_TO_FLOAT      = 0xB0,
    OP_FLOAT_TO_INT      = 0xB1,
    OP_BOOL_TO_FLOAT     = 0xB2,
    OP_FLOAT_TO_BOOL     = 0xB3,

    OP_WRITE_AO          = 0xE0, // write top-of-stack to AO[channel]
    OP_WRITE_DO          = 0xE1, // write top-of-stack to DO[channel]

    OP_END               = 0xFF
};

/* ---------- FRAME BUFFERS ---------- */
static uint8_t VM_Frame[VM_FRAME_MAX];
static uint16_t VM_FrameIndex = 0;
static int VM_Reception_Active = 0;
static int VM_FrameReady = 0;
static uint8_t Validated_VM_Frame[VM_FRAME_MAX];
static uint16_t Validated_VM_FrameLen = 0;
static uint8_t last_response = 0;

/* ---------- EXPORTed MODBUS-MAPPED ARRAYS ---------- */
EXPORT uint16_t Holding_Registers[HOLDING_REGS_SIZE];
EXPORT uint8_t Coils[MAX_DO];
EXPORT uint8_t DiscreteInputs[MAX_DI];

/* ---------- INTERNAL IO STATE ---------- */
static float AI_arr[MAX_AI];
static float AO_arr[MAX_AO];
static uint8_t DI_arr[MAX_DI];
static uint8_t DO_arr[MAX_DO];

/* ---------- PERSISTENT VM STATE STRUCTS ---------- */
typedef struct { int initialized; float switch_delay; uint32_t last_switch_time; int current_output; } LeadLagState;
typedef struct { int initialized; float ramp_rate; float min_val; float max_val; float current_value; uint32_t last_time; int direction; } RampState;
typedef struct { int initialized; float integral; uint32_t last_time; float min, max; } IntegratorState;
typedef struct { int initialized; float kp, ki, kd, min, max, integral, prev_error, prev_pv; uint32_t last_time; int pv_init; int reverse; } PIDState;

static LeadLagState leadlag_states[8];
static RampState ramp_states[8];
static IntegratorState integrator_states[8];
static PIDState pid_states[MAX_PID_INSTANCES];

static float limiter_min = -1e12f, limiter_max = 1e12f;

/* ---------- VM Definition ---------- */
typedef struct {
    uint8_t code[CODE_MAX];
    int code_len;
    int pc;
    float stack[STACK_MAX];
    int sp;
    struct {
        int invalid_opcode_count;
        int execution_count;
    } diagnostics;
    uint32_t start_time_ms;
    uint32_t last_successful_execution;
    int b2p_last_state;
} VM;

/* ---------- TIME HELPERS ---------- */
static uint32_t sys_time_ms = 0;
/* HAL_GetTick increases by 1 ms every call. This simulates a 1ms tick. */
uint32_t HAL_GetTick(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((ts.tv_sec * 1000) + (ts.tv_nsec / 1000000));
}

/* ---------- CRC16 ---------- */
static uint16_t crc16_calculate(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; ++j) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;
            else crc >>= 1;
        }
    }
    return crc;
}

/* ---------- FLOAT/REG HELPERS (big-endian registers) ---------- */
static float regs_to_float_be(uint16_t hi, uint16_t lo) {
    uint32_t raw = ((uint32_t)hi << 16) | (uint32_t)lo;
    float f; memcpy(&f, &raw, sizeof(float)); return f;
}
static void float_to_regs_be(float v, uint16_t *hi, uint16_t *lo) {
    uint32_t raw; memcpy(&raw, &v, sizeof(float)); *hi = (uint16_t)(raw >> 16); *lo = (uint16_t)(raw & 0xFFFF);
}

/* ---------- FRAME VALIDATION / RECEIVING ---------- */
/*
Frame format:
AC DC | LEN_L LEN_H | payload (LEN bytes) | CRC_L CRC_H | FF
*/
EXPORT int validate_frame(const uint8_t *buf, int len) {
    if (!buf || len < 7) return 0;
    if (buf[0] != 0xAC || buf[1] != 0xDC) return 0;
    if (buf[len - 1] != 0xFF) return 0;
    uint16_t payload_len = (uint16_t)(buf[2] | (buf[3] << 8));
    if (payload_len == 0 || payload_len > (VM_FRAME_MAX - 7)) return 0;
    if (len != (int)(payload_len + 7)) return 0;
    const uint8_t *payload = &buf[4];
    const uint8_t *crc_ptr = &buf[4 + payload_len];
    uint16_t given_crc = (uint16_t)(crc_ptr[0] | (crc_ptr[1] << 8));
    uint16_t calc_crc = crc16_calculate(payload, payload_len);
    if (calc_crc != given_crc) return 0;
    memcpy(Validated_VM_Frame, buf, payload_len + 7);
    Validated_VM_FrameLen = payload_len + 7;
    VM_FrameReady = 1;
    last_response = (uint8_t)'Y';
    return 1;
}

EXPORT void sim_reset(void) {
    VM_FrameIndex = 0; VM_Reception_Active = 0; VM_FrameReady = 0; Validated_VM_FrameLen = 0; last_response = 0;
    memset(VM_Frame, 0, sizeof(VM_Frame));
}

EXPORT void feed_byte(uint8_t b) {
    if (VM_FrameIndex == 0 && b != 0xAC) return;
    VM_Reception_Active = 1;
    if (VM_FrameIndex < VM_FRAME_MAX) VM_Frame[VM_FrameIndex++] = b;
    else { VM_FrameIndex = 0; VM_Reception_Active = 0; last_response = (uint8_t)'N'; return; }
    if (VM_FrameIndex >= 4) {
        uint16_t payload_len = (uint16_t)(VM_Frame[2] | (VM_Frame[3] << 8));
        uint16_t total_len = (uint16_t)(payload_len + 7);
        if (VM_FrameIndex == total_len) {
            int ok = validate_frame(VM_Frame, total_len);
            if (!ok) last_response = (uint8_t)'N';
            VM_FrameIndex = 0;
            VM_Reception_Active = 0;
        }
    }
}

EXPORT int get_validated_frame(uint8_t *out_buf, int max_len) {
    if (!VM_FrameReady || Validated_VM_FrameLen == 0) return -1;
    int copy_len = (Validated_VM_FrameLen < (uint16_t)max_len) ? Validated_VM_FrameLen : max_len;
    memcpy(out_buf, Validated_VM_Frame, copy_len);
    return copy_len;
}

EXPORT uint8_t get_last_response(void) { return last_response; }

/* ---------- I/O GETTERS (for Python) ---------- */
EXPORT int get_all_ai(float *out, int max_count) {
    if (!out || max_count <= 0) return 0;
    int n = (max_count < MAX_AI) ? max_count : MAX_AI;
    for (int i = 0; i < n; ++i) {
        int r = 8 + i*2;
        if (r+1 < HOLDING_REGS_SIZE) out[i] = regs_to_float_be(Holding_Registers[r], Holding_Registers[r+1]);
        else out[i] = AI_arr[i];
    }
    return n;
}
EXPORT int get_all_ao(float *out, int max_count) {
    if (!out || max_count <= 0) return 0;
    int n = (max_count < MAX_AO) ? max_count : MAX_AO;
    for (int i = 0; i < n; ++i) out[i] = AO_arr[i];
    return n;
}
EXPORT int get_all_coils(uint8_t *out, int max_count) {
    if (!out || max_count <= 0) return 0;
    int n = (max_count < MAX_DO) ? max_count : MAX_DO;
    for (int i = 0; i < n; ++i) out[i] = DO_arr[i] ? 1 : 0;
    return n;
}
EXPORT int get_all_discrete_inputs(uint8_t *out, int max_count) {
    if (!out || max_count <= 0) return 0;
    int n = (max_count < MAX_DI) ? max_count : MAX_DI;
    for (int i = 0; i < n; ++i) out[i] = DI_arr[i] ? 1 : 0;
    return n;
}

/* ---------- I/O SETTERS (optional helpers) ---------- */
EXPORT void set_ai(int index, float value) {
    if (index < 0 || index >= MAX_AI) return;
    AI_arr[index] = value;
    uint16_t hi, lo; float_to_regs_be(value, &hi, &lo);
    if (8 + index*2 + 1 < HOLDING_REGS_SIZE) {
        Holding_Registers[8 + index*2] = hi;
        Holding_Registers[8 + index*2 + 1] = lo;
    }
}
EXPORT void set_di(int index, uint8_t val) {
    if (index < 0 || index >= MAX_DI) return;
    DI_arr[index] = val ? 1 : 0;
    DiscreteInputs[index] = DI_arr[index] ? 1 : 0;
}
EXPORT void set_holding_register(int idx, uint16_t val) {
    if (idx < 0 || idx >= HOLDING_REGS_SIZE) return;
    Holding_Registers[idx] = val;
}
EXPORT void set_coil(int idx, uint8_t val) {
    if (idx < 0 || idx >= MAX_DO) return;
    DO_arr[idx] = val ? 1 : 0;
    Coils[idx] = DO_arr[idx] ? 1 : 0;
}

/* ---------- HW READ/WRITE HOOKS USED BY VM ---------- */
static float hw_read_ai(int idx) {
    if (idx < 0 || idx >= MAX_AI) return 0.0f;
    int r = 8 + idx*2;
    if (r+1 < HOLDING_REGS_SIZE) return regs_to_float_be(Holding_Registers[r], Holding_Registers[r+1]);
    return AI_arr[idx];
}
static int hw_read_bi(int idx) {
    if (idx < 0 || idx >= MAX_DI) return 0;
    return DI_arr[idx] ? 1 : 0;
}
static float hw_read_av(int idx) { return hw_read_ai(idx); }
static int hw_read_bv(int idx) { return hw_read_bi(idx); }
static void hw_write_ao(int idx, float v) {
    if (idx < 0 || idx >= MAX_AO) return;
    AO_arr[idx] = v;
    uint16_t hi, lo; float_to_regs_be(v, &hi, &lo);
    int r = 28 + idx*2;
    if (r+1 < HOLDING_REGS_SIZE) { Holding_Registers[r] = hi; Holding_Registers[r+1] = lo; }
}
static void hw_write_bo(int idx, int val) {
    if (idx < 0 || idx >= MAX_DO) return;
    DO_arr[idx] = val ? 1 : 0;
    Coils[idx] = DO_arr[idx] ? 1 : 0;
}

/* ---------- STACK HELPERS ---------- */
static int push_safe(VM *vm, float v) {
    if (vm->sp >= STACK_MAX-1) return -1;
    vm->stack[++vm->sp] = v;
    return 0;
}
static float pop_safe(VM *vm) {
    if (vm->sp < 0) return 0.0f;
    return vm->stack[vm->sp--];
}

/* ---------- VM LIFECYCLE ---------- */
EXPORT VM* vm_create(void) {
    VM *m = (VM*)malloc(sizeof(VM));
    if (!m) return NULL;
    memset(m, 0, sizeof(VM));
    m->sp = -1;
    m->pc = 0;
    m->code_len = 0;
    m->start_time_ms = 0;
    m->last_successful_execution = 0;
    m->b2p_last_state = 0;
    return m;
}
EXPORT void vm_destroy(VM *m) {
    if (m) free(m);
}

/* Load validated frame's payload (payload bytes start at Validated_VM_Frame[4]) */
EXPORT int vm_load_validated_frame(VM *vm) {
    if (!vm || !VM_FrameReady) return -1;
    uint16_t payload = (uint16_t)(Validated_VM_Frame[2] | (Validated_VM_Frame[3] << 8));
    if (payload <= 0 || payload > CODE_MAX) return -2;
    memcpy(vm->code, &Validated_VM_Frame[4], payload);
    vm->code_len = (int)payload;
    vm->pc = 0;
    vm->sp = -1;
    return vm->code_len;
}

/* ---------- PERSISTENT VM POINTER ---------- */
static VM *persistent_vm = NULL;

/* ---------- MAIN VM EXECUTE ---------- */
EXPORT int vm_execute(VM *vm) {
    if (!vm || !vm->code || vm->code_len <= 0) return -1;

    vm->start_time_ms = HAL_GetTick();
    vm->diagnostics.invalid_opcode_count = 0;

    while (vm->pc < vm->code_len) {
        uint8_t op = vm->code[vm->pc++];
        int result = 0;

        switch (op) {

            case OP_LOAD_AI: {
                if (vm->pc >= vm->code_len) return -2;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= MAX_AI) return -20;
                result = push_safe(vm, hw_read_ai(idx));
                break;
            }

            case OP_LOAD_BI: {
                if (vm->pc >= vm->code_len) return -3;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= MAX_DI) return -21;
                result = push_safe(vm, (float)hw_read_bi(idx));
                break;
            }

            case OP_LOAD_AV : {
                if (vm->pc >= vm->code_len) return -3;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= MAX_AI) return -21;
                result = push_safe(vm, hw_read_av(idx));
                break;
            }
            case OP_LOAD_BV : {
                if (vm->pc >= vm->code_len) return -3;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= MAX_DI) return -21;
                result = push_safe(vm, (float)hw_read_bv(idx));
                break;
            }

            case OP_LOAD_CONST_F32: {
                if (vm->pc + 4 > vm->code_len) return -30;
                uint32_t raw = (uint32_t)vm->code[vm->pc] |
                               ((uint32_t)vm->code[vm->pc+1] << 8) |
                               ((uint32_t)vm->code[vm->pc+2] << 16) |
                               ((uint32_t)vm->code[vm->pc+3] << 24);
                vm->pc += 4;
                float f; memcpy(&f, &raw, sizeof(float));
                result = push_safe(vm, f);
                break;
            }

            case OP_LOAD_CONST_BOOL: {
                if (vm->pc >= vm->code_len) return -31;
                int bool_val = vm->code[vm->pc++];
                result = push_safe(vm, bool_val ? 1.0f : 0.0f);
                break;
            }

            /* Math ops (shortened style) */
            case OP_ADD: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, a + b); break; }
            case OP_SUB: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, a - b); break; }
            case OP_MUL: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, a * b); break; }
            case OP_DIV: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (fabsf(b) < 1e-12f) ? 0.0f : (a / b)); break; }
            case OP_MOD: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (b == 0.0f) ? 0.0f : fmodf(a, b)); break; }
            case OP_ABS: { float a = pop_safe(vm); result = push_safe(vm, fabsf(a)); break; }
            case OP_ROUND: { float a = pop_safe(vm); result = push_safe(vm, roundf(a)); break; }
            case OP_NEG: { float a = pop_safe(vm); result = push_safe(vm, -a); break; }
            case OP_CEIL: { float a = pop_safe(vm); result = push_safe(vm, ceilf(a)); break; }
            case OP_SIN: { float a = pop_safe(vm); result = push_safe(vm, sinf(a)); break; }
            case OP_COS: { float a = pop_safe(vm); result = push_safe(vm, cosf(a)); break; }
            case OP_TAN: { float a = pop_safe(vm); result = push_safe(vm, tanf(a)); break; }
            case OP_EXP: { float a = pop_safe(vm); result = push_safe(vm, expf(a)); break; }
            case OP_LOG: { float a = pop_safe(vm); result = push_safe(vm, (a > 0) ? logf(a) : 0.0f); break; }
            case OP_POW: {
                if (vm->pc + 4 > vm->code_len) return -30;
                uint32_t raw = (uint32_t)vm->code[vm->pc] | ((uint32_t)vm->code[vm->pc+1] << 8) |
                               ((uint32_t)vm->code[vm->pc+2] << 16) | ((uint32_t)vm->code[vm->pc+3] << 24);
                vm->pc += 4;
                float exponent; memcpy(&exponent, &raw, sizeof(float));
                float base = pop_safe(vm);
                result = push_safe(vm, powf(base, exponent));
                break;
            }
            case OP_SQRT: { float a = pop_safe(vm); result = push_safe(vm, (a >= 0) ? sqrtf(a) : 0.0f); break; }

            case OP_MIN: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (a < b) ? a : b); break; }
            case OP_MAX: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (a > b) ? a : b); break; }
            case OP_AVG: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (a + b) / 2.0f); break; }

            case OP_GT: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (a > b) ? 1.0f : 0.0f); break; }
            case OP_LT: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (a < b) ? 1.0f : 0.0f); break; }
            case OP_GTE: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (a >= b) ? 1.0f : 0.0f); break; }
            case OP_LTE: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (a <= b) ? 1.0f : 0.0f); break; }
            case OP_EQ: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (fabsf(a - b) < 1e-6f) ? 1.0f : 0.0f); break; }
            case OP_NEQ: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (fabsf(a - b) >= 1e-6f) ? 1.0f : 0.0f); break; }
            case OP_AND: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (a != 0.0f && b != 0.0f) ? 1.0f : 0.0f); break; }
            case OP_OR: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (a != 0.0f || b != 0.0f) ? 1.0f : 0.0f); break; }
            case OP_NOT: { float a = pop_safe(vm); result = push_safe(vm, (a == 0.0f) ? 1.0f : 0.0f); break; }
            case OP_XOR: { float b = pop_safe(vm), a = pop_safe(vm); result = push_safe(vm, (((int)a) ^ ((int)b)) ? 1.0f : 0.0f); break; }

            /* Legacy store opcodes (keeps compatibility) */
            case OP_STORE_AO: {
                if (vm->pc >= vm->code_len) return -4;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= MAX_AO) return -22;
                if (vm->sp < 0) return -24;
                float v = pop_safe(vm);
                hw_write_ao(idx, v);
                break;
            }
            case OP_STORE_BO: {
                if (vm->pc >= vm->code_len) return -5;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= MAX_DO) return -23;
                if (vm->sp < 0) return -25;
                int v = (int)pop_safe(vm);
                hw_write_bo(idx, v);
                break;
            }

            /* New explicit write opcodes */
            case OP_WRITE_AO: {
                if (vm->pc >= vm->code_len) return -900;
                int ch = vm->code[vm->pc++];
                if (ch < 0 || ch >= MAX_AO) break;
                if (vm->sp < 0) break;
                float v = pop_safe(vm);
                hw_write_ao(ch, v);
                break;
            }
            case OP_WRITE_DO: {
                if (vm->pc >= vm->code_len) return -901;
                int ch = vm->code[vm->pc++];
                if (ch < 0 || ch >= MAX_DO) break;
                if (vm->sp < 0) break;
                float f = pop_safe(vm);
                int bit = (f > 0.5f) ? 1 : 0;
                hw_write_bo(ch, bit);
                break;
            }

            /* RAMP (parses params ONCE, uses persistent ramp_states) */
            case OP_RAMP: {
                /* We keep a single ramp instance per encountered OP_RAMP occurrence in code.
                   For simplicity we map the first OP_RAMP to ramp_states[0], second to [1], etc.
                   But to keep this example concise, we'll use ramp_states[0] (common case). */
                RampState *ramp = &ramp_states[0];

                /* parse inline params only if not yet initialized */
                if (!ramp->initialized && vm->pc < vm->code_len && vm->code[vm->pc] == OP_RAMP_PARAMS) {
                    vm->pc++; // skip OP_RAMP_PARAMS token (already checked)
                    if (vm->pc + 12 <= vm->code_len) {
                        uint32_t raw_rate = (uint32_t)vm->code[vm->pc] |
                                            ((uint32_t)vm->code[vm->pc+1] << 8) |
                                            ((uint32_t)vm->code[vm->pc+2] << 16) |
                                            ((uint32_t)vm->code[vm->pc+3] << 24);
                        uint32_t raw_min  = (uint32_t)vm->code[vm->pc+4] |
                                            ((uint32_t)vm->code[vm->pc+5] << 8) |
                                            ((uint32_t)vm->code[vm->pc+6] << 16) |
                                            ((uint32_t)vm->code[vm->pc+7] << 24);
                        uint32_t raw_max  = (uint32_t)vm->code[vm->pc+8] |
                                            ((uint32_t)vm->code[vm->pc+9] << 8) |
                                            ((uint32_t)vm->code[vm->pc+10] << 16) |
                                            ((uint32_t)vm->code[vm->pc+11] << 24);
                        memcpy(&ramp->ramp_rate, &raw_rate, sizeof(float));
                        memcpy(&ramp->min_val, &raw_min, sizeof(float));
                        memcpy(&ramp->max_val, &raw_max, sizeof(float));
                        ramp->current_value = ramp->min_val;
                        ramp->direction = 1;
                        ramp->last_time = get_system_time_ms();
                        ramp->initialized = 1;
                        vm->pc += 12;
                    }
                }

                if (!ramp->initialized) { result = push_safe(vm, 0.0f); break; }

                uint32_t now = get_system_time_ms();
                uint32_t elapsed_ms = now - ramp->last_time;
                if (elapsed_ms >= 1) {
                    float elapsed = (float)elapsed_ms / 1000.0f;
                    ramp->last_time = now;
                    ramp->current_value += ramp->direction * ramp->ramp_rate * elapsed;
                    if (ramp->current_value >= ramp->max_val) { ramp->current_value = ramp->max_val; ramp->direction = -1; }
                    else if (ramp->current_value <= ramp->min_val) { ramp->current_value = ramp->min_val; ramp->direction = 1; }
                }
                result = push_safe(vm, ramp->current_value);
                break;
            }

            case OP_RAMP_PARAMS: { // if encountered alone, skip params (consumed by OP_RAMP when first init)
                if (vm->pc + 12 <= vm->code_len) vm->pc += 12;
                break;
            }

            /* Integrator */
            case OP_INTEGRATOR: {
                if (vm->sp < 1) return -700;
                float input = pop_safe(vm);
                IntegratorState *it = &integrator_states[0];
                if (!it->initialized) { it->initialized = 1; it->integral = 0.0f; it->last_time = get_system_time_ms(); it->min = -1e12f; it->max = 1e12f; }
                uint32_t now = get_system_time_ms();
                float dt = ((float)(now - it->last_time)) / 1000.0f;
                if (dt < 0) dt = 0;
                it->last_time = now;
                it->integral += input * dt;
                if (it->integral < it->min) it->integral = it->min;
                if (it->integral > it->max) it->integral = it->max;
                result = push_safe(vm, it->integral);
                break;
            }
            case OP_INTEGRATOR_PARAMS: { if (vm->pc + 8 <= vm->code_len) vm->pc += 8; break; }

            /* Limiter */
            case OP_LIMITER: {
                if (vm->sp < 1) return -800;
                float inval = pop_safe(vm);
                float out = inval;
                if (out < limiter_min) out = limiter_min;
                if (out > limiter_max) out = limiter_max;
                result = push_safe(vm, out);
                break;
            }
            case OP_LIMITER_PARAMS: {
                if (vm->pc + 8 <= vm->code_len) {
                    uint32_t rmin = (uint32_t)vm->code[vm->pc] | ((uint32_t)vm->code[vm->pc+1]<<8) |
                                     ((uint32_t)vm->code[vm->pc+2]<<16) | ((uint32_t)vm->code[vm->pc+3]<<24);
                    uint32_t rmax = (uint32_t)vm->code[vm->pc+4] | ((uint32_t)vm->code[vm->pc+5]<<8) |
                                     ((uint32_t)vm->code[vm->pc+6]<<16) | ((uint32_t)vm->code[vm->pc+7]<<24);
                    memcpy(&limiter_min, &rmin, sizeof(float));
                    memcpy(&limiter_max, &rmax, sizeof(float));
                    vm->pc += 8;
                }
                break;
            }

            case OP_COMMENT: {
                if (vm->pc >= vm->code_len) break;
                int len = vm->code[vm->pc++];
                if (vm->pc + len <= vm->code_len) vm->pc += len;
                break;
            }

            case OP_NOOP: break;

            case OP_END: {
                vm->sp = -1;
                vm->diagnostics.execution_count++;
                vm->last_successful_execution = HAL_GetTick();
                return 0;
            }

            default: {
                vm->diagnostics.invalid_opcode_count++;
                return -99;
            }
        } /* switch */

        if (result != 0) {
            return result;
        }
    } /* while */

    vm->diagnostics.execution_count++;
    vm->last_successful_execution = HAL_GetTick();
    return 0;
}

/* ---------- PROCESS VALIDATED FRAME and RUN ONE INITIAL CYCLE ---------- */
EXPORT int process_validated_frame_and_run(void) {
    if (!VM_FrameReady) return -1;
    if (!persistent_vm) {
        persistent_vm = vm_create();
        if (!persistent_vm) return -2;
    }

    int rc = vm_load_validated_frame(persistent_vm);
    if (rc < 0) return -3;

    /* Run one cycle to initialize persistent states and produce immediate outputs */
    persistent_vm->pc = 0;
    persistent_vm->sp = -1;
    int res = vm_execute(persistent_vm);

    /* Mark frame consumed */
    VM_FrameReady = 0;
    last_response = (uint8_t)'Y';
    return res;
}

/* ---------- vm_run_cycle: run the loaded program repeatedly (call this from Python) ---------- */
EXPORT int vm_run_cycle(void) {
    if (!persistent_vm) return -1;
    /* Reset execution pointers (clear stack), but keep persistent op-state (ramp_states, pid_states...) */
    persistent_vm->pc = 0;
    persistent_vm->sp = -1;
    int r = vm_execute(persistent_vm);
    return r;
}

/* ---------- vm_unload ---------- */
EXPORT void vm_unload(void) {
    if (persistent_vm) {
        vm_destroy(persistent_vm);
        persistent_vm = NULL;
    }
}

/* ---------- sim_init_defaults ---------- */
EXPORT void sim_init_defaults(void) {
    memset(Holding_Registers, 0, sizeof(Holding_Registers));
    memset(AI_arr, 0, sizeof(AI_arr));
    memset(AO_arr, 0, sizeof(AO_arr));
    memset(DI_arr, 0, sizeof(DI_arr));
    memset(DO_arr, 0, sizeof(DO_arr));
    memset(Coils, 0, sizeof(Coils));
    memset(DiscreteInputs, 0, sizeof(DiscreteInputs));
    memset(&leadlag_states, 0, sizeof(leadlag_states));
    memset(&ramp_states, 0, sizeof(ramp_states));
    memset(&integrator_states, 0, sizeof(integrator_states));
    memset(&pid_states, 0, sizeof(pid_states));
    sim_reset();
}

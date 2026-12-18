#include "cpu_common.h"
/*
 * Y86-64 顺序执行模拟器的六个阶段。
 * 每个阶段通过 CPU 结构体中的暂存值传递当前指令的数据。
 */
void fetch(CPU *cpu)
{
    uint64_t byte0 = read_mem(cpu, cpu->pc, 1);
    if (cpu->stat != AOK) return;
    cpu->icode = (int)(byte0 >> 4);
    cpu->ifun = (int)(byte0 & 15);
    /* 非法操作码：立即停机，不读取后续字节。 */
    if (cpu->icode > I_POPQ) {
        cpu->stat = INS;
        return;
    }
    /* halt：停机，PC 不更新。 */
    if (cpu->icode == I_HALT) {
        cpu->valP = cpu->pc;
        cpu->stat = HLT;
        return;
    }
    int need_regs = (cpu->icode == I_RRMOVQ ||
                     cpu->icode == I_IRMOVQ ||
                     cpu->icode == I_RMMOVQ ||
                     cpu->icode == I_MRMOVQ ||
                     cpu->icode == I_ALU ||
                     cpu->icode == I_PUSHQ ||
                     cpu->icode == I_POPQ);
    int need_valC = (cpu->icode == I_IRMOVQ ||
                     cpu->icode == I_RMMOVQ ||
                     cpu->icode == I_MRMOVQ ||
                     cpu->icode == I_JMP ||
                     cpu->icode == I_CALL);
    cpu->rA = RNONE;
    cpu->rB = RNONE;
    cpu->valC = 0;
    uint64_t cur = cpu->pc + 1;
    if (need_regs) {
        uint64_t rb = read_mem(cpu, cur, 1);
        if (cpu->stat != AOK) return;
        cpu->rA = (int)((rb >> 4) & 0xF);
        cpu->rB = (int)(rb & 0xF);
        cur++;
    }
    if (need_valC) {
        cpu->valC = read_mem(cpu, cur, 8);
        if (cpu->stat != AOK) return;
        cur += 8;
    }
    cpu->valP = cur;
}
void decode(CPU *cpu)
{
    int srcA = RNONE;
    int srcB = RNONE;
    switch (cpu->icode) {
    case I_RRMOVQ:
        srcA = cpu->rA;
        break;
    case I_RMMOVQ:
        srcA = cpu->rA;
        srcB = cpu->rB;
        break;
    case I_MRMOVQ:
        srcB = cpu->rB;
        break;
    case I_ALU:
        srcA = cpu->rA;
        srcB = cpu->rB;
        break;
    case I_CALL:
        srcB = RSP;
        break;
    case I_RET:
        srcA = RSP;
        srcB = RSP;
        break;
    case I_PUSHQ:
        srcA = cpu->rA;
        srcB = RSP;
        break;
    case I_POPQ:
        srcA = RSP;
        srcB = RSP;
        break;
    default:
        break;
    }
    cpu->valA = (srcA == RNONE) ? 0 : cpu->reg[srcA];
    cpu->valB = (srcB == RNONE) ? 0 : cpu->reg[srcB];
}
void execute(CPU *cpu)
{
    cpu->valE = 0;
    cpu->cnd = 0;
    switch (cpu->icode) {
    case I_IRMOVQ:
        cpu->valE = cpu->valC;
        break;
    case I_RRMOVQ:
        cpu->valE = cpu->valA;
        cpu->cnd = check_cond(cpu, cpu->ifun);
        break;
    case I_RMMOVQ:
    case I_MRMOVQ:
        cpu->valE = cpu->valB + cpu->valC;
        break;
    case I_CALL:
    case I_PUSHQ:
        cpu->valE = cpu->valB - 8;
        break;
    case I_RET:
    case I_POPQ:
        cpu->valE = cpu->valA + 8;
        break;
    case I_ALU:
        if (cpu->ifun == 0) {
            cpu->valE = cpu->valB + cpu->valA;
        } else if (cpu->ifun == 1) {
            cpu->valE = cpu->valB - cpu->valA;
        } else if (cpu->ifun == 2) {
            cpu->valE = cpu->valB & cpu->valA;
        } else if (cpu->ifun == 3) {
            cpu->valE = cpu->valB ^ cpu->valA;
        } else {
            cpu->valE = 0;
        }
        cpu->zf = (cpu->valE == 0);
        cpu->sf = ((int64_t)cpu->valE < 0);
        if (cpu->ifun == 0) {
            cpu->of = (((int64_t)cpu->valA < 0) == ((int64_t)cpu->valB < 0)) &&
                      (((int64_t)cpu->valE < 0) != ((int64_t)cpu->valA < 0));
        } else if (cpu->ifun == 1) {
            cpu->of = (((int64_t)cpu->valA < 0) != ((int64_t)cpu->valB < 0)) &&
                      (((int64_t)cpu->valE < 0) != ((int64_t)cpu->valB < 0));
        } else {
            cpu->of = 0;
        }
        break;
    case I_JMP:
        cpu->cnd = check_cond(cpu, cpu->ifun);
        break;
    default:
        break;
    }
}
void memory_stage(CPU *cpu)
{
    cpu->valM = 0;
    uint64_t addr = 0;
    uint64_t wdata = 0;
    int do_read = 0;
    int do_write = 0;
    switch (cpu->icode) {
    case I_RMMOVQ:
        addr = cpu->valE;
        wdata = cpu->valA;
        do_write = 1;
        break;
    case I_MRMOVQ:
        addr = cpu->valE;
        do_read = 1;
        break;
    case I_PUSHQ:
        addr = cpu->valE;
        wdata = cpu->valA;
        do_write = 1;
        break;
    case I_CALL:
        addr = cpu->valE;
        wdata = cpu->valP;
        do_write = 1;
        break;
    case I_POPQ:
    case I_RET:
        addr = cpu->valA;
        do_read = 1;
        break;
    default:
        break;
    }
    if (do_read) {
        cpu->valM = read_mem(cpu, addr, 8);
    }
    if (do_write) {
        write_mem(cpu, addr, 8, wdata);
    }
}
void write_back(CPU *cpu)
{
    int dstE = RNONE;
    int dstM = RNONE;
    switch (cpu->icode) {
    case I_RRMOVQ:
        if (cpu->cnd) {
            dstE = cpu->rB;
        }
        break;
    case I_IRMOVQ:
    case I_ALU:
        dstE = cpu->rB;
        break;
    case I_MRMOVQ:
        dstM = cpu->rA;
        break;
    case I_CALL:
    case I_RET:
    case I_PUSHQ:
        dstE = RSP;
        break;
    case I_POPQ:
        dstE = RSP;
        dstM = cpu->rA;
        break;
    default:
        break;
    }
    /* 先写 E 再写 M：popq %rsp 时，内存读出的 valM 覆盖新栈指针。 */
    if (dstE != RNONE) {
        cpu->reg[dstE] = cpu->valE;
    }
    if (dstM != RNONE) {
        cpu->reg[dstM] = cpu->valM;
    }
}
void update_pc(CPU *cpu)
{
    if (cpu->stat != AOK) {
        return;
    }
    if (cpu->icode == I_JMP && cpu->cnd) {
        cpu->pc = cpu->valC;
    } else if (cpu->icode == I_CALL) {
        cpu->pc = cpu->valC;
    } else if (cpu->icode == I_RET) {
        cpu->pc = cpu->valM;
    } else {
        cpu->pc = cpu->valP;
    }
}

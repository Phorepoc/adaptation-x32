// Copyright The Phorepoc Authors
// SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later

/* x64s_ncutils.cpp -- Phorepoc amd64 SMP arch backend: the low-level, per-CPU
 * NKern CPU primitives the arch-neutral nkernSMP core references. The SMP
 * analogue of nkernsmp/x86/ncutils.cpp + ncutilf.cpp. Pure CPU ops + the
 * per-CPU lookup (APIC ID -> TSubScheduler); the scheduler-entangled entry
 * points (Lock/Unlock/Reschedule) live in x64s_ncsched.cpp.
 */
#include <e32def.h>
#include <nkern.h>
#include <nk_priv.h>

#define X64_RFLAGS_IF  0x200

/* LAPIC MMIO register accessor. The base 0xFEE00000 is ABOVE the 2 GiB small-code-
 * model limit, so a plain absolute deref of the constant compiles to a broken
 * addressing form that reads the wrong location (returns 0). Force the address
 * through a register with an opaque asm so GCC materialises the full 64-bit value
 * (movabs) instead of folding it into a small-model absolute memory operand. */
static volatile TUint8* gLapic = (volatile TUint8*)0xFEE00000ULL;   // byte base

/* LAPIC registers MUST be accessed as 32-bit MMIO. A plain C deref of a TUint32*
 * can compile to a 64-bit load here (which QEMU's LAPIC returns 0 for), so force an
 * explicit movl. */
static inline TUint32 lapic_rd(TUint32 aOff)
    {
    volatile TUint8* p = gLapic + aOff;
    TUint32 v;
    __asm__ __volatile__("movl (%1), %k0" : "=r"(v) : "r"(p) : "memory");
    return v;
    }

/* Read the local APIC ID (LAPIC register 0x20, bits 31:24). */
static inline TUint32 lapic_id()
    {
    return lapic_rd(0x20) >> 24;
    }

/* rdtsc as the timestamp source. */
static inline TUint64 rdtsc()
    {
    TUint32 lo, hi;
    __asm__ __volatile__("rdtsc" : "=a"(lo), "=d"(hi));
    return ((TUint64)hi << 32) | lo;
    }

extern "C" {

/* mem ops normally supplied by common/x86 .cia */
// weak: a nanokernel-only image uses this; the full kernel (ekern) supplies the real one
__attribute__((weak)) EXPORT_C TAny* memclr(TAny* aTrg, unsigned int aLength)
    {
    void* d = aTrg;
    __asm__ __volatile__("rep stosb" : "+D"(d), "+c"(aLength) : "a"(0) : "memory");
    return aTrg;
    }

// weak: a nanokernel-only image uses this; the full kernel (ekern) supplies the real one
__attribute__((weak)) EXPORT_C TAny* memset(TAny* aTrg, TInt aValue, unsigned int aLength)
    {
    void* d = aTrg;
    __asm__ __volatile__("rep stosb" : "+D"(d), "+c"(aLength) : "a"(aValue) : "memory");
    return aTrg;
    }

} // extern "C"

/* --- NKern interrupt control (token = saved IF) ----------------------------- */
EXPORT_C TInt NKern::DisableAllInterrupts()
    {
    TUint64 flags;
    __asm__ __volatile__("pushfq\n\t pop %0\n\t cli" : "=r"(flags) : : "memory", "cc");
    return (TInt)(flags & X64_RFLAGS_IF);
    }

EXPORT_C void NKern::EnableAllInterrupts()
    {
    __asm__ __volatile__("sti" : : : "memory", "cc");
    }

EXPORT_C void NKern::RestoreInterrupts(TInt aRestoreData)
    {
    if (aRestoreData & X64_RFLAGS_IF)
        __asm__ __volatile__("sti" : : : "memory", "cc");
    else
        __asm__ __volatile__("cli" : : : "memory", "cc");
    }

/* --- Per-CPU identity ------------------------------------------------------- */
/* Which CPU is this? The IA-32 port read it from the TSS selector (STR); this one read the local
 * APIC ID register -- an MMIO read that a hypervisor without a virtualised APIC must EMULATE: under
 * VirtualBox on Hyper-V (NEM) one read measured ~27700 cycles against 173 for STR (X4.23), and the
 * nanokernel asks on nearly every call. So: once the kernel image gives each CPU its own TSS
 * (xk_entry.cpp: selector X64_TssSelBase + 16*cpu), STR answers; before that (early boot, an AP
 * before its LTR: TR = 0), and in the nanokernel demo, the local APIC does. */
TUint16 X64_TssSelBase;

static inline TSubScheduler* SubSchedulerFromTr()
    {
    TUint16 sel;
    __asm__ __volatile__("str %0" : "=r"(sel));
    TUint16 base = X64_TssSelBase;
    if (!base || sel < base)
        return 0;
    return &TheSubSchedulers[(sel - base) >> 4];
    }

/* The current CPU number. */
EXPORT_C TInt NKern::CurrentCpu()
    {
    TSubScheduler* ss = SubSchedulerFromTr();
    if (!ss)
        ss = SubSchedulerLookupTable[lapic_id() & 0xff];
    return ss ? (TInt)ss->iCpuNum : 0;
    }

/* Current subscheduler for this CPU (used by CurrentThread etc.). */
TSubScheduler& SubScheduler()
    {
    TSubScheduler* ss = SubSchedulerFromTr();
    return ss ? *ss : *SubSchedulerLookupTable[lapic_id() & 0xff];
    }

/* --- Timestamp / frequencies ------------------------------------------------ */
EXPORT_C TUint64 NKern::Timestamp()
    {
    return rdtsc();
    }

extern "C" TUint64 ktsc_hz();   /* kmain_smp.c -- PIT-calibrated TSC frequency (0 until set) */

EXPORT_C TUint32 NKern::TimestampFrequency()
    {
    /* The real, PIT-calibrated TSC frequency (NKern::Timestamp() is rdtsc()), so the
     * scheduler's per-thread CPU-time accounting reads in true wall-clock units. Falls
     * back to a nominal 1 GHz if queried before the BSP calibration has run. */
    TUint64 hz = ktsc_hz();
    return hz ? (TUint32)hz : 1000000000u;
    }

EXPORT_C TUint32 NKern::CpuTimeMeasFreq()
    {
    return NKern::TimestampFrequency();
    }

/* --- Idle ------------------------------------------------------------------- */
/* The idle protocol, as the 2010 nkernsmp NKern::DoIdle (until 2026-12-01 a bare "sti; hlt": no CPU was ever marked
 * idle, so idle DFCs never ran and a board idle handler was never called). The 2010 x86 version marks the CPU busy
 * again in its IRQ entry (vectors.cia "lock or iCpusNotIdle"), and so does this port (X64_Trap); the mark after the wake,
 * as in the 2010 ARM version (nkernsmp/arm/ncutils.cpp), stays for a wake without an interrupt (halt polling).
 * No core retirement: the 2010 x86 kernel has none either. Entered and left with interrupts on. */
extern "C" SCpuIdleHandler CpuIdleHandler;			/* x64s_ncsched.cpp */
extern "C" void X64_IdleTickStop(TInt aCpu, TUint32 aOthersNotIdle);		/* xk_irq.cpp */
extern "C" void X64_IdleTickStart(TInt aCpu);
extern "C" void X64_IdleKickCpu0();

EXPORT_C SCpuIdleHandler* NKern::CpuIdleHandler()
    {
    return &::CpuIdleHandler;
    }

/* Halt polling, only under a hypervisor (as Linux' haltpoll cpuidle governor in its guests). Waking a halted virtual cpu
 * costs about 0.2 ms in the sender (every local-APIC access traps) and 0.1 ms until it runs, and a message between a client
 * and a server on two cpus needs that twice. Measured in VirtualBox: a font server request took 24 us with 2 cpus (client
 * and server mostly on one) and 231 us with 4, a screen transition with its 2000 requests seconds instead of 0.5 s. So an
 * idle cpu first looks for a wake-up itself, and a sender then only stores (send_resched_ipi). The window adapts: it opens
 * while the idle periods are shorter than KShortIdleUs (a round trip by IPI is about 0.35 ms), and halves down to nothing
 * when they are longer, so a cpu that really sleeps does not poll. */
struct SHaltPoll
    {
    volatile TUint32 iState;            /* 0 = not polling, 1 = polling in the idle loop, 2 = kicked while polling */
    TUint32 iUs;                        /* the window */
    TUint64 iIdleSince;                 /* TSC when the idle loop was entered, 0 = not idle */
    } __attribute__((aligned(64)));
static SHaltPoll HaltPolls[KMaxCpus];
extern "C" { TUint32 X64_HaltPollTscPerUs; }        /* xk_irq.cpp, at the timer calibration; 0 = no halt polling */
const TUint32 KShortIdleUs = 1000;
const TUint32 KPollMaxUs = 400;
const TUint32 KPollStartUs = 100;

/* any cpu (send_resched_ipi): ETrue = aCpu was polling and is woken. "2" already there: its owner has not looked yet and
 * will see this wake-up too, the thread was made ready before this read. */
extern "C" TBool X64_HaltPollKick(TInt aCpu)
    {
    TUint32 s = 1;
    return __atomic_compare_exchange_n(&HaltPolls[aCpu].iState, &s, 2, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST) || s == 2;
    }

/* interrupt entry of aCpu, interrupts off: ends the idle period, and its polling (from here on a wake-up has to be an IPI
 * again). ETrue = it had been kicked. */
extern "C" TBool X64_HaltPollEnd(TInt aCpu)
    {
    SHaltPoll& p = HaltPolls[aCpu];
    if (!p.iIdleSince)
        return EFalse;
    const TUint64 idle = rdtsc() - p.iIdleSince;
    p.iIdleSince = 0;
    if (idle > (TUint64)KShortIdleUs * X64_HaltPollTscPerUs)
        p.iUs = p.iUs > KPollStartUs ? p.iUs / 2 : 0;
    else if (idle > (TUint64)p.iUs * X64_HaltPollTscPerUs)
        p.iUs = !p.iUs ? KPollStartUs : p.iUs * 2 < KPollMaxUs ? p.iUs * 2 : KPollMaxUs;
    return __atomic_exchange_n(&p.iState, 0, __ATOMIC_SEQ_CST) == 2;
    }

/* NKIdle, interrupts off on entry and exit. ETrue = woken, do not halt */
static TBool HaltPoll(TInt aCpu)
    {
    if (!X64_HaltPollTscPerUs)
        return EFalse;
    SHaltPoll& p = HaltPolls[aCpu];
    p.iIdleSince = rdtsc() | 1;
    if (!p.iUs)
        return EFalse;
    const TUint64 end = p.iIdleSince + (TUint64)p.iUs * X64_HaltPollTscPerUs;
    __atomic_store_n(&p.iState, 1, __ATOMIC_SEQ_CST);
    __asm__ __volatile__("sti");
    while (p.iState == 1 && rdtsc() < end)
        __asm__ __volatile__("pause");
    __asm__ __volatile__("cli");
    TUint32 s = 1;
    if (__atomic_compare_exchange_n(&p.iState, &s, 0, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST))
        return EFalse;                  /* nothing came: halt */
    if (s == 2)                         /* the reschedule IPI that was not sent, on the same path (X64_Trap) */
        __asm__ __volatile__("sti; int %0; cli" : : "i"(RESCHED_IPI_VECTOR) : "memory", "cc");
    return ETrue;                       /* 0: an interrupt was taken here */
    }

/* the board's idle handler, else halt until an interrupt (sti's one-instruction shadow: no wake-up is lost between
   the sti and the hlt); left with interrupts off, as the ARM NKIdle. The postamble stage never sleeps. */
extern "C" void NKIdle(TUint32 aStage)
    {
    SCpuIdleHandler* cih = &::CpuIdleHandler;
    if (cih->iHandler)
        (*cih->iHandler)(cih->iPtr, aStage, SubScheduler().iUncached);
    else if (!(aStage & SCpuIdleHandler::EPostamble))
        {   /* an AP sleeps with its local-APIC timer stopped; cpu 0, with every CPU idle, until its next timer is due
               (xk_irq.cpp X64_IdleTickStop: aStage = the other CPUs not idle) */
        const TInt cpu = SubScheduler().iCpuNum;
        if (!HaltPoll(cpu))
            {
            X64_IdleTickStop(cpu, aStage);
            __asm__ __volatile__("sti; hlt; cli" : : : "memory");
            X64_IdleTickStart(cpu);
            }
        }
    }

void NKern::DoIdle()
    {
    TScheduler& s = TheScheduler;
    TSubScheduler& ss = SubScheduler();	// OK since idle thread is locked to CPU
    TUint32 m = ss.iCpuMask;

    s.iIdleSpinLock.LockIrq();	// don't allow any more idle DFCs for now
    TUint32 orig_cpus_not_idle = __e32_atomic_and_ord32(&s.iCpusNotIdle, ~m);
    if (orig_cpus_not_idle == m)
        {
        // all CPUs idle
        if (!s.iIdleDfcs.IsEmpty())
            {
            __e32_atomic_ior_ord32(&s.iCpusNotIdle, m);		// we aren't idle after all
            s.iIdleGeneration ^= 1;
            ++s.iIdleGenerationCount;
            s.iIdleSpillCpu = (TUint8)ss.iCpuNum;
            ss.iDfcs.MoveFrom(&s.iIdleDfcs);
            ss.iDfcPendingFlag = 1;
            s.iIdleSpinLock.UnlockIrq();
            NKern::Lock();
            NKern::Unlock();	// process idle DFCs here
            return;
            }
        }
    if (ss.iCurrentThread->iSavedSP)
        {
        // rescheduled between entry to NKern::Idle() and here
        // go round again to see if any more threads to pull from other CPUs
        __e32_atomic_ior_ord32(&s.iCpusNotIdle, m);	// we aren't idle after all
        s.iIdleSpinLock.UnlockIrq();
        return;
        }
    TUint32 arg = orig_cpus_not_idle & ~m;
    if (arg == 0)
        s.AllCpusIdle();
    s.iIdleSpinLock.UnlockOnly();	// leave interrupts disabled

    NKIdle(arg);

    // interrupts have not been reenabled
    s.iIdleSpinLock.LockOnly();
    TUint32 ci = __e32_atomic_ior_ord32(&s.iCpusNotIdle, m);
    if (ss.iCpuNum != 0)
        X64_IdleKickCpu0();     /* xk_irq.cpp: cpu 0 may be asleep with the timer queue standing */
    if (::CpuIdleHandler.iPostambleRequired)
        {
        ::CpuIdleHandler.iPostambleRequired = FALSE;
        NKIdle(ci|m|SCpuIdleHandler::EPostamble);
        }
    if (ci == 0)
        s.FirstBackFromIdle();
    s.iIdleSpinLock.UnlockIrq();	// reenables interrupts
    }

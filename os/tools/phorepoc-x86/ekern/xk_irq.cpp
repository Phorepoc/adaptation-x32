// Portions Copyright (c) Nokia Corporation and/or its subsidiary(-ies)
// Copyright The Phorepoc Authors
// SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later

// xk_irq.cpp -- Phorepoc amd64/x32 kernel image: interrupt entry/exit and the system tick.
// amd64 sibling of the interrupt half of nkernsmp/x86/vectors.cia + the IA-32 variant's timer:
//   - X64_Trap(frame): every IDT vector lands here (xk_vectors.S). CPU exceptions -> the early-trap
//     reporter for now (X64_TODO: Exc::Dispatch); interrupts are counted/nested the way the
//     nanokernel expects (TSubSchedulerX::iIrqNestCount / iIrqCount), dispatched, and on the way
//     OUT of the outermost interrupt a needed reschedule is taken if the kernel is unlocked --
//     that is what makes the kernel preemptive.
//   - the tick: this CPU's local-APIC timer, PIT-calibrated to MsTickPeriod (1 ms), drives the real
//     NTimerQ::Tick() and ages the running thread's timeslice (iTime is in these ticks:
//     NKern::TimesliceTicks with iTimerMax = 1000/s, see xk_entry.cpp TheVib).

#include <x86_mem.h>
#include <assp.h>			// Interrupt::AddTimingEntropy
#include "xk_interrupt.h"
#include "xk_board.h"

extern "C" TSubScheduler& SubScheduler();					// x64s_ncutils.cpp
extern "C" void generic_ipi_isr(TSubScheduler* aS);			// nkernsmp/nkern.cpp
extern "C" void run_event_handlers(TSubScheduler* aS);		// nkernsmp/nk_irq.cpp

struct SX64TrapFrame;
extern "C" void X64_EarlyTrap(SX64TrapFrame* aFrame);		// xk_entry.cpp (does not return)

struct SX64TrapFrame
	{
	TUint64 iR15, iR14, iR13, iR12, iR11, iR10, iR9, iR8, iRdi, iRsi, iRbp, iRbx, iRdx, iRcx, iRax;
	TUint64 iVector, iError, iRip, iCs, iRflags, iRsp, iSs;
	};

const TUint KVecTimer		= 0x40;		// local-APIC timer (system tick + timeslice)
const TUint KVecSpurious	= 0xFF;		// local-APIC spurious: no EOI

static inline TUint32 LapicRd(TUint aReg)				{ return *(volatile TUint32*)(0xFEE00000u+aReg); }
static inline void LapicWr(TUint aReg, TUint32 aVal)	{ *(volatile TUint32*)(0xFEE00000u+aReg) = aVal; }
static inline void outb(TUint16 aPort, TUint8 aVal)
	{ __asm__ __volatile__("out dx, al" : : "d"(aPort), "a"(aVal)); }
static inline TUint8 inb(TUint16 aPort)
	{ TUint8 v; __asm__ __volatile__("in al, dx" : "=a"(v) : "d"(aPort)); return v; }

extern "C" void send_resched_ipis(TUint32 aMask);			// x64s_ncsched.cpp
extern "C" TBool X64_HaltPollEnd(TInt aCpu);				// x64s_ncutils.cpp
extern "C" TUint32 X64_HaltPollTscPerUs;
static inline TUint64 Rdtsc()
	{ TUint32 lo, hi; __asm__ __volatile__("rdtsc" : "=a"(lo), "=d"(hi)); return (TUint64)hi<<32 | lo; }
extern TUint32 X64_TscPerMs;
static TUint32 LapicCountsPerMs;
static volatile TUint64 Tick0Tsc;		// the TSC at cpu 0's last system tick (the stale-tick rescue, X64_Trap)

volatile TUint32 X64_TickCount;			// diagnostics: system ticks taken on the boot CPU
static volatile TBool TimerQReady;		// set by the variant's Init3: NTimerQ may be ticked from now on
#ifdef XK_HEADLESS
volatile TUint32 X64_GsiCount[KX64MaxGsi];		// interrupts taken per IOAPIC pin (xk_phmon.cpp: the monitor's "irq")
#endif
volatile TUint32 X64_IpiCount[2];		// diagnostics: reschedule / generic IPIs TAKEN (all CPUs)
TBool X64_DebugNmi = XK_DEBUG_NMI;		// make_ekern.sh NMI=1: the SMP watchdog NMIs a stuck cpu

// SMP watchdog (debug aid, bounded: fires once per victim). Every CPU counts its own ticks and, from
// its tick, watches its neighbour's counter: a CPU whose tick has not moved for 3 s is stuck with
// interrupts off (a spin lock that never comes free, a lost IPI handshake...). Say what is known and,
// when built NMI=1 (make_ekern.sh), NMI it so the early-trap reporter prints WHERE -- that halts the
// machine, so it is opt-in.
static volatile TUint32 CpuTicks[KMaxCpus];
// An idle AP stops its local-APIC timer (NKIdle, x64s_ncutils.cpp): its tick only ages the running thread's timeslice
// and feeds this watchdog, and an idle CPU has neither to do; IPIs and device interrupts still wake it. Without this
// every vCPU took 1000 timer exits a second while idle (VirtualBox: ~15 % of a host core per idle vCPU). Cpu 0 keeps
// its tick: it drives NTimerQ.
static volatile TUint8 ApTickStopped[KMaxCpus];
// Cpu 0 with every CPU idle sleeps until its next nanokernel timer is due (NTimerQ::IdleTime, at most KMaxIdleMs) on a
// one-shot local-APIC timer. The first interrupt on cpu 0 after that (the one-shot, an IPI, a device) runs the skipped
// ticks through SystemTick in interrupt context, before any reschedule, and puts the periodic tick back
// (X64_Cpu0WakeTicks). Time is measured in the local-APIC timer's own counts, NOT the TSC: in VirtualBox the TSC does
// not advance with a halted vCPU (2026-12-11 probe: 13 ms by the timer, 1 ms by the TSC). The part of a period left
// over is carried (Cpu0Carry), so the tick count does not drift. Cpu0Tickless keeps the stale-tick rescue out of the way.
static volatile TBool Cpu0Tickless;
static TUint32 Cpu0Phase;		// counts since the last tick run, at the sleep
static TUint32 Cpu0SleepCounts;	// the one-shot's initial count
static TUint32 Cpu0Carry;		// counts past the last tick run (the periodic restart's phase offset)
static void Cpu0WakeTicks(TSubScheduler& aSS, TBool aExpired);
extern "C" void X64_IdleKickCpu0();
extern "C" void X64_IdleTickStart(TInt aCpu);
const TInt KMaxIdleMs = 100;
// ... and with an ACPI PM timer (xboot.cpp: the KX64SuperPm1Evt word's top byte) the sleep is measured on it instead: VirtualBox delivers the
// local-APIC timer late across a halt AND its count lags, so a sleep counted in timer counts lost ~11 % of real time
// (2026-12-11, heartbeats vs the host clock). The PM timer runs from the host clock. Units: PM counts x 1000, so one
// 1 ms tick = KPmHz; Cpu0CarryPm carries what is left past the last tick boundary.
const TUint64 KPmHz = 3579545;
static TUint16 PmTmrPort;				// 0 = none: the local-APIC count measures the sleep
static TUint32 PmTmrMask;				// 24- or 32-bit counter
static TBool PmTmrLooked;
static TUint32 Cpu0PmStart;
static TUint64 Cpu0PhasePm, Cpu0CarryPm;
static TBool SwallowTimerIrq;			// PM mode: a sleep-timer interrupt still pending at a wake by another interrupt (counted)
static inline TUint32 PmTmrRead()		{ TUint32 v; asm volatile("in eax, dx" : "=a"(v) : "d"(PmTmrPort)); return v & PmTmrMask; }
static void PmTmrLook()					// once: is there an ACPI PM timer
	{
	if (PmTmrLooked)
		return;
	PmTmrLooked = ETrue;
	const TUint32 w = (TUint32)Kern::SuperPage().iReserved[KX64SuperPm1Evt];
	if (const TUint32 off = (w >> KX64PmTmrOffShift) & KX64PmTmrOffMask)
		{ PmTmrPort = (TUint16)((w & 0xFFFF) + off); PmTmrMask = (w & KX64PmTmr32) ? 0xFFFFFFFFu : 0x00FFFFFFu; }
	}
// The ticks counted while cpu 0 works follow the PM timer too. The local-APIC period comes from one 10 ms measurement at the start and,
// under VirtualBox, the counter itself lags: the clock of a busy system lost 2.3 % (1.4 s a minute, 2026-12-27). Every KPmSyncTicks
// ticks what the PM timer says is compared with the ticks run since the last time, sleeps included: missing ones run now, too many are
// taken off again, every second tick (the clock goes at half speed for that long, it does not stand).
const TUint32 KPmSyncTicks = 128;
const TInt KPmSyncMaxSkip = 2000;		// ... with a 32-bit timer; a 24-bit one wraps after 4.7 s, so in a longer stall it says too little:
const TInt KPmSyncMaxSkip24 = 100;		// more ticks too many than this = start again from here
static TBool PmSyncOn;
static TUint32 PmSyncLast, PmSyncTicks;	// PmSyncTicks: also counts a tick taken off, it had its time earlier
static TInt PmSyncSkip;					// ticks still to be taken off
static TUint64 PmSyncAcc;				// PM counts x 1000 not yet turned into ticks
static void SmpWatchdog(TSubScheduler& aSS)
	{
	static TUint32 lastSeen[KMaxCpus], stalled[KMaxCpus], fired[KMaxCpus];
	const TInt me = aSS.iCpuNum;
	++CpuTicks[me];
	const TInt ncpus = TheScheduler.iNumCpus;
	if (ncpus < 2 || !TimerQReady)
		return;
	const TInt v = (me+1) % ncpus;				// my neighbour
	if (ApTickStopped[v])						// asleep in NKIdle with its timer stopped: not stuck
		{ lastSeen[me] = CpuTicks[v]; stalled[me] = 0; return; }
	if (CpuTicks[v] != lastSeen[me])
		{ lastSeen[me] = CpuTicks[v]; stalled[me] = 0; return; }
	if (fired[v] || ++stalled[me] < 3000)
		return;
	fired[v] = 1;
	TSubScheduler& s = TheSubSchedulers[v];
	Kern::Printf("[smp] WATCHDOG: cpu %d tick stuck at %d; kernlock %d irqnest %d resched %d dfc %d thread %08x IPIs taken: resched %d generic %d",
					v, CpuTicks[v], s.iKernLockCount, s.iSSX.iIrqNestCount, s.iRescheduleNeededFlag, s.iDfcPendingFlag, s.iCurrentThread,
					X64_IpiCount[0], X64_IpiCount[1]);
	if (X64_DebugNmi)
		{
		LapicWr(0x310, s.iSSX.iAPICID<<24);
		LapicWr(0x300, 0x00004400);				// NMI
		}
	}

void X64SerialTick();				// xk_serial.cpp
static void SystemTick(TSubScheduler& aSS)
	{
	if (aSS.iCpuNum == 0)
		{
		Tick0Tsc = Rdtsc();
		++X64_TickCount;
		X64SerialTick();
		++PmSyncTicks;
#ifndef XK_HEADLESS		// (the serial line is the monitor's)
		// bounded heartbeat so the tick is observable on the serial log: once a second for 5 s, then
		// every 10 s up to 60 lines -- "current nanothread" says busy vs idle on a long boot (X4.27)
		static TUint32 shown = 0, next = 1000;
		if (shown < 65 && X64_TickCount == next)
			{
			++shown;
			next += shown < 5 ? 1000 : 10000;
			Kern::Printf("[ekern] heartbeat: %d system ticks, NKern::TickCount()=%d, current nanothread %08x",
							X64_TickCount, NKern::TickCount(), aSS.iCurrentThread);
			}
#endif
		}
	SmpWatchdog(aSS);
	if (aSS.iCpuNum == 0 && TimerQReady)
		TheTimerQ.Tick();					// the nanokernel millisecond tick (may queue the timer DFC)
	NThreadBase* t = aSS.iCurrentThread;
	if (t && t->iTime > 0 && --t->iTime == 0)
		aSS.iRescheduleNeededFlag = TRUE;	// timeslice used up: round-robin at this priority
	}

static void PmSync(TSubScheduler& aSS)	// cpu 0, in its timer interrupt
	{
	if (!TimerQReady || (PmSyncOn && PmSyncTicks < KPmSyncTicks))
		return;
	PmTmrLook();
	if (!PmTmrPort)
		return;
	const TUint32 now = PmTmrRead();
	if (!PmSyncOn)
		{ PmSyncOn = ETrue; PmSyncLast = now; PmSyncTicks = 0; return; }
	PmSyncAcc += (TUint64)((now - PmSyncLast) & PmTmrMask) * 1000;
	PmSyncLast = now;
	const TUint32 due = (TUint32)(PmSyncAcc / KPmHz);
	PmSyncAcc %= KPmHz;
	const TInt missing = (TInt)(due - PmSyncTicks) - PmSyncSkip;
	PmSyncSkip = 0;
	if (missing > 0)
		for (TInt i = 0; i < missing && i < 1000; ++i)
			SystemTick(aSS);
	else if (missing >= -(PmTmrMask == 0xFFFFFFFFu ? KPmSyncMaxSkip : KPmSyncMaxSkip24))
		PmSyncSkip = -missing;
	PmSyncTicks = 0;
	}

// CPU exception -> the kernel's own handler, Exc::Dispatch (kernel/x86/ckernel.cpp): magic handler,
// the thread's TExcTrap (XTRAP -- longjmps out of here and never returns), user-side exception
// delivery, or panic the thread / fault the system. The register record is the IA-32 TX86ExcInfo
// (include/kernel/x86/x86.h): under x32 every ADDRESS fits its 32-bit fields; general registers are
// passed as their low halves. X64_TODO: a 64-bit record for the debugger / user-side handlers.
// Anything that cannot be a thread-context fault (boot, inside an ISR, kernel locked, NMI/#DF/#MC)
// stays with the loud early-trap reporter.
// User-side exception delivery. kernel/x86/ckernel.cpp's Exc::Dispatch, for a user thread
// that handles the exception type, calls PushExcInfoOnUserStack(pR, type), then sets pR->iEip = the process
// re-entry point (_E32Startup) and pR->iEbx = KModuleEntryReasonException. The IA-32 original (ckernel.cia)
// pushed the TX86ExcInfo words onto the user stack and uc_exe.cia popped them back after User::HandleException.
// On amd64 the record cannot resume the thread: it has no r8-r15 and (SMP layout) only the low halves of the
// general registers, which x32 code uses in full too. So the user record is built from the TRAP FRAME itself
// (found through SX64ExcRecord: every user-mode Dispatch comes from HandleException below) as 64-bit words:
//   [0] exception type (User::HandleException reads p[0])  [1] vector  [2] error code  [3] fault address
//   [4..18] rax rcx rdx rbx rbp rsi rdi r8 r9 r10 r11 r12 r13 r14 r15
//   [19..23] rip cs rflags rsp ss  = an iretq frame: the user stub (xu_exe.cpp) pops [4..18] and irets
// placed below the interrupted code's 128-byte red zone (SysV), 16-byte aligned for the stub's call.
struct SX64ExcRecord
	{
	TX86ExcInfo iInfo;					// first: Exc::Dispatch is handed &iInfo
	SX64TrapFrame* iFrame;
	};
const TInt KX64UserExcWords = 24;

void PushExcInfoOnUserStack(TX86ExcInfo* aInfo, TInt aType)
	{
	const SX64TrapFrame* f = ((const SX64ExcRecord*)aInfo)->iFrame;
	const TUint64 w[KX64UserExcWords] =
		{
		(TUint64)(TUint32)aType, f->iVector, f->iError, (TUint64)aInfo->iFaultAddress,
		f->iRax, f->iRcx, f->iRdx, f->iRbx, f->iRbp, f->iRsi, f->iRdi,
		f->iR8, f->iR9, f->iR10, f->iR11, f->iR12, f->iR13, f->iR14, f->iR15,
		f->iRip, f->iCs, f->iRflags, f->iRsp, f->iSs
		};
	const TLinAddr sp = ((TLinAddr)f->iRsp - 128 - sizeof(w)) & ~(TLinAddr)15;
	umemput((TAny*)sp, w, sizeof(w));		// a bad user stack faults here: the thread dies, as on IA-32
	aInfo->iEsp3 = (TX86Reg)sp;
	}

static void HandleException(SX64TrapFrame* aFrame)
	{
	const TUint vec = (TUint)aFrame->iVector;
	TSubScheduler& ss = SubScheduler();
	if (vec==2 || vec==8 || vec==18 || !K::TheNullThread || !ss.iCurrentThread
			|| ss.iSSX.iIrqNestCount >= 0 || ss.iKernLockCount != 0)
		X64_EarlyTrap(aFrame);

	TUint64 cr2 = 0;
	if (vec == 14)
		__asm__ __volatile__("mov %0, cr2" : "=r"(cr2));
	SX64ExcRecord rec;						// &rec.iInfo == the TX86ExcInfo* Dispatch passes on (PushExcInfoOnUserStack)
	rec.iFrame = aFrame;
	TX86ExcInfo& info = rec.iInfo;
	memclr(&info, sizeof(info));
	info.iEsp = (TUint32)(TLinAddr)(aFrame+1);  info.iSs = 0x10;
	info.iFaultAddress = (TUint32)cr2;
	info.iEax = (TUint32)aFrame->iRax;  info.iEcx = (TUint32)aFrame->iRcx;  info.iEdx = (TUint32)aFrame->iRdx;
	info.iEbx = (TUint32)aFrame->iRbx;  info.iEsi = (TUint32)aFrame->iRsi;  info.iEdi = (TUint32)aFrame->iRdi;
	info.iEbp = (TUint32)aFrame->iRbp;
	info.iExcId = (TInt)vec;  info.iExcErrorCode = (TInt)aFrame->iError;
	info.iEip = (TUint32)aFrame->iRip;  info.iCs = (TUint32)aFrame->iCs;  info.iEflags = (TUint32)aFrame->iRflags;
	info.iEsp3 = (TUint32)aFrame->iRsp;  info.iSs3 = (TUint32)aFrame->iSs;

	if (aFrame->iRflags & 0x200)
		__asm__ __volatile__("sti");		// the handler runs as the thread did
	Exc::Dispatch(&info, NULL);
	__asm__ __volatile__("cli");

	// handled: resume, honouring what the handler changed (user-side exception delivery redirects eip)
	aFrame->iRip = info.iEip;
	aFrame->iRbx = (aFrame->iRbx & ~(TUint64)0xFFFFFFFFu) | info.iEbx;
	if (aFrame->iCs & 3)
		aFrame->iRsp = info.iEsp3;
	}

// A user-supplied pointer reached outside the user area (xe_kernel.cpp UserCheck). IA-32 got this
// for free: the access went through the ring-3 data segment and the CPU raised #GP, which took the
// normal exception path. Long mode has no segment limits, so raise that #GP by hand: the thread's
// TExcTrap/TIpcExcTrap fires if one is set (XTRAP around a umemget), else the thread is panicked
// KERN-EXEC 3 -- never the whole system. Does not return to the faulting copy.
extern "C" void X64_UserRangeFault(TLinAddr aAddr)
	{
	TX86ExcInfo info;
	memclr(&info, sizeof(info));
	info.iExcId = 13;									// #GP
	info.iFaultAddress = (TUint32)aAddr;
	info.iEip = (TUint32)(TLinAddr)__builtin_return_address(0);
	info.iCs = 0x08;
	info.iSs = 0x10;
	Exc::Dispatch(&info, NULL);
	NKFault("X64_UserRangeFault: exception path returned", (TInt)aAddr);
	}

/******************************************************************************
 * The executive gate: int 0x20 = fast exec, int 0x21 = slow exec -- EKA2's own IA-32 vectors and
 * register convention (nkernsmp/x86/vectors.cia, include/u32exec.h): call number in EAX,
 * arguments in ECX, EDX, EBX, ESI; result back in EAX; everything else preserved. The IA-32
 * handler was asm because the pushed registers WERE the cdecl argument list; under SysV the
 * handlers take register arguments, so the dispatch is plain C++ over the saved frame.
 ******************************************************************************/
typedef TInt (*TX64ExecFn)(TInt, TInt, TInt, TInt);

// "Previous mode" (IA-32 kept the caller's data selector in GS): a user thread is only ever in
// the kernel through a ring-3 -> ring-0 gate, whose iret frame sits at the very top of its
// supervisor stack (TSS.RSP0). Before its first drop to ring 3 that slot still holds the
// thread-creation frame (ring-0 CS). X64_TODO: a kernel-mode fault NESTED inside an exec still
// reads as "user" here (IA-32 reloaded GS on every entry).
extern "C" TBool X64_CallerIsUser()
	{
	NThreadBase* nt = NKern::CurrentThread();		// migration-safe (x64s_ncsched.cpp NCurrentThreadL)
	if (!nt || !K::TheNullThread || TheCurrentThread->iThreadType != EThreadUser)
		return EFalse;
	TLinAddr top = ((TLinAddr)nt->iStackBase + (TLinAddr)nt->iStackSize) & ~(TLinAddr)0xF;
	return (((const TUint64*)top)[-4] & 3) == 3;		// ss, rsp, rflags, [cs], rip
	}

// vectors.cia run_user_mode_callbacks: enter/leave interrupts off, kernel unlocked, not in a CS.
static void RunUserModeCallbacks(NThreadBase* aT)
	{
	for (;;)
		{
		__asm__ __volatile__("sti");
		aT->iCsCount = 1;													// EnterCS
		TUserModeCallback* cb = (TUserModeCallback*)__e32_atomic_swp_ord_ptr(&aT->iUserModeCallbacks, 0);
		while (cb)
			{
			TUserModeCallback* next = (TUserModeCallback*)__e32_atomic_swp_ord_ptr(&cb->iNext, KUserModeCallbackUnqueued);
			(*cb->iFunc)(cb, EUserModeCallbackRun);
			cb = next;
			}
		__asm__ __volatile__("cli");
		if (aT->iCsFunction)
			{
			__asm__ __volatile__("sti");
			NKern::ThreadLeaveCS();
			__asm__ __volatile__("cli");
			}
		else
			aT->iCsCount = 0;
		if (!aT->iUserModeCallbacks)
			return;
		}
	}

// Common tail of every return to ring 3 (interrupts off here).
static inline void ReturnToUserCheck(SX64TrapFrame* aFrame)
	{
	if ((aFrame->iCs & 3) != 3)
		return;
	NThreadBase* t = SubScheduler().iCurrentThread;
	if ((TLinAddr)t->iUserModeCallbacks >= 4)
		RunUserModeCallbacks(t);
	}

// kernel/win32/cexec.cpp Win32PreprocessHandler (the IA-32 one is the same logic in asm): turn the
// handle in argument 0 into the object it names; panics the thread if it is bad. System locked.
static void Preprocess(TInt* aArgs, TUint32 aFlags)
	{
	DThread* t = TheCurrentThread;
	aFlags &= 0x3f;
	if (aFlags >= EIpcMessageD)
		{
		RMessageK* m = RMessageK::MessageK(aArgs[0], t);
		if (m == NULL || (aFlags != EIpcMessageD && m->iFunction == RMessage2::EDisConnect))
			K::PanicCurrentThread(EBadMessageHandle);
		if (aFlags == EIpcClient)
			aArgs[0] = TInt(m->iClient);
		return;
		}
	DObject* obj = Kern::ObjectFromHandle(t, aArgs[0], TObjectType(TInt(aFlags)-1));
	if (obj)
		aArgs[0] = TInt(obj);
	else
		K::PanicCurrentThread(EBadHandle);
	}

volatile TUint32 X64_ExecCount[2];			// diagnostics: fast / slow execs taken

static void FastExec(SX64TrapFrame* aFrame)
	{
	++X64_ExecCount[0];
	NThreadBase* t = SubScheduler().iCurrentThread;
	const TUint n = (TUint32)aFrame->iRax;
	if (n == 0)
		{
		__asm__ __volatile__("sti");
		NKern::WaitForAnyRequest();
		__asm__ __volatile__("cli");
		return;
		}
	const SFastExecTable* tbl = t->iFastExecTable;
	if (n >= (TUint)tbl->iFastExecCount)
		{
		__asm__ __volatile__("sti");
		(*(void (*)())((const TLinAddr*)t->iSlowExecTable)[-2])();		// invalid exec handler
		__asm__ __volatile__("cli");
		return;
		}
	// fast execs run with interrupts off; entry n lives at word n of the table (word 0 = count)
	TX64ExecFn f = (TX64ExecFn)((const TLinAddr*)tbl)[n];
	aFrame->iRax = (TUint32)(*f)((TInt)aFrame->iRcx, 0, 0, 0);
	}

static void SlowExec(SX64TrapFrame* aFrame)
	{
	++X64_ExecCount[1];
	NThreadBase* t = SubScheduler().iCurrentThread;
	__asm__ __volatile__("sti");
	const SSlowExecEntry* tbl = t->iSlowExecTable;				// [-3] count, [-2] invalid, [-1] preprocess
	const TUint n = (TUint32)aFrame->iRax;
	if (n >= (TUint)((const TInt*)tbl)[-3])
		{
		(*(void (*)())((const TLinAddr*)tbl)[-2])();
		__asm__ __volatile__("cli");
		return;
		}
	const TUint32 flags = tbl[n].iFlags;
	TInt a[4] = { (TInt)aFrame->iRcx, (TInt)aFrame->iRdx, (TInt)aFrame->iRbx, (TInt)aFrame->iRsi };
	TInt extra[8];
	if (flags & 0x1c000000u)
		{
		// argument 2 points at a block of further arguments: copy it kernel side, pass the copy
		TInt count = (TInt)((flags>>26)&7) + 1;
		if (a[2])
			umemget32(extra, (const TAny*)a[2], count*sizeof(TInt));
		else
			memclr(extra, sizeof(extra));
		a[2] = (TInt)extra;
		}
	if (flags & 0x80000000u)									// EClaim
		NKern::LockSystem();
	if (flags & 0x20000000u)									// EPreprocess
		Preprocess(a, flags);
	TInt r = (*(TX64ExecFn)tbl[n].iFunction)(a[0], a[1], a[2], a[3]);
	aFrame->iRax = (TUint32)r;
	if (flags & 0x40000000u)									// ERelease
		NKern::UnlockSystem();
	__asm__ __volatile__("cli");
	}

const TUint KVecFastExec = 0x20, KVecSlowExec = 0x21;

// Stale-tick rescue. VirtualBox on a Hyper-V host (NEM) can stop delivering every timer of the guest -- the
// local-APIC timers of all CPUs and the PIT alike (its virtual-sync clock "gives up", 2026-11-16) -- while a CPU
// goes on running code: the clock then stands still, and every timed wait with it, until a key comes. The TSC keeps
// counting, and IPIs still arrive. So every kernel entry compares the TSC with cpu 0's last tick: over 3 ms stale,
// it sends cpu 0 a reschedule IPI (at most one per ms), and cpu 0's IPI handler runs the missed ticks itself (up to
// 1 s at a time) and re-arms its local-APIC timer. On QEMU / real hardware the tick is never stale: one TSC read.
static volatile TUint64 RescueKickTsc;
static TUint32 RescueCount, RescueTicks;
static void StaleTickCheck()
	{
	if (!TimerQReady || !X64_TscPerMs)
		return;
	const TUint64 now = Rdtsc();
	if (Cpu0Tickless || now - Tick0Tsc < 3ull * X64_TscPerMs || now - RescueKickTsc < X64_TscPerMs)
		return;
	RescueKickTsc = now;
	send_resched_ipis(1u);
	}
static void StaleTickRescue(TSubScheduler& aSS)		// cpu 0, in its reschedule-IPI handler
	{
	if (aSS.iCpuNum != 0 || !TimerQReady || !X64_TscPerMs || Cpu0Tickless)
		return;
	TUint64 missed = (Rdtsc() - Tick0Tsc) / X64_TscPerMs;
	if (missed < 3)
		return;
	if (missed > 1000)
		missed = 1000;
	if (RescueCount++ < 5)
		Kern::Printf("[ekern] tick rescue: cpu 0 tick stale %d ms (%d ticks run so far): re-armed", (TInt)missed, RescueTicks);
	LapicWr(0x320, KVecTimer | (1u<<17));
	LapicWr(0x380, LapicCountsPerMs);
	for (TUint i=0; i<missed; ++i)
		SystemTick(aSS);
	RescueTicks += (TUint32)missed;
	}

extern "C" void X64_Trap(SX64TrapFrame* aFrame)
	{
	StaleTickCheck();
	const TUint vec = (TUint)aFrame->iVector;
	if (vec < 32)
		{
		HandleException(aFrame);
		ReturnToUserCheck(aFrame);
		return;
		}
	if (vec == KVecFastExec || vec == KVecSlowExec)
		{
		if (vec == KVecFastExec)
			FastExec(aFrame);
		else
			SlowExec(aFrame);
		ReturnToUserCheck(aFrame);
		return;
		}

	TSubScheduler& ss = SubScheduler();
	++ss.iSSX.iIrqNestCount;				// -1 = not in an ISR
	++ss.iSSX.iIrqCount;
	if (X64_HaltPollEnd(ss.iCpuNum))		// a wake-up sent to this CPU's idle loop as a store counts as the IPI
		ss.iRescheduleNeededFlag = TRUE;

	// the interrupt that ends a halt may switch to a thread at its end: NKern::DoIdle goes on only when that thread waits again. So this is the
	// place that says the processor is not idle any more, as the 2010 kernel does (nkernsmp/x86/vectors.cia, __X86VectorIrq). Without it cpu 0
	// took every processor for idle while a thread computed on one, and slept: the clock stood still meanwhile, and under VirtualBox, which
	// delivers no timer interrupt as long as another processor runs code, for good
	if (!(__atomic_load_n(&TheScheduler.iCpusNotIdle, __ATOMIC_SEQ_CST) & ss.iCpuMask))
		{
		__e32_atomic_ior_ord32(&TheScheduler.iCpusNotIdle, ss.iCpuMask);
		if (ss.iCpuNum != 0)
			X64_IdleKickCpu0();
		}

	// an AP wakes from its halt with its timer stopped. The thread this interrupt readies may run from the end of it on, long before NKIdle
	// comes back: without the tick it would have no timeslice, and a thread of the same priority would wait until it blocks
	if (ss.iCpuNum != 0 && ApTickStopped[ss.iCpuNum])
		X64_IdleTickStart(ss.iCpuNum);
	TBool caughtUp = EFalse;
	if (Cpu0Tickless && ss.iCpuNum == 0)	// cpu 0's first interrupt since a tickless sleep: the skipped ticks first
		{ Cpu0WakeTicks(ss, vec == KVecTimer); caughtUp = ETrue; }
	if (vec == KVecTimer)
		{
		LapicWr(0xB0, 0);					// EOI first: a reschedule below may not return for a long time
		if (!caughtUp && SwallowTimerIrq && ss.iCpuNum == 0)
			{ SwallowTimerIrq = EFalse; caughtUp = ETrue; }
		if (!caughtUp)						// (the one-shot's expiry is counted by the catch-up)
			{
			if (ss.iCpuNum == 0 && PmSyncSkip && (PmSyncTicks & 1))
				{ --PmSyncSkip; ++PmSyncTicks; Tick0Tsc = Rdtsc(); }
			else
				SystemTick(ss);
			if (ss.iCpuNum == 0)
				PmSync(ss);
			}
		}
	else if (vec == RESCHED_IPI_VECTOR)
		{
		LapicWr(0xB0, 0);
		ss.iRescheduleNeededFlag = TRUE;	// another CPU made a thread ready for us: the exit path below acts on it
		++X64_IpiCount[0];
		StaleTickRescue(ss);
		}
	else if (vec == GENERIC_IPI_VECTOR)
		{
		LapicWr(0xB0, 0);
		generic_ipi_isr(&ss);				// nkernsmp/nkern.cpp: run the TGenericIPI queue for this CPU
		++X64_IpiCount[1];
		}
	else if (vec >= KX64VecIrqBase && vec < KX64VecIrqBase + KX64MaxGsi)
		{
		// the kernel's random generator (Math::Random, /dev/random) is seeded only from what the variant gives it:
		// the time of each device interrupt, 1 bit per sample (srandombuff.cpp; free once seeded). The tick is left out.
		Interrupt::AddTimingEntropy();
#ifdef XK_HEADLESS
		__e32_atomic_add_ord32(&X64_GsiCount[vec - KX64VecIrqBase], 1);
#endif
		NKern::Interrupt(vec - KX64VecIrqBase);	// IOAPIC pin: NIrq::HwIsr runs the handlers and EOIs (X4.21)
		}
	else if (vec != KVecSpurious && vec != SPURIOUS_INTERRUPT_VECTOR)
		LapicWr(0xB0, 0);					// TRANSFERRED_IRQ_VECTOR etc.: the tail below runs the events

	if (--ss.iSSX.iIrqNestCount >= 0)
		return;								// nested: the outermost exit does the rescheduling

	if (ss.iEventHandlersPending)			// deferred / transferred tied events (nk_irq.cpp)
		{
		++ss.iSSX.iIrqNestCount;
		run_event_handlers(&ss);
		--ss.iSSX.iIrqNestCount;
		}

	// Leaving the outermost interrupt. Preempt if something asked for it and nobody holds the
	// kernel lock; otherwise the flag stays set and NKern::Unlock() takes it later.
	if ((ss.iRescheduleNeededFlag || ss.iDfcPendingFlag || ss.iExIDfcPendingFlag) && ss.iKernLockCount == 0)
		{
		ss.iKernLockCount = 1;
		TScheduler::Reschedule();			// returns (perhaps much later) unlocked, interrupts off
		// vectors.cia irq postamble: IDFCs run inside Reschedule may have readied threads whose home is
		// ANOTHER cpu (sched.cpp ReadyT -> iReschedIPIs |= mask). Kick those cpus now -- without this a
		// timer expiring on cpu 0 never wakes a sleeper that lives on cpu 1.
		TSubScheduler& now = SubScheduler();	// (we may have migrated while switched out)
		TUint32 ipis = __e32_atomic_swp_ord32(&now.iReschedIPIs, 0);
		if (ipis)
			send_resched_ipis(ipis);
		}
	ReturnToUserCheck(aFrame);
	}

TUint32 X64_TscPerMs;					// TSC cycles per ms, measured with the local-APIC calibration
// the rate of NKern::Timestamp() for x64s_ncutils.cpp (32 bits there), hence of the threads' processor times
extern "C" TUint64 ktsc_hz()
	{
	const TUint64 hz = (TUint64)X64_TscPerMs * 1000;
	return hz > KMaxTUint32 ? KMaxTUint32 : hz;
	}

// Count local-APIC timer decrements over a 10 ms PIT channel-2 one-shot.
static TUint32 CalibrateLapicTimerPerMs()
	{
	LapicWr(0x3E0, 0x3);					// divide by 16
	outb(0x61, (TUint8)((inb(0x61) & ~0x02) | 0x01));	// gate on, speaker off
	outb(0x43, 0xB0);						// channel 2, lo/hi, mode 0 (one-shot)
	const TUint KPit10ms = 11932;			// 1193182 Hz / 100
	outb(0x42, (TUint8)KPit10ms);  outb(0x42, (TUint8)(KPit10ms>>8));
	LapicWr(0x380, 0xFFFFFFFFu);
	TUint64 tsc0 = Rdtsc();
	// OUT2 goes high when the count expires. A firmware may have the PIT's clock switched off: then the ACPI PM timer measures
	// the 10 ms (each port read takes about a microsecond, so 200000 are far more than 10 ms). High from the beginning: no PIT.
	TInt tries = (inb(0x61) & 0x20) ? 0 : 200000;
	while (tries > 0 && !(inb(0x61) & 0x20))
		--tries;
	if (tries <= 0)
		{
		PmTmrLook();
		Kern::Printf("[ekern] the PIT does not count: measuring with %s", PmTmrPort ? "the ACPI PM timer" : "an assumed processor clock");
		LapicWr(0x380, 0xFFFFFFFFu);
		tsc0 = Rdtsc();
		if (PmTmrPort)
			{
			const TUint32 from = PmTmrRead();
			for (TInt i = 0; i < 2000000 && ((PmTmrRead() - from) & PmTmrMask) < (TUint32)(KPmHz / 100); ++i) {}
			}
		else
			while (Rdtsc() - tsc0 < 20000000) {}	// 10 ms at 2 GHz
		}
	TUint32 elapsed = 0xFFFFFFFFu - LapicRd(0x390);
	X64_TscPerMs = (TUint32)((Rdtsc() - tsc0) / 10);	// the same 10 ms, for the TSC (X4.23)
	LapicWr(0x380, 0);
	return elapsed / 10;
	}

// An application processor's own tick (variant Init2AP): same calibration as the boot CPU -- the
// local APICs of one package count at the same rate. It only ages timeslices (SystemTick).
// The APs come up in A::Init2 -- BEFORE the boot CPU's Init3 starts its own tick -- so the calibration
// is done on first demand (NKern::BootAP asks before it starts an AP; it polls the PIT, no interrupts).
extern "C" TUint32 X64_LapicCountsPerMs()
	{
	if (!LapicCountsPerMs)
		{
		LapicWr(0xF0, 0x100 | KVecSpurious);	// software-enable the local APIC
		TUint32 perMs = CalibrateLapicTimerPerMs();
		LapicCountsPerMs = perMs ? perMs : 1;
		}
	return LapicCountsPerMs;
	}
// Asic::NanoWaitCalibration for K::DoNanoWait (xe_kernel.cpp: n = ns*1000; n -= cal per `pause` pass),
// i.e. PICOSECONDS per loop pass. Measured against the calibrated local-APIC counter -- a guessed
// constant made every Kern::NanoWait 10-100x too long (the 10 ms INIT delay of NKern::BootAP took
// seconds under QEMU). Interrupts are off when the variant asks (A::Init1).
extern "C" TUint32 X64_NanoWaitCalibration()
	{
	const TUint32 perMs = X64_LapicCountsPerMs();
	const TUint32 KPasses = 200000;
	LapicWr(0x3E0, 0x3);
	LapicWr(0x320, 0x10000 | KVecTimer);	// masked one-shot: just a down-counter
	LapicWr(0x380, 0xFFFFFFFFu);
	TInt64 n = KPasses;
	do	{ __asm__ __volatile__("pause"); n -= 1; } while (n >= 0);		// same shape as K::DoNanoWait
	TUint32 elapsed = 0xFFFFFFFFu - LapicRd(0x390);
	LapicWr(0x380, 0);
	TUint64 ps = (TUint64)elapsed * 1000000000ull / perMs / KPasses;	// counts -> ms -> ps, per pass
	if (ps < 1)
		ps = 1;
	Kern::Printf("[ekern] nano-wait calibration: %d ps per pass", (TUint32)ps);
	// X4.23: what "which CPU am I" costs -- a local-APIC ID read (MMIO: emulated under a hypervisor that
	// does not virtualise the APIC) vs STR (the per-CPU TSS selector, a register read)
	{
	TUint64 t0 = Rdtsc();
	TUint32 acc = 0;
	for (TInt i=0; i<1000; ++i)
		acc += LapicRd(0x20);
	TUint64 t1 = Rdtsc();
	for (TInt i=0; i<1000; ++i)
		{ TUint16 sel; __asm__ __volatile__("str %0" : "=r"(sel)); acc += sel; }
	TUint64 t2 = Rdtsc();
	Kern::Printf("[ekern] cost per 'which cpu': local-APIC ID read %d cycles, STR %d cycles (%d)",
					(TInt)((t1-t0)/1000), (TInt)((t2-t1)/1000), acc & 1);
	// halt polling (x64s_ncutils.cpp) under a hypervisor only. VirtualBox without a paravirtualisation provider (its
	// default for this guest type) hides the CPUID bit, but there a local-APIC read traps: over 10000 cycles, not hundreds
	TUint32 a = 1, b, c, d;
	__asm__ __volatile__("cpuid" : "+a"(a), "=b"(b), "=c"(c), "=d"(d));
	if ((c >> 31) || t1 - t0 > 1000 * 2000ull)
		X64_HaltPollTscPerUs = X64_TscPerMs / 1000;
	Kern::Printf("[ekern] halt polling: %s", X64_HaltPollTscPerUs ? "on (hypervisor)" : "off");
	}
	return (TUint32)ps;
	}

extern "C" void X64_IdleTickStop(TInt aCpu, TUint32 aOthersNotIdle)	// NKIdle, interrupts off
	{
	if (!LapicCountsPerMs)
		return;
	if (aCpu != 0)
		{
		ApTickStopped[aCpu] = 1;
		LapicWr(0x380, 0);					// initial count 0 stops the timer
		return;
		}
	if (aOthersNotIdle || !TimerQReady || !X64_TscPerMs)
		return;								// another CPU is busy: cpu 0 keeps ticking for it
	TInt n = NTimerQ::IdleTime();			// ticks before the next expiry (may be pessimistic)
	if (n < 3)
		return;
	if (n > KMaxIdleMs + 1)
		n = KMaxIdleMs + 1;
	TUint32 cur = LapicRd(0x390);			// the periodic count still to go in this period
	if (cur > LapicCountsPerMs)
		cur = LapicCountsPerMs;
	PmTmrLook();
	Cpu0Phase = (LapicCountsPerMs - cur) + Cpu0Carry;
	Cpu0PhasePm = (TUint64)(LapicCountsPerMs - cur) * KPmHz / LapicCountsPerMs;
	__atomic_store_n(&Cpu0Tickless, ETrue, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&TheScheduler.iCpusNotIdle, __ATOMIC_SEQ_CST) & ~1u)
		{	// an AP left idle after DoIdle looked: it may have missed the flag (X64_IdleKickCpu0) -- keep ticking
		__atomic_store_n(&Cpu0Tickless, EFalse, __ATOMIC_SEQ_CST);
		return;
		}
	LapicWr(0x320, KVecTimer | (1u<<17));	// periodic with the sleep as its period: a late expiry is then measurable
	Cpu0SleepCounts = LapicCountsPerMs * (TUint32)(n - 1);
	if (PmTmrPort)
		Cpu0PmStart = PmTmrRead();
	LapicWr(0x380, Cpu0SleepCounts);
	// a 1 ms tick due before the switch has its interrupt pending now (the sleep timer has only just started): its
	// boundary is not counted, and taken as the sleep's expiry it would add a whole sleep -- keep ticking instead
	// (with the PM timer there is no such risk -- it measures what really passed -- so the sleep goes ahead: the
	// pending tick wakes cpu 0 at once and is counted exactly; restarting the period here lost its elapsed part)
	if (!PmTmrPort && (LapicRd(0x200 + (KVecTimer >> 5) * 0x10) & (1u << (KVecTimer & 31))))
		{
		LapicWr(0x380, LapicCountsPerMs);
		__atomic_store_n(&Cpu0Tickless, EFalse, __ATOMIC_SEQ_CST);
		}
	}

// An AP that has just marked itself not idle (DoIdle): with cpu 0 asleep the timer queue stands, so wake it -- a timer
// this CPU's thread sets is then not held up to KMaxIdleMs. (Pairs with the re-check in X64_IdleTickStop.)
extern "C" void X64_IdleKickCpu0()
	{
	if (__atomic_load_n(&Cpu0Tickless, __ATOMIC_SEQ_CST))
		send_resched_ipis(1u);
	}

// Cpu 0, interrupts off, Cpu0Tickless: the first interrupt since the sleep (X64_Trap) or NKIdle after the wake
static void Cpu0WakeTicks(TSubScheduler& aSS, TBool aExpired)
	{
	// the sleep timer is periodic with the sleep as its period: after the expiry it already counts the next period, so a
	// late delivery (VirtualBox, after a halt) shows in the count; woken before the expiry, the count says how far it got
	TUint32 left = LapicRd(0x390);
	if (left > Cpu0SleepCounts)
		left = Cpu0SleepCounts;
	if (!aExpired && (LapicRd(0x200 + (KVecTimer >> 5) * 0x10) & (1u << (KVecTimer & 31))))
		aExpired = ETrue;					// it expired too, its interrupt still pending (counted here: rarely +1 tick)
	LapicWr(0x320, KVecTimer | (1u<<17));	// the 1 ms tick again, a period starting now
	LapicWr(0x380, LapicCountsPerMs);
	const TUint32 slept = (aExpired ? Cpu0SleepCounts : 0) + (Cpu0SleepCounts - left);
	TUint64 t = (TUint64)Cpu0Phase + slept;
	TUint32 due = (TUint32)(t / LapicCountsPerMs);
	Cpu0Carry = (TUint32)(t % LapicCountsPerMs);
	if (PmTmrPort)							// the host clock's word on how long the sleep took
		{
		const TUint64 pm = Cpu0PhasePm + Cpu0CarryPm + (TUint64)((PmTmrRead() - Cpu0PmStart) & PmTmrMask) * 1000;
		due = (TUint32)(pm / KPmHz);
		Cpu0CarryPm = pm % KPmHz;
		Cpu0Carry = 0;
		if (aExpired && LapicRd(0x200 + (KVecTimer >> 5) * 0x10) & (1u << (KVecTimer & 31)))
			SwallowTimerIrq = ETrue;		// woken by another interrupt with the expiry pending: it must not tick again
		}
	__atomic_store_n(&Cpu0Tickless, EFalse, __ATOMIC_SEQ_CST);
	if (due > 1000)
		due = 1000;
	for (TUint32 i = 0; i < due; ++i)
		SystemTick(aSS);
	}

extern "C" void X64_IdleTickStart(TInt aCpu)	// NKIdle after the wake, interrupts off
	{
	if (aCpu != 0)
		{
		if (!ApTickStopped[aCpu])
			return;
		LapicWr(0x380, LapicCountsPerMs);	// periodic again from a full period
		ApTickStopped[aCpu] = 0;
		return;
		}
	if (Cpu0Tickless)						// (normally the waking interrupt has done it already)
		Cpu0WakeTicks(SubScheduler(), EFalse);
	}

extern "C" void X64_StartApTick()
	{
	LapicWr(0x3E0, 0x3);					// divide by 16
	LapicWr(0x320, KVecTimer | (1u<<17));
	LapicWr(0x380, LapicCountsPerMs);		// BootAP made sure this is calibrated
	}

// The boot CPU's timer hardware: from the variant's Init1, which always runs on the boot CPU with
// interrupts still off. (Init3 cannot do it: under SMP the supervisor thread may by then be running
// on another CPU, whose local APIC it would program instead.)
extern "C" void X64_StartBootCpuTick()
	{
	TUint32 perMs = X64_LapicCountsPerMs();
	Kern::Printf("[ekern] local-APIC timer: %d counts/ms (div 16) -> 1 kHz periodic, vector 0x%02x", perMs, KVecTimer);
	LapicWr(0x3E0, 0x3);
	LapicWr(0x320, KVecTimer | (1u<<17));	// LVT timer: periodic
	LapicWr(0x380, perMs);
	}

// Called by the variant's Init3 (supervisor thread, any CPU): NTimerQ is initialised by now, so the
// boot CPU's tick may start driving it.
extern "C" void X64_StartSystemTick()
	{
	TimerQReady = ETrue;
	Kern::Printf("[ekern] NTimerQ tick on (boot-cpu tick %d, cpu %d)", X64_TickCount, NKern::CurrentCpu());
	}

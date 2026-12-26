// Copyright The Phorepoc Authors
// SPDX-License-Identifier: EPL-2.0
//
// xk_phmon.cpp -- the restart after a kernel crash, and the interrupt list of the serial monitor (core
// os/src/phemon/phmon.h) on a PC: the IOAPIC pins, with
// the number of interrupts taken (counted in xk_irq.cpp) and whether a handler is bound. Headless images only.
#include <x86_mem.h>
#include <nk_priv.h>
#include <nk_irq.h>
#include "xk_interrupt.h"
#include <phmon.h>

extern NIrq Irq[];										// nk_irq.cpp
extern volatile TUint32 X64_GsiCount[KX64MaxGsi];		// xk_irq.cpp

extern "C" TInt PhMonBoardIrq(TPhMonIrq& aIrq)
	{
	static const struct { TInt iIsa; const char* iName; } KNames[] =
		{ { 0, "timer (PIT)" }, { 1, "keyboard" }, { 3, "COM2" }, { 4, "COM1" }, { 8, "clock" }, { 9, "ACPI" }, { 12, "mouse" }, { 14, "IDE 1" }, { 15, "IDE 2" } };
	for (TInt gsi = aIrq.iId < 0 ? 0 : aIrq.iId; gsi < KX64MaxGsi; ++gsi)
		{
		const TBool bound = !Irq[gsi].iHandlers.IsEmpty();
		if (!bound && !X64_GsiCount[gsi])
			continue;
		aIrq.iId = gsi;
		aIrq.iCount = X64_GsiCount[gsi];
		aIrq.iBound = bound;
		for (TUint i = 0; i < sizeof(KNames) / sizeof(KNames[0]); ++i)
			if (X64IsaToGsi(KNames[i].iIsa) == gsi)
				for (TInt c = 0; c < (TInt)sizeof(aIrq.iName) - 1 && KNames[i].iName[c]; ++c)
					aIrq.iName[c] = (TText8)KNames[i].iName[c];
		return KErrNone;
		}
	return KErrNotFound;
	}

// The end of a kernel crash, after the report (NKern::NotifyCrash): with CRASH_RESTART=N (the kernel recipe; seconds) the
// machine restarts, so that one nobody watches comes back by itself; 0 = it stays stopped with the report on the line.
// Interrupts are off and the kernel's clock may stand: the time is measured with the TSC (before its calibration with
// port 0x80, about 1 us a write). The reset is the power controller's (xk_power.cpp), then a triple fault.
#ifndef XK_CRASH_RESTART
#define XK_CRASH_RESTART 0
#endif
extern TUint32 X64_TscPerMs;							// xk_irq.cpp
void KPrintf(const char* aFmt, ...);
static inline void CrashOut(TUint16 aPort, TUint8 aVal) { __asm__ __volatile__("out dx, al" : : "d"(aPort), "a"(aVal)); }
static inline TUint64 CrashTsc() { TUint32 l, h; __asm__ __volatile__("rdtsc" : "=a"(l), "=d"(h)); return (TUint64)h << 32 | l; }
static void CrashWaitMs(TUint32 aMs)
	{
	if (!X64_TscPerMs)
		{
		for (TUint32 i = 0; i < aMs * 1000; ++i)
			CrashOut(0x80, 0);
		return;
		}
	const TUint64 end = CrashTsc() + (TUint64)aMs * X64_TscPerMs;
	while (CrashTsc() < end)
		__asm__ __volatile__("pause");
	}
extern "C" void X64_CrashRestart()
	{
	if (XK_CRASH_RESTART <= 0)
		{ KPrintf("CRASH: stopped (CRASH_RESTART=0)"); return; }
	KPrintf("CRASH: restart in %d s", XK_CRASH_RESTART);
	CrashWaitMs(XK_CRASH_RESTART * 1000);
	KPrintf("CRASH: restart");
	CrashOut(0xCF9, 0x02); CrashOut(0xCF9, 0x06);		// the chipset's reset control
	CrashWaitMs(100);
	CrashOut(0x64, 0xFE);								// the i8042's CPU reset line
	CrashWaitMs(100);
	struct { TUint16 iLimit; TUint64 iBase; } __attribute__((packed)) idt = { 0, 0 };
	__asm__ __volatile__("lidt %0; int3" : : "m"(idt));
	}

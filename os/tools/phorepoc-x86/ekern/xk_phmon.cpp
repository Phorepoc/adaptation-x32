// Copyright The Phorepoc Authors
// SPDX-License-Identifier: EPL-2.0
//
// xk_phmon.cpp -- the interrupt list of the serial monitor (core os/src/phemon/phmon.h) on a PC: the IOAPIC pins, with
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

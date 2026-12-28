// Copyright The Phorepoc Authors
// SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later

// x64_threaddata.h -- the user-side thread data (kernel/arm/ckernel.cia: TLocalThreadData at the very top of the user stack, its
// address in the user-writable thread register) on x86-64. The register is the GS base: the kernel itself never uses GS, and a
// program cannot change the base without the kernel (CR4.FSGSBASE is off). A segment base can only be used as an address, so a
// header in front of the block starts with a pointer to the block; euser's LocalThreadData() is `mov rax, gs:[0]`.
#ifndef X64_THREADDATA_H
#define X64_THREADDATA_H

#ifdef __USERSIDE_THREAD_DATA__
#ifdef __LP64__
__ASSERT_COMPILE(KLocalThreadDataSize == 80);		// euser says the same (xu_utl.cpp)
#else
__ASSERT_COMPILE(KLocalThreadDataSize == 56);
#endif

const TInt KX64ThreadDataHeader = 16;		// the pointer, then euser's chain of trap frames at 8 (none yet: 0)

// CloseCreatedHeap (sthread.cpp) looks for the block at this address
static inline TLinAddr X64_ThreadDataBlock(DThread* aT)
	{
	return aT->iUserStackRunAddress + aT->iUserStackSize - KLocalThreadDataSize;
	}

// The GS base of this CPU := the thread's header. Every switch to a user thread that has the block (KThreadFlagLocalThreadDataValid)
// does it, so a thread that is moved to another CPU finds it there.
static inline void X64_SetThreadData(DThread* aT)
	{
	const TUint64 h = (TUint64)(X64_ThreadDataBlock(aT) - KX64ThreadDataHeader);
	__asm__ __volatile__("wrmsr" : : "c"(0xC0000101u), "a"((TUint32)h), "d"((TUint32)(h >> 32)));
	}
#endif
#endif

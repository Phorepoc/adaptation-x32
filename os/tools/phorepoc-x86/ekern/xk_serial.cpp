// Copyright The Phorepoc Authors
// SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later

// xk_serial.cpp -- the kernel's log on the serial port (COM1), without anybody waiting for the port.
//
// Every port access leaves a virtual machine, and the kernel prints with interrupts off and one lock for all processors
// (A::DebugPrint): sent directly, a line of a hundred characters stopped its processor for 2-3 ms. So the characters go into a
// ring, and a job of the lowest priority sends them: one FIFO a millisecond, without waiting for the port. Asking
// the port all the time made a menu twice as slow in a virtual machine, so only a lot of text (the start of the system) is sent
// as fast as the port takes it, and then to its end. The tick starts that job, and sends a little itself when the
// job does not get its turn, so the log also moves while a program keeps a processor busy.
// Directly, in the old order, go: everything before X64SerialStart() (a headless kernel never calls it: the port is its
// monitor's) and everything after X64SerialSync(), which a crash report, power-off and restart call; it sends what waits first.
#include <kernel/kern_priv.h>

const TUint32 KSize = 0x40000;			// a power of two
const TUint32 KFifo = 16;				// of the 16550 (xboot.cpp: FCR 0xC7)
const TInt KSerialJobPriority = 1;
const TUint32 KStarvedTicks = 50;
const TUint32 KMuch = KSize / 2;

static TUint8 gRing[KSize];
static volatile TUint32 gHead, gDone, gOut;		// reserved, stored, sent
static volatile TUint32 gSending;
static volatile TBool gLater;
static TDfcQue* gQue;

static inline void SerialData(const TUint8* aFrom, TUint32 aLen)
	{
	TUint64 from = (TUint64)(TLinAddr)aFrom, n = aLen;
	__asm__ __volatile__("rep outsb" : "+S"(from), "+c"(n) : "d"(0x3F8) : "memory");
	}
static inline TBool FifoEmpty()
	{
	TUint8 v;
	__asm__ __volatile__("in al, dx" : "=a"(v) : "d"(0x3FD));
	return v & 0x20;
	}
static void WaitFifo()
	{
	for (TInt i = 0; i < 100000 && !FifoEmpty(); ++i) {}
	}

static inline TUint32 Waiting()				{ return __e32_atomic_load_acq32(&gDone) - gOut; }

// One FIFO full. EFalse = nothing was sent: nothing there, somebody else sends, or (without aWait) the port is not ready.
static TBool Send(TBool aWait)
	{
	if (!Waiting() || __e32_atomic_swp_ord32(&gSending, 1))
		return EFalse;
	TBool sent = EFalse;
	TUint32 n = Waiting();
	if (n && aWait)
		WaitFifo();
	if (n && (aWait || FifoEmpty()))
		{
		const TUint32 at = gOut & (KSize - 1);
		n = Min(Min(n, KFifo), KSize - at);
		SerialData(gRing + at, n);
		gOut += n;
		sent = ETrue;
		}
	__e32_atomic_store_rel32(&gSending, 0);
	return sent;
	}

static void Job(TAny*)
	{
	TBool all = EFalse;
	while (gLater && Waiting())
		{
		if (Waiting() > KMuch)
			all = ETrue;
		if (all)
			Send(ETrue);
		else
			{
			Send(EFalse);
			NKern::Sleep(1);
			}
		}
	}
static TDfc gJob(Job, NULL, 0);

#ifdef XK_LOGRING
void X64LogChar(TUint aChar);				// xk_logring.cpp: the same bytes to the rig's log ring (NETLOG / DISKLOG)
#endif
void DebugOutputChar(TUint aChar)
	{
#ifdef XK_LOGRING
	X64LogChar(aChar);
#endif
	if (!gLater)
		{
		WaitFifo();
		const TUint8 c = (TUint8)aChar;
		SerialData(&c, 1);
		return;
		}
	// a full ring: the writer waits after all (not for ever: the sender may be the thread this one interrupted)
	for (TInt i = 0; i < 100 && gHead - gOut > KSize - 256; ++i)
		Send(ETrue);
	TUint64 flags;
	__asm__ __volatile__("pushfq; pop %0; cli" : "=r"(flags) : : "memory");
	const TUint32 at = __e32_atomic_add_ord32(&gHead, 1);
	gRing[at & (KSize - 1)] = (TUint8)aChar;
	// The kernel's own lines (KPrintf) come without the lock, so another processor may still store the character before this one, and
	// a virtual machine can stop it there for long. Not waiting for it would set gDone back later: the sender would see 4 GB to send.
	while (gLater && __e32_atomic_load_acq32(&gDone) != at)
		__asm__ __volatile__("pause");
	__e32_atomic_store_rel32(&gDone, at + 1);
	if (flags & 0x200)
		__asm__ __volatile__("sti" : : : "memory");
	}

// From the system tick (cpu 0, interrupt).
void X64SerialTick()
	{
	static TUint32 last, still;
	if (!gLater || !Waiting())
		return;
	if (gOut != last)
		{ last = gOut; still = 0; }
	else if (++still > KStarvedTicks)
		Send(EFalse);
	gJob.Add();
	}

// Thread context, once the kernel can make threads.
void X64SerialStart()
	{
	_LIT8(KName, "Serial log");
	if (Kern::DfcQCreate(gQue, KSerialJobPriority, &KName) != KErrNone)
		return;
	gJob.SetDfcQ(gQue);
	gLater = ETrue;
	}

// Any context, also a crashed kernel: sends what waits, from now on every character goes out directly.
void X64SerialSync()
	{
	if (!gLater)
		return;
	gLater = EFalse;
	for (TInt i = 0; i < 1000 && gSending; ++i)
		__asm__ __volatile__("pause");
	gSending = 0;
	while (Send(ETrue)) {}
	}

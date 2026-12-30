// Copyright The Phorepoc Authors
// SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later
// xk_comm.cpp -- the serial console's driver pair on the PC board, the x86 sibling of
// the shared LP64 board/am_comm.cpp. ECOMM.LDD is the REAL drivers/ecomm/d_comm.cpp (built into the kernel, entries renamed:
// make_ekern_m64.sh / make_ekern.sh); the PDD is Syborg's REAL serial driver (oss.FCL.sf.adapt.Qemu baseport/syborg/
// serial/syborg_serial.cpp, compiled unmodified below) with its register helpers redirected to a small model of the
// Syborg UART over the PC's COM1 16550 (I/O 0x3F8, ISA IRQ 4). Unit 0 = COM1.
// The model: DATA = RBR/THR (TX waits for LSR.THRE), FIFO_COUNT = 1 while LSR.DR is set (the ISR drains it: IRQ 4
// is an edge, so the ISR must empty the FIFO), INT_ENABLE = IER bit 0 (received data available) + MCR.OUT2 (the PC
// gate between the UART and the interrupt controller). The kernel's own debug output (Kern::Printf) keeps writing
// THR directly (xk_entry.cpp), as on arm64.
// Provenance: basis: the 16550 register map (RBR/THR 0, IER 1, IIR 2, MCR 4 OUT2 bit 3, LSR 5 DR bit 0 / THRE bit 5)
// and Syborg's serial register map (syborg_serial.h, EPL-1.0). derived: Phorepoc's (am_comm.cpp's shape). not-read: n/a.
#include <kernel/kern_priv.h>
#include <assp.h>
#include "xk_interrupt.h"

static inline TUint8 Inb(TUint16 aPort)
	{ TUint8 v; __asm__ __volatile__("in al, dx" : "=a"(v) : "d"(aPort)); return v; }
static inline void Outb(TUint16 aPort, TUint8 aVal)
	{ __asm__ __volatile__("out dx, al" : : "a"(aVal), "d"(aPort)); }

const TUint16 KCom1 = 0x3F8;
const TLinAddr KHwBaseUart0 = 0, KHwBaseUart1 = 0, KHwBaseUart2 = 0, KHwBaseUart3 = 0;	// the model ignores the base
const TInt EIntSerial0 = 4;			// COM1 = ISA IRQ 4 (xk_interrupt.cpp: ISA ids are IRQ numbers)
const TInt EIntSerial1 = -1, EIntSerial2 = -1, EIntSerial3 = -1;	// no other units (Interrupt::Bind fails)

static TUint32 PheUartReadReg(TLinAddr, TUint32 aReg);
static void PheUartWriteReg(TLinAddr, TUint32 aReg, TUint32 aVal);
#define ReadReg PheUartReadReg
#define WriteReg PheUartWriteReg

// Syborg's ASSP answers Interrupt::Bind with KErrNone and the driver treats any non-zero result as an error
// (DCommSyborgSoc::DoCreate "return err"); the PC's Interrupt::Bind returns the NKern handle (> 0), which made the
// PDD's Create "fail" with that value -- ExecHandler::ChannelCreate handed it to eshell AS the channel handle (KERN-EXEC 0
// on the first Read) and never released the IRQ (the next Open: KErrAccessDenied). This shim keeps the handle and
// gives the driver the Syborg contract; Unbind/Enable/Disable by id go through the kept handle.
class PheSyborgInterrupt
	{
public:
	static TInt Bind(TInt aId, TIsr aIsr, TAny* aPtr)
		{
		TInt h = Interrupt::Bind(aId, aIsr, aPtr);
		if (h < 0)
			return h;
		iHandle = h;
		return KErrNone;
		}
	static TInt Unbind(TInt aId)
		{
		TInt h = iHandle;
		iHandle = 0;
		return Interrupt::Unbind(h > 0 ? h : aId);
		}
	static TInt Enable(TInt aId)	{ return Interrupt::Enable(iHandle > 0 ? iHandle : aId); }
	static TInt Disable(TInt aId)	{ return Interrupt::Disable(iHandle > 0 ? iHandle : aId); }
	static TInt Clear(TInt aId)		{ return Interrupt::Clear(aId); }
	static TInt iHandle;			// unit 0 only (EIntSerial1..3 = -1)
	};
TInt PheSyborgInterrupt::iHandle;
#define Interrupt PheSyborgInterrupt
#include "syborg_serial.cpp"
#undef Interrupt

// Many PCs have no COM1: every register then reads 0xFF, which looks like characters without end.
static TBool PortThere()						{ return Inb(KCom1 + 5) != 0xFF; }

static TUint32 PheUartReadReg(TLinAddr, TUint32 aReg)
	{
	switch (aReg)
		{
	case DCommSyborgSoc::SERIAL_DATA:
		return Inb(KCom1);
	case DCommSyborgSoc::SERIAL_FIFO_COUNT:
		return PortThere() && (Inb(KCom1 + 5) & 1u) ? 1 : 0;
	default:
		return 0;
		}
	}

static void PheUartWriteReg(TLinAddr, TUint32 aReg, TUint32 aVal)
	{
	switch (aReg)
		{
	case DCommSyborgSoc::SERIAL_DATA:
		for (TInt i = 0; i < 100000 && !(Inb(KCom1 + 5) & 0x20); ++i) {}
		Outb(KCom1, (TUint8)aVal);
		break;
	case DCommSyborgSoc::SERIAL_INT_ENABLE:
		if (!PortThere())
			break;
		if (aVal)
			{
			while (Inb(KCom1 + 5) & 1u)		// characters typed before Open: drop them, else the edge never comes
				(void)Inb(KCom1);
			Outb(KCom1 + 4, Inb(KCom1 + 4) | 0x08);	// OUT2
			Outb(KCom1 + 1, 0x01);			// IER: received data available
			}
		else
			Outb(KCom1 + 1, 0x00);
		break;
	default:
		break;
		}
	}

// started from the board's media start (xk_media.cpp) when ECOMM + this PDD are linked in
DLogicalDevice* CreateLogicalDevice_ecomm();
DPhysicalDevice* CreatePhysicalDevice_uart();
void X64StartComm()
	{
	DLogicalDevice* cl = CreateLogicalDevice_ecomm();
	TInt r = cl ? Kern::InstallLogicalDevice(cl) : KErrNoMemory;
	Kern::Printf("[comm] InstallLogicalDevice(Comm = ECOMM) -> %d", r);
	DPhysicalDevice* cp = CreatePhysicalDevice_uart();
	r = cp ? Kern::InstallPhysicalDevice(cp) : KErrNoMemory;
	Kern::Printf("[comm] InstallPhysicalDevice(Comm.SYBORG_SERIAL over COM1) -> %d", r);
	}

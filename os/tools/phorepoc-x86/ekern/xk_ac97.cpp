// Copyright The Phorepoc Authors
// SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later

// xk_ac97.cpp -- Path C (X4.88): Intel AC'97 audio (ICH 82801AA, PCI 8086:2415 -- what QEMU `-device AC97` and
// VirtualBox `--audio-controller ac97` emulate) as a SOUND PDD under the REAL shared-chunk sound LDD
// (kernel/eka/drivers/soundsc/soundldd.cpp, linked in unmodified with its entry renamed, as the Ethernet LDD).
//
// The hardware: two I/O BARs -- NAM (the codec mixer registers) and NABM (the bus-master engine). The PCM-out engine
// walks a 32-entry Buffer Descriptor List of {physical address, sample count, IOC}; CIV = the entry it is playing,
// LVI = the last valid one; when it finishes LVI it halts (DCH) until LVI moves. That maps 1:1 onto
// DSoundScPdd::TransferData: the LDD hands us physically contiguous pieces (up to MaxTransferLen), each becomes a BDL
// entry with IOC, and a completion DFC -- the PCI interrupt, with a 10 ms timer as the safety net -- reports every
// entry the engine has moved past with PlayCallback.
// Format: 16-bit little-endian stereo only (AC'97's native PCM out); the rate through Variable Rate Audio (VRA).
// mdasoundadapter (RMdaDevSound) converts mono and rates itself. The record unit (4) is the PCM-in engine: the same box of
// registers at 0x00, its own list, the microphone as the source, the rate through the ADC's rate register; every piece the LDD
// hands over becomes a list entry the engine fills.
//
// SOUND_TEST=1 (make_ekern): a boot self-test plays a 1 s 440 Hz sine straight through the engine, before any LDD
// -- with QEMU's `-audiodev wav` the result lands in a .wav file the host can check.
#include <kernel/kern_priv.h>
#include <drivers/soundsc.h>
#include <assp.h>
#include "xk_interrupt.h"
#include "xk_pci.h"
#include "xk_sound.h"

static inline TUint8 Inb(TUint16 p)			{ TUint8 v; asm volatile("in al, dx" : "=a"(v) : "d"(p)); return v; }
static inline TUint16 Inw(TUint16 p)		{ TUint16 v; asm volatile("in ax, dx" : "=a"(v) : "d"(p)); return v; }
static inline TUint32 Inl(TUint16 p)		{ TUint32 v; asm volatile("in eax, dx" : "=a"(v) : "d"(p)); return v; }
static inline void Outb(TUint16 p, TUint8 v)	{ asm volatile("out dx, al" : : "a"(v), "d"(p)); }
static inline void Outw(TUint16 p, TUint16 v)	{ asm volatile("out dx, ax" : : "a"(v), "d"(p)); }
static inline void Outl(TUint16 p, TUint32 v)	{ asm volatile("out dx, eax" : : "a"(v), "d"(p)); }

// NAM (mixer) registers
static const TUint16 KNamReset = 0x00, KNamMaster = 0x02, KNamPcmOut = 0x18, KNamExtId = 0x28, KNamExtCtrl = 0x2A,
					 KNamFrontRate = 0x2C, KNamRecSelect = 0x1A, KNamRecGain = 0x1C, KNamAdcRate = 0x32;
// NABM: the PCM-out box at 0x10 + the global registers
static const TUint16 KPoBdbar = 0x10, KPoCiv = 0x14, KPoLvi = 0x15, KPoSr = 0x16, KPoCr = 0x1B, KGlobCnt = 0x2C,
					 KGlobSta = 0x30;
// the PCM-in box at 0x00
static const TUint16 KPiBdbar = 0x00, KPiCiv = 0x04, KPiLvi = 0x05, KPiSr = 0x06, KPiPicb = 0x08, KPiCr = 0x0B;
static const TUint8 KCrRpbm = 0x01, KCrRr = 0x02, KCrLvbie = 0x04, KCrIoce = 0x10;
static const TUint16 KSrDch = 0x01, KSrLvbci = 0x04, KSrBcis = 0x08, KSrFifoe = 0x10;
static const TUint16 KBdIoc = 0x8000;
static const TInt KBdN = 32;
static const TInt KMaxTransfer = 0xFFFE * 2;				// one BDL entry: 0xFFFE 16-bit samples

_LIT(KAc97PddName, "SoundSc.AC97");

struct SBd { TUint32 iAddr; TUint16 iSamples; TUint16 iFlags; };

class DAc97Pdd;

class TAc97
	{
public:
	TInt Init();
	void Reset();
	TInt SetRate(TInt aHz);
	void SetVolume(TInt aVol);								// 0..255 (the LDD's scale)
	TInt Queue(TPhysAddr aPhys, TInt aBytes, TUint aId);	// -> KErrNotReady when the list is full
	void Start();
	void Stop();
	void Pause(TBool aPause);
	static void Isr(TAny* aPtr);
	static void DoneDfcFn(TAny* aPtr);
	static void PollFn(TAny* aPtr);
	void SelfTest();
	// recording (PCM-in)
	void RxReset();
	TInt RxSetRate(TInt aHz);
	TInt RxQueue(TPhysAddr aPhys, TInt aBytes, TUint aId);
	void RxStart();
	TInt RxStop();											// -> the bytes already in the entry being filled
	static void RxDfcFn(TAny* aPtr);
	static void RxPollFn(TAny* aPtr);
public:
	TUint16 iNam, iNabm;
	TInt iDev;
	SPciLoc iLoc;
	TInt iIrqId;
	TPhysAddr iBdlPhys;
	volatile SBd* iBdl;
	TUint iIds[KBdN];										// transfer id per entry
	TInt iBytes[KBdN];
	TInt iHead, iCount;										// the oldest pending entry, how many are pending
	TBool iRunPending;										// Start() came before the first buffer (audio U5)
	TInt iRate;
	DAc97Pdd* iTxPdd;										// the play channel bound to the engine (or NULL)
	TPhysAddr iRxBdlPhys;									// the record list: the second half of the page
	volatile SBd* iRxBdl;
	TUint iRxIds[KBdN];
	TInt iRxBytes[KBdN];
	TInt iRxHead, iRxCount;
	TBool iRxOn, iRxRunPending;
	TInt64 iRxTotal;										// bytes delivered since RxStart (the log line)
	DAc97Pdd* iRxPdd;
	TDynamicDfcQue* iDfcQ;
	TDfc iDoneDfc;
	NTimer iPoll;
	TDfc iRxDfc;
	NTimer iRxPoll;
	TAc97() : iDoneDfc(DoneDfcFn, this, 1), iPoll(PollFn, this), iRxDfc(RxDfcFn, this, 1), iRxPoll(RxPollFn, this) {}
	};

static TAc97* TheAc97;

void TAc97::Reset()
	{
	Outb(iNabm + KPoCr, 0);
	Outb(iNabm + KPoCr, KCrRr);								// reset the PCM-out box registers
	for (TInt i = 0; i < 1000 && (Inb(iNabm + KPoCr) & KCrRr); ++i) {}
	Outw(iNabm + KPoSr, KSrLvbci | KSrBcis | KSrFifoe);
	Outl(iNabm + KPoBdbar, iBdlPhys);
	iHead = iCount = 0;
	iRunPending = EFalse;
	}

TInt TAc97::Init()
	{
	if (!XkPciFind(0x24158086, -1, iLoc))
		return KErrNotFound;
	iDev = iLoc.iDev;
	iNam = (TUint16)(XkPciRead(iLoc.iBus, iLoc.iDev, iLoc.iFn, 0x10) & ~3u);
	iNabm = (TUint16)(XkPciRead(iLoc.iBus, iLoc.iDev, iLoc.iFn, 0x14) & ~3u);
	XkPciWrite(iLoc.iBus, iLoc.iDev, iLoc.iFn, 0x04, XkPciRead(iLoc.iBus, iLoc.iDev, iLoc.iFn, 0x04) | 0x5);		// I/O decode + bus master
	// cold reset off (GLOB_CNT bit 1), then the codec's "primary ready" (GLOB_STA bit 8)
	Outl(iNabm + KGlobCnt, 0x2);
	TInt i;
	for (i = 0; i < 100000 && !(Inl(iNabm + KGlobSta) & 0x100); ++i) {}
	Outw(iNam + KNamReset, 0);
	Outw(iNam + KNamMaster, 0x0000);						// 0 dB, unmuted
	Outw(iNam + KNamPcmOut, 0x0808);						// 0 dB, unmuted
	Outw(iNam + KNamRecSelect, 0x0000);						// record from the microphone, both channels
	Outw(iNam + KNamRecGain, 0x0000);						// 0 dB, unmuted
	if (Inw(iNam + KNamExtId) & 1)							// VRA
		Outw(iNam + KNamExtCtrl, Inw(iNam + KNamExtCtrl) | 1);
	SetRate(48000);
	// the BDL: one page of physically contiguous RAM
	TInt r = Epoc::AllocPhysicalRam(0x1000, iBdlPhys);
	if (r != KErrNone)
		return r;
	DPlatChunkHw* ch = NULL;
	r = DPlatChunkHw::New(ch, iBdlPhys, 0x1000, EMapAttrSupRw | EMapAttrFullyBlocking);
	if (r != KErrNone)
		return r;
	iBdl = (volatile SBd*)ch->LinearAddress();
	memclr((TAny*)iBdl, 0x1000);
	iRxBdl = iBdl + 256;
	iRxBdlPhys = iBdlPhys + 256 * sizeof(SBd);
	Reset();
	RxReset();
	_LIT(KAudioDfc, "AC97 DFC");
	r = Kern::DynamicDfcQCreate(iDfcQ, 27, KAudioDfc);
	if (r != KErrNone)
		return r;
	iDoneDfc.SetDfcQ(iDfcQ);
	iRxDfc.SetDfcQ(iDfcQ);
	const TInt line = XkPciRead(iLoc.iBus, iLoc.iDev, iLoc.iFn, 0x3C) & 0xFF;
	iIrqId = (line > 0 && line < 16) ? (EX64IrqPciRouted | line) : -1;
	TInt h = iIrqId >= 0 ? Interrupt::Bind(iIrqId, Isr, this) : KErrNotSupported;
	if (h >= 0)
		Interrupt::Enable(h);
	Kern::Printf("[ac97] %08x at 00:%02x.0, NAM %04x NABM %04x, codec %s, VRA %d, irq %d (bind %d)",
				 XkPciRead(iLoc.iBus, iLoc.iDev, iLoc.iFn, 0), iDev, iNam, iNabm, (Inl(iNabm + KGlobSta) & 0x100) ? "ready" : "NOT ready",
				 Inw(iNam + KNamExtId) & 1, line, h);
	return KErrNone;
	}

TInt TAc97::SetRate(TInt aHz)
	{
	if (!(Inw(iNam + KNamExtId) & 1))
		return aHz == 48000 ? KErrNone : KErrNotSupported;	// no VRA: 48 kHz only
	Outw(iNam + KNamFrontRate, (TUint16)aHz);
	iRate = Inw(iNam + KNamFrontRate);
	return iRate == aHz ? KErrNone : KErrNotSupported;
	}

void TAc97::SetVolume(TInt aVol)
	{
	// 0..255 -> AC'97 attenuation 31..0 in 1.5 dB steps (both channels); 0 = mute
	const TInt att = 31 - (aVol * 31) / 255;
	Outw(iNam + KNamPcmOut, aVol <= 0 ? 0x8000 : (TUint16)((att << 8) | att));
	}

TInt TAc97::Queue(TPhysAddr aPhys, TInt aBytes, TUint aId)
	{
	if (iCount >= KBdN - 1)
		return KErrNotReady;								// the LDD retries after the next PlayCallback; any other error fails the request
	const TInt idx = (iHead + iCount) & (KBdN - 1);
	iBdl[idx].iAddr = aPhys;
	iBdl[idx].iSamples = (TUint16)(aBytes / 2);
	iBdl[idx].iFlags = KBdIoc;
	iIds[idx] = aId;
	iBytes[idx] = aBytes;
	++iCount;
	Outb(iNabm + KPoLvi, (TUint8)idx);						// a halted engine restarts on a new LVI
	if (iRunPending)
		{
		iRunPending = EFalse;
		Outb(iNabm + KPoCr, KCrRpbm | KCrIoce | KCrLvbie);
		}
	return KErrNone;
	}

void TAc97::Start()
	{
	// (audio U5) run the engine only once entry 0 holds a buffer: started empty, it consumed the stale entry 0 and
	// halted there, and the first real buffer's LVI write then restarted it at the NEXT entry (a restart advances CIV)
	// -- the first buffer of every stream was skipped (a Nokia ringing tone lost its first note, a WAV ~50 ms)
	if (iCount)
		Outb(iNabm + KPoCr, KCrRpbm | KCrIoce | KCrLvbie);
	else
		iRunPending = ETrue;
	iPoll.OneShot(NKern::TimerTicks(10));
	}

void TAc97::Stop()
	{
	iPoll.Cancel();
	Reset();
	}

void TAc97::Pause(TBool aPause)
	{
	const TUint8 cr = Inb(iNabm + KPoCr);
	Outb(iNabm + KPoCr, aPause ? (TUint8)(cr & ~KCrRpbm) : (TUint8)(cr | KCrRpbm));
	}

void TAc97::Isr(TAny* aPtr)
	{
	TAc97& a = *(TAc97*)aPtr;
	const TUint16 sr = Inw(a.iNabm + KPoSr);
	if (sr & (KSrLvbci | KSrBcis | KSrFifoe))
		{
		Outw(a.iNabm + KPoSr, sr & (KSrLvbci | KSrBcis | KSrFifoe));	// write-1-to-clear
		a.iDoneDfc.Add();
		}
	const TUint16 rx = Inw(a.iNabm + KPiSr);
	if (rx & (KSrLvbci | KSrBcis | KSrFifoe))
		{
		Outw(a.iNabm + KPiSr, rx & (KSrLvbci | KSrBcis | KSrFifoe));
		a.iRxDfc.Add();
		}
	}

// ---- recording ----------------------------------------------------------------------------------------------------------
void TAc97::RxReset()
	{
	Outb(iNabm + KPiCr, 0);
	Outb(iNabm + KPiCr, KCrRr);
	for (TInt i = 0; i < 1000 && (Inb(iNabm + KPiCr) & KCrRr); ++i) {}
	Outw(iNabm + KPiSr, KSrLvbci | KSrBcis | KSrFifoe);
	Outl(iNabm + KPiBdbar, iRxBdlPhys);
	iRxHead = iRxCount = 0;
	iRxOn = iRxRunPending = EFalse;
	}

TInt TAc97::RxSetRate(TInt aHz)
	{
	if (!(Inw(iNam + KNamExtId) & 1))
		return aHz == 48000 ? KErrNone : KErrNotSupported;
	Outw(iNam + KNamAdcRate, (TUint16)aHz);
	return Inw(iNam + KNamAdcRate) == aHz ? KErrNone : KErrNotSupported;
	}

TInt TAc97::RxQueue(TPhysAddr aPhys, TInt aBytes, TUint aId)
	{
	if (iRxCount >= KBdN - 1)
		return KErrNotReady;
	const TInt idx = (iRxHead + iRxCount) & (KBdN - 1);
	iRxBdl[idx].iAddr = aPhys;
	iRxBdl[idx].iSamples = (TUint16)(aBytes / 2);
	iRxBdl[idx].iFlags = KBdIoc;
	iRxIds[idx] = aId;
	iRxBytes[idx] = aBytes;
	++iRxCount;
	Outb(iNabm + KPiLvi, (TUint8)idx);
	if (iRxRunPending)										// as Start(): never with an empty list
		{
		iRxRunPending = EFalse;
		Outb(iNabm + KPiCr, KCrRpbm | KCrIoce | KCrLvbie);
		}
	return KErrNone;
	}

void TAc97::RxStart()
	{
	iRxTotal = 0;
	iRxOn = ETrue;
	if (iRxCount)
		Outb(iNabm + KPiCr, KCrRpbm | KCrIoce | KCrLvbie);
	else
		iRxRunPending = ETrue;
	iRxPoll.OneShot(NKern::TimerTicks(10));
	}

TInt TAc97::RxStop()
	{
	iRxPoll.Cancel();
	iRxDfc.Cancel();
	TInt part = 0;
	if (iRxOn && iRxCount)
		{
		Outb(iNabm + KPiCr, 0);
		if ((Inb(iNabm + KPiCiv) & (KBdN - 1)) == iRxHead)	// PICB: the samples the current entry still has room for
			part = Max(0, iRxBytes[iRxHead] - 2 * Inw(iNabm + KPiPicb)) & ~3;
		}
	if (iRxOn)
		Kern::Printf("[ac97] recording off: %d bytes", (TInt)iRxTotal + part);
	RxReset();
	return part;
	}

void TAc97::RxPollFn(TAny* aPtr)
	{
	TAc97& a = *(TAc97*)aPtr;
	a.iRxDfc.Add();
	if (a.iRxOn)
		a.iRxPoll.Again(NKern::TimerTicks(10));
	}

void TAc97::PollFn(TAny* aPtr)
	{
	TAc97& a = *(TAc97*)aPtr;
	a.iDoneDfc.Add();
	if (a.iCount)
		a.iPoll.Again(NKern::TimerTicks(10));
	}

class DAc97Pdd : public DSoundScPdd
	{
public:
	DAc97Pdd(TInt aUnit) : iUnit(aUnit) {}
	~DAc97Pdd()
		{
		if (TheAc97 && TheAc97->iTxPdd == this) { TheAc97->Stop(); TheAc97->iTxPdd = NULL; }
		if (TheAc97 && TheAc97->iRxPdd == this) { TheAc97->RxStop(); TheAc97->iRxPdd = NULL; }
		}
	virtual TDfcQue* DfcQ(TInt)				{ return TheAc97->iDfcQ; }
	virtual void GetChunkCreateInfo(TChunkCreateInfo& aInfo)
		{
		aInfo.iType = TChunkCreateInfo::ESharedKernelMultiple;
		aInfo.iMapAttr = EMapAttrFullyBlocking;
		aInfo.iOwnsMemory = ETrue;
		aInfo.iDestroyedDfc = NULL;
		}
	virtual void Caps(TDes8& aCapsBuf) const
		{
		TSoundFormatsSupportedV02 caps;
		caps.iDirection = iUnit == KSoundScTxUnit0 ? ESoundDirPlayback : ESoundDirRecord;
		caps.iChannels = KSoundStereoChannel;
		caps.iRates = KSoundRate8000Hz | KSoundRate11025Hz | KSoundRate12000Hz | KSoundRate16000Hz | KSoundRate22050Hz |
					  KSoundRate24000Hz | KSoundRate32000Hz | KSoundRate44100Hz | KSoundRate48000Hz;
		caps.iEncodings = KSoundEncoding16BitPCM;
		caps.iDataFormats = KSoundDataFormatInterleaved;
		caps.iRequestMinSize = 4;
		caps.iRequestAlignment = 2;
		caps.iHwConfigNotificationSupport = EFalse;
		aCapsBuf.FillZ(aCapsBuf.MaxLength());
		TPtrC8 p((const TUint8*)&caps, sizeof(caps));
		aCapsBuf = p.Left(Min(p.Length(), aCapsBuf.MaxLength()));
		}
	virtual TInt MaxTransferLen() const		{ return KMaxTransfer; }
	virtual TInt SetConfig(const TDesC8& aConfigBuf)
		{
		TCurrentSoundFormatV02 c;
		TPtr8 p((TUint8*)&c, sizeof(c));
		Kern::InfoCopy(p, aConfigBuf);
		if (c.iChannels != 2 || c.iEncoding != ESoundEncoding16BitPCM || c.iDataFormat != ESoundDataFormatInterleaved)
			return KErrNotSupported;
		static const TInt KRates[] = { 7350, 8000, 8820, 9600, 11025, 12000, 14700, 16000, 22050, 24000, 29400, 32000,
									   44100, 48000 };
		if ((TUint)c.iRate >= sizeof(KRates) / sizeof(KRates[0]))
			return KErrNotSupported;
		return iUnit == KSoundScTxUnit0 ? TheAc97->SetRate(KRates[c.iRate]) : TheAc97->RxSetRate(KRates[c.iRate]);
		}
	virtual TInt SetVolume(TInt aVolume)	{ if (iUnit == KSoundScTxUnit0) TheAc97->SetVolume(aVolume); return KErrNone; }
	virtual TInt StartTransfer()
		{
		if (iUnit != KSoundScTxUnit0)
			{
			TheAc97->iRxPdd = this;
			TheAc97->RxStart();
			return KErrNone;
			}
		TheAc97->iTxPdd = this;
		TheAc97->Start();
		return KErrNone;
		}
	virtual TInt TransferData(TUint aId, TLinAddr, TPhysAddr aPhys, TInt aBytes)
		{
		// (never a callback from in here: the LDD counts the transfer as started only after this returns, and faults on an
		// earlier completion)
		return iUnit == KSoundScTxUnit0 ? TheAc97->Queue(aPhys, aBytes, aId) : TheAc97->RxQueue(aPhys, aBytes, aId);
		}
	virtual void StopTransfer()				{ if (iUnit == KSoundScTxUnit0) TheAc97->Stop(); else TheAc97->RxStop(); }
	virtual TInt PauseTransfer()
		{
		if (iUnit == KSoundScTxUnit0)
			{
			TheAc97->Pause(ETrue);
			return KErrNone;
			}
		// the entry being filled goes back once, partly filled (id 0, as the LDD asks of a paused recording); the rest is dropped
		const TBool inFlight = TheAc97->iRxCount > 0;
		const TInt part = TheAc97->RxStop();
		if (inFlight)
			Ldd()->RecordCallback(0, KErrNone, part);
		return KErrNone;
		}
	virtual TInt ResumeTransfer()
		{
		if (iUnit == KSoundScTxUnit0)
			TheAc97->Pause(EFalse);
		else
			TheAc97->RxStart();								// the LDD queues new pieces itself
		return KErrNone;
		}
	virtual TInt PowerUp()					{ return KErrNone; }
	virtual void PowerDown()				{}
	virtual TInt CustomConfig(TInt, TAny*)	{ return KErrNotSupported; }
	void Done(TUint aId, TInt aBytes)		{ Ldd()->PlayCallback(aId, KErrNone, aBytes); }
	void RxDone(TUint aId, TInt aBytes)		{ Ldd()->RecordCallback(aId, KErrNone, aBytes); }
private:
	TInt iUnit;
	};

void TAc97::DoneDfcFn(TAny* aPtr)
	{
	TAc97& a = *(TAc97*)aPtr;
	// entries the engine has moved past: those before CIV, or all of them once it halted on LVI
	const TBool halted = Inw(a.iNabm + KPoSr) & KSrDch;
	const TInt civ = Inb(a.iNabm + KPoCiv) & (KBdN - 1);
	while (a.iCount && (halted || a.iHead != civ))
		{
		const TInt i = a.iHead;
		a.iHead = (a.iHead + 1) & (KBdN - 1);
		--a.iCount;
		if (a.iTxPdd)
			a.iTxPdd->Done(a.iIds[i], a.iBytes[i]);
		else if (!a.iCount)
			Kern::Printf("[ac97] self-test: all entries played (last id %d)", a.iIds[i]);
		}
	}

void TAc97::RxDfcFn(TAny* aPtr)
	{
	TAc97& a = *(TAc97*)aPtr;
	const TBool halted = Inw(a.iNabm + KPiSr) & KSrDch;
	const TInt civ = Inb(a.iNabm + KPiCiv) & (KBdN - 1);
	// a run that has not begun is "halted" too: only entries the engine was given count (iRxRunPending = none yet)
	while (a.iRxOn && !a.iRxRunPending && a.iRxCount && (halted || a.iRxHead != civ))
		{
		const TInt i = a.iRxHead;
		a.iRxHead = (a.iRxHead + 1) & (KBdN - 1);
		--a.iRxCount;
		a.iRxTotal += a.iRxBytes[i];
		if (a.iRxPdd)
			a.iRxPdd->RxDone(a.iRxIds[i], a.iRxBytes[i]);	// queues the next piece, or stops
		if (halted)
			break;											// pieces queued from the callback restarted the engine: look again next time
		}
	}

class DAc97Factory : public DPhysicalDevice
	{
public:
	DAc97Factory()			{ iUnitsMask = (1 << KSoundScTxUnit0) | (1 << KSoundScRxUnit0); iVersion = RSoundSc::VersionRequired(); }
	virtual TInt Install()	{ return SetName(&KAc97PddName); }
	virtual void GetCaps(TDes8&) const {}
	virtual TInt Create(DBase*& aChannel, TInt aUnit, const TDesC8*, const TVersion&)
		{
		aChannel = new DAc97Pdd(aUnit);
		return aChannel ? KErrNone : KErrNoMemory;
		}
	virtual TInt Validate(TInt aUnit, const TDesC8*, const TVersion& aVer)
		{
		if (!Kern::QueryVersionSupported(RSoundSc::VersionRequired(), aVer) || !TheAc97)
			return KErrNotSupported;
		return (aUnit == KSoundScTxUnit0 || aUnit == KSoundScRxUnit0) ? KErrNone : KErrNotSupported;
		}
	};

// SOUND_TEST=1: 1 s of a 440 Hz sine at 48 kHz (X64FillSine440), queued in 32 KB pieces, played
// straight through the engine; the completion DFC logs how many entries finished
void TAc97::SelfTest()
	{
	const TInt KBytes = 48000 * 4;							// 1 s, 16-bit stereo
	TPhysAddr phys;
	if (Epoc::AllocPhysicalRam(Kern::RoundToPageSize(KBytes), phys) != KErrNone)
		return;
	DPlatChunkHw* ch = NULL;
	if (DPlatChunkHw::New(ch, phys, Kern::RoundToPageSize(KBytes), EMapAttrSupRw | EMapAttrFullyBlocking) != KErrNone)
		return;
	X64FillSine440((TInt16*)ch->LinearAddress(), KBytes / 4);
	SetRate(48000);
	for (TInt off = 0, id = 0; off < KBytes; off += 32768, ++id)
		Queue(phys + off, Min(32768, KBytes - off), id);
	Kern::Printf("[ac97] self-test: 1 s of 440 Hz queued in %d entries", iCount);
	Start();
	}

TInt X64Ac97Start()
	{
	NKern::ThreadEnterCS();
	TheAc97 = new TAc97;
	TInt r = TheAc97 ? TheAc97->Init() : KErrNoMemory;
	if (r != KErrNone)
		{
		delete TheAc97;
		TheAc97 = NULL;
		}
	NKern::ThreadLeaveCS();
	return r;
	}

void X64Ac97SelfTest()
	{
	if (TheAc97)
		TheAc97->SelfTest();
	}

DPhysicalDevice* X64Ac97NewFactory()
	{
	return TheAc97 ? new DAc97Factory : NULL;
	}

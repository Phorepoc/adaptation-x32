// Copyright The Phorepoc Authors
// SPDX-License-Identifier: EPL-2.0
//
// xk_diskvol.h -- which part of a hard disk may be drive C: (or the memory card)?
//
// Drive C: belongs to the system: it writes its files there, and formats an empty one at the start (estart.txt:
// FS_FORMAT_CORRUPT). So a disk must never be offered to the file server unless it is ours to use. This function answers
// before anything is registered. It accepts
//   1. a GUID partition table (GPT): only a partition with the NAME "phorepoc-c";
//   2. a classic partition table (MBR): only a disk with exactly ONE partition, of a FAT type;
//   3. no partition table: one FAT volume over the whole disk, or a disk that is empty.
// In 1 and 2 the partition itself must start with a FAT boot sector or be empty. Everything else -- several partitions, NTFS,
// exFAT, BitLocker, ext4, LVM, RAID, a read error, unknown content -- is somebody's data: the disk is left alone completely.
//
// No kernel dependency: tests/diskvol compiles it on the host.

#ifndef __XK_DISKVOL_H__
#define __XK_DISKVOL_H__

struct SXkVolume
	{
	TUint64 iFirst;				// sector
	TUint64 iCount;
	TUint8 iType;				// partition type for the file server
	TBool iEmpty;				// nothing on it: the only case in which it may be formatted
	const char* iWhy;			// for the log, also when refused
	};

// aCount sectors from aLba into aBuf; 0 = done
typedef TInt (*TXkDiskRead)(TInt aUnit, TUint64 aLba, TInt aCount, TUint8* aBuf);

static const TInt KXkVolBufSectors = 128;		// aBuf of XkFindVolume: 64 KB

static inline TUint32 XkLe32(const TUint8* p)	{ return p[0] | p[1] << 8 | p[2] << 16 | (TUint32)p[3] << 24; }
static inline TUint64 XkLe64(const TUint8* p)	{ return XkLe32(p) | (TUint64)XkLe32(p + 4) << 32; }

static TBool XkSame(const TUint8* aBytes, const char* aText)
	{
	while (*aText)
		if (*aBytes++ != (TUint8)*aText++)
			return EFalse;
	return ETrue;
	}

static TBool XkIsFatBootSector(const TUint8* s)
	{
	if (!(s[0] == 0xEB || s[0] == 0xE9) || s[510] != 0x55 || s[511] != 0xAA || s[11] != 0 || s[12] != 2)
		return EFalse;
	if (XkSame(s + 3, "NTFS") || XkSame(s + 3, "EXFAT") || XkSame(s + 3, "-FVE-FS-"))	// (BitLocker's header looks like FAT32)
		return EFalse;
	return XkSame(s + 82, "FAT32") || XkSame(s + 54, "FAT16") || XkSame(s + 54, "FAT12");
	}

static TBool XkIsFatType(TUint8 aType)
	{
	return aType == 0x01 || aType == 0x04 || aType == 0x06 || aType == 0x0B || aType == 0x0C || aType == 0x0E;
	}

// Are aCount sectors from aFirst all zero? A read error is a no.
static TBool XkIsZero(TXkDiskRead aRead, TInt aUnit, TUint64 aFirst, TUint64 aCount, TUint8* aBuf)
	{
	while (aCount)
		{
		const TInt n = aCount > (TUint64)KXkVolBufSectors ? KXkVolBufSectors : (TInt)aCount;
		if (aRead(aUnit, aFirst, n, aBuf) != 0)
			return EFalse;
		for (TInt i = 0; i < n * 512; ++i)
			if (aBuf[i])
				return EFalse;
		aFirst += n;
		aCount -= n;
		}
	return ETrue;
	}

// Empty: the first megabyte (superblocks of ext4, LVM, RAID, btrfs, ZFS lie there) and the end (the second GPT, RAID) are zero
static TBool XkIsEmpty(TXkDiskRead aRead, TInt aUnit, TUint64 aFirst, TUint64 aCount, TUint8* aBuf)
	{
	const TUint64 head = aCount < 2048 ? aCount : 2048, tail = aCount < 1024 ? aCount : 1024;
	return XkIsZero(aRead, aUnit, aFirst, head, aBuf) && XkIsZero(aRead, aUnit, aFirst + aCount - tail, tail, aBuf);
	}

// Is [aVol.iFirst, +iCount) a FAT volume or empty?
static TBool XkUsable(TXkDiskRead aRead, TInt aUnit, SXkVolume& aVol, TUint8* aBuf)
	{
	if (aRead(aUnit, aVol.iFirst, 1, aBuf) != 0)
		return EFalse;
	if (XkIsFatBootSector(aBuf))
		return ETrue;
	aVol.iEmpty = XkIsEmpty(aRead, aUnit, aVol.iFirst, aVol.iCount, aBuf);
	return aVol.iEmpty;
	}

static TUint8 XkTypeForSize(TUint64 aSectors)
	{
	return aSectors > (TUint64)2047 << 11 ? 0x0B : 0x06;	// FAT32 past 2 GB, as a formatter would choose
	}

static TBool XkFindVolume(TXkDiskRead aRead, TInt aUnit, TUint64 aSectors, TUint8* aBuf, SXkVolume& aVol)
	{
	aVol.iFirst = 0; aVol.iCount = 0; aVol.iType = 0; aVol.iEmpty = EFalse;
	if (aSectors < 4096)
		{ aVol.iWhy = "too small"; return EFalse; }
	if (aRead(aUnit, 0, 2, aBuf) != 0)
		{ aVol.iWhy = "its first sectors cannot be read"; return EFalse; }

	TInt used = 0, only = -1;
	TBool gpt = XkSame(aBuf + 512, "EFI PART");
	const TBool table = aBuf[510] == 0x55 && aBuf[511] == 0xAA && !XkIsFatBootSector(aBuf);
	if (table)
		for (TInt i = 0; i < 4; ++i)
			{
			const TUint8 type = aBuf[446 + 16 * i + 4];
			if (type)
				{ ++used; only = i; }
			if (type == 0xEE)
				gpt = ETrue;
			}

	if (gpt)
		{
		aVol.iWhy = "it has a GUID partition table without a partition named phorepoc-c";
		if (!XkSame(aBuf + 512, "EFI PART"))
			return EFalse;
		const TUint64 entries = XkLe64(aBuf + 512 + 72);
		const TUint32 count = XkLe32(aBuf + 512 + 80), size = XkLe32(aBuf + 512 + 84);
		if (size != 128 || count > 1024 || entries < 2 || entries + count / 4 >= aSectors)
			return EFalse;
		for (TUint32 i = 0; i < count; ++i)
			{
			if (i % 4 == 0 && aRead(aUnit, entries + i / 4, 1, aBuf) != 0)
				return EFalse;
			const TUint8* e = aBuf + (i % 4) * 128;
			static const char name[] = "phorepoc-c";
			TInt k = 0;
			while (k < (TInt)sizeof(name) && e[56 + 2 * k] == (TUint8)name[k] && !e[57 + 2 * k])	// (with its zero)
				++k;
			if (k < (TInt)sizeof(name))
				continue;
			const TUint64 first = XkLe64(e + 32), last = XkLe64(e + 40);
			if (first < 34 || last < first || last >= aSectors || last - first < 4095)
				{ aVol.iWhy = "its partition phorepoc-c has impossible limits"; return EFalse; }
			aVol.iFirst = first; aVol.iCount = last - first + 1; aVol.iType = XkTypeForSize(aVol.iCount);
			if (!XkUsable(aRead, aUnit, aVol, aBuf))
				{ aVol.iWhy = "its partition phorepoc-c is neither FAT nor empty"; return EFalse; }
			aVol.iWhy = "the partition phorepoc-c";
			return ETrue;
			}
		return EFalse;
		}

	if (table && used)
		{
		if (used != 1)
			{ aVol.iWhy = "it has several partitions"; return EFalse; }
		const TUint8* e = aBuf + 446 + 16 * only;
		aVol.iFirst = XkLe32(e + 8); aVol.iCount = XkLe32(e + 12); aVol.iType = e[4];
		if (!XkIsFatType(aVol.iType))
			{ aVol.iWhy = "its partition is not of a FAT type"; return EFalse; }
		if (!aVol.iFirst || aVol.iCount < 4096 || aVol.iFirst + aVol.iCount > aSectors)
			{ aVol.iWhy = "its partition has impossible limits"; return EFalse; }
		if (!XkUsable(aRead, aUnit, aVol, aBuf))
			{ aVol.iWhy = "its partition is neither FAT nor empty"; return EFalse; }
		aVol.iWhy = "its only partition";
		return ETrue;
		}

	aVol.iCount = aSectors; aVol.iType = XkTypeForSize(aSectors);
	if (!XkUsable(aRead, aUnit, aVol, aBuf))
		{ aVol.iWhy = "its content is unknown"; return EFalse; }
	aVol.iWhy = "the whole disk";
	return ETrue;
	}

#endif

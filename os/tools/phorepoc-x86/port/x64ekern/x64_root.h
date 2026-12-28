/* Copyright The Phorepoc Authors
 * SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later */

// x64_root.h -- the per-CPU long-mode root tables (design: xe_mmu.cpp, docs X4.3b).
#ifndef X64_ROOT_H
#define X64_ROOT_H

struct SX64CpuRoot
	{
	TUint64*	iPdpt;			// linear address of this CPU's PDPT page (kernel mapping)
	TUint64		iPml4Phys;		// physical address of this CPU's PML4 (the CR3 value)
	};
extern SX64CpuRoot X64_CpuRoot[KMaxCpus];

// Which user memory a CPU can have in its TLB. A change to one process's page tables concerns only the CPUs that have its address space
// loaded, and those on which a thread looks into another process through the IPC alias window (InvalidateTLBForAsid, xmmu.cpp).
// Each CPU writes its own entry only.
struct SX64CpuSpace
	{
	volatile TUint32 iLoaded;		// os asid of the loaded address space + 1; 0 = unknown (start-up, or in the middle of a switch)
	volatile TUint32 iAliases;		// threads of this CPU with a live alias; changed under the MMU lock by threads frozen to the CPU
	} __attribute__((aligned(64)));
extern SX64CpuSpace X64_CpuSpace[KMaxCpus];
TBool X64_LeaveAddressSpaceIfIdle();			// xe_mmu.cpp

// Bootstrap hand-over (xboot.cpp): SSuperPageBase::iReserved[0] = physical, [1] = linear address of
// the root area; CPU n owns two pages there: PML4 at +n*0x2000, PDPT at +n*0x2000+0x1000.
const TInt KX64SuperRootPhys = 0;
const TInt KX64SuperRootLin  = 1;
// ... and the processors the firmware reported (ACPI MADT, enabled local APICs; boot CPU first):
// iReserved[2] = count (0 = no MADT found: uniprocessor), iReserved[3+n] = local APIC id of CPU n.
const TInt KX64SuperCpuCount = 2;
const TInt KX64SuperCpuApicId = 3;
const TInt KX64MaxBootCpus   = 8;

#endif

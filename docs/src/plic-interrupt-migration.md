# Secure PLIC: migrating a claimed interrupt

Program the entire SEC_SRC bitmap before the first nonzero CLAIM, including
any Legacy claims. For secure boot, write SEC_CTRL = 3 to enable and lock
secure routing before enabling interrupts. Verify the configuration by readback.

The first nonzero CLAIM in either mode freezes all SEC_SRC bits until reset,
even if software has not set LOCK. Empty claims do not freeze the bitmap.
This fallback does not set SEC_CTRL.LOCK or lock the routing mode. Completing
all interrupts does not make SEC_SRC writable again.

## Delivery and completion

In secure mode, IE controls which contexts can claim future requests. A
nonzero CLAIM records the owning context for that source. Clearing IE takes
effect immediately and reads back as zero. It does not revoke the right to
complete an existing claim. Re-enabling IE before completion is allowed.

Secure COMPLETE checks the full ID in bits 30:0, the owner's valid bit and
context, and bit 31 against the frozen SEC_SRC flag. A rejected write sets
SEC_STATUS[0] and leaves the owner and gateway unchanged. Only an accepted
completion releases that source and clears its owner. It never changes IE.
The context is selected by MMIO address, so the platform must protect access
to each context and to the security registers.

For example, configure IRQ 10 as secure. After context 0 claims it, clear
IE[10] in context 0 and set it in context 2. Context 2 cannot complete that
claim. Context 0 can still write `0x8000000A` to its COMPLETE register.
The next request can then be claimed by context 2. An IE readback of zero
does not mean the old handler has finished. Synchronize before revoking the
old handler's access to its COMPLETE register.

Legacy COMPLETE still checks the writing context's current IE. To prevent
a change of completion rules mid-service, a SEC_CTRL write changing mode
in either direction is ignored in full (including the lock bit) while any
claim is outstanding. Locking the current mode remains allowed. Quiesce new
claims, drain existing claims, then retry the mode change and read it back.
A pending but unclaimed interrupt does not block a mode change.

## Register interface (offsets from PLIC base)

| Offset | Access | Meaning |
| --- | --- | --- |
| `0x4000 + 4 * (id / 32)` | RW until frozen | `sec_src`, bit `id % 32`. ID 0 is reserved. A set bit denotes a secure source. |
| `0x4100` | RW until locked | `sec_ctrl`: bit 0 selects secure routing; mode changes require all claims to retire. Bit 1 locks routing and SEC_SRC until reset. |
| `0x4E00` | W1C | `sec_status[0]` records a rejected completion when ownership checks apply. |

The proposed bitmap at `0x4200` and the former per-context snapshot at
`0x4600 + 8 * context` are not implemented.
These offsets are reserved and read as zero. Save each nonzero CLAIM ID
in the interrupt handler's own frame. For secure COMPLETE, write the ID in
bits 30:0 and its configured SEC_SRC flag in bit 31. Handlers without access
to SEC_SRC can use the platform's fixed interrupt map.

## TODO: exceptional recovery

Normal migration assumes a responsive owner. Define a separate trusted
recovery protocol for a failed or revoked owner, including device quiescence
and draining stale completions. There is no timeout-based release or forced
transfer of ownership in this change.

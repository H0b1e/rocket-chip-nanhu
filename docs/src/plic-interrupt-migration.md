# Secure PLIC: migrating a claimed interrupt

In secure mode, a nonzero CLAIM records the context and security bit for that
source. The context is selected by the MMIO address; the platform must protect
access to each context and to the security registers. A different context
cannot take over an existing claim by enabling the source.

Clearing an enable (IE) bit has two effects for an outstanding owner:

1. The source immediately stops participating in that context's arbitration.
2. The IE bit still reads as one, with a deferred clear, until the original
   context issues an accepted COMPLETE with the matching security flag.
   That operation releases the gateway, clears ownership and commits the IE
   clear together. Rejected completions leave all three unchanged.

All other IE bits in the write are handled independently. While a clear is
pending, writes to the held bit, including writing one, do not cancel it.
To re-enable the old context, wait for retirement and write one again.
Serialize updates to the same IE word and use a software shadow of requested
enables: a read taken before retirement can be stale if written back after it.

## Register interface (offsets from PLIC base)

| Offset | Access | Meaning |
| --- | --- | --- |
| `0x4200 + 4 * (id / 32)` | RO | `disable_pending`, bit `id % 32`. One means the source's owner requested a clear and still owes a COMPLETE. Bit 0 of the first word is reserved. |
| `0x4E00` | W1C | `sec_status[0]` records a rejected completion when ownership checks apply. |

The former per-context claim snapshot at `0x4600 + 8 * context` is removed.
These offsets are reserved and read as zero. Save each nonzero CLAIM ID
and its corresponding security flag in the interrupt handler's own frame.
Write the ID in bits 30:0 and the claim-time security flag in bit 31 of
COMPLETE. Do not infer the flag from a later, potentially changed configuration.

For IRQ 10, after context 0 claims it, clear IE[10] in context 0 and set it
in another eligible context. Bit 10 at 0x4200 is set if the clear is deferred.
The new context may not complete the old request. Once context 0 completes,
its IE[10] and the pending-clear bit both read zero. A subsequent interrupt
can be claimed by the new context.

Legacy mode does not initiate deferrals. An existing deferred clear still
requires its original owner and security flag even if secure routing is
subsequently disabled. Keep routing policy stable during migration.

## TODO: exceptional recovery

Normal migration assumes a responsive owner. Define a separate trusted
recovery protocol for a failed or revoked owner, including device quiescence
and draining stale completions. There is no timeout-based release or forced
transfer of ownership in this change.

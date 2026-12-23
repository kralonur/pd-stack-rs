# Controller guide

[← Back to the overview](../README.md)

What a driver has to do when it implements `pd_phy::Phy` for a USB PD controller.
The documentation of the traits has the details of every method.

## Timing

- Return the GoodCRC end-of-packet time from `transmit` and in
  `Received::acknowledged_at` for each acknowledged frame. Use the same
  monotonic clock as `pd_phy::Instant`. If the controller lacks timestamps,
  sample at the earliest reliable observation, not after draining the FIFO.
  A delayed driver return does not extend a response window. A frame
  acknowledged before the deadline can still be processed after it.
- Timestamping cannot make up for slow hardware: meet GoodCRC, standby,
  response and VCONN deadlines on the wire. For `TxMode::StartAms`, which only
  a sink uses, recheck SinkTxOK immediately before submission. Never gate
  responses, retries or recovery on Rp.
- Choose retries from each outgoing header, not the partner's revision or
  the received GoodCRC. For controllers without offload, use
  `pd_phy::software::good_crc` with the port's `Roles` to construct
  acknowledgments (including duplicates) and `software::transmit` for matching and bounded retries.
  The driver still sends the acknowledgment, checks CRC, times each attempt
  and retains incoming traffic. Do not combine hardware and software retries.
- If an SOP frame arrives before a transmission is complete, return
  `TxError::Discarded` and that frame from the next `receive`. Do this for
  repeated frames as well. The engine submits its own frame once more if only
  a repeat got in the way.
- Deliver acknowledged messages in wire order, even duplicates, ignored
  chunks and late cable replies. The engine compares consecutive MessageIDs
  independently for SOP, SOP′ and SOP″. A matching SOP data role (except on
  GoodCRC) returns `Error::DataRoleConflict`; perform Type-C Error Recovery.
- Extended messages use chunks by default. Opt in with
  `Phy::supports_unchunked` only if the controller can handle full 264-byte
  frames and suppress retries for unchunked blocks over 26 bytes. The first
  acknowledged Request and the source offer select the SOP format together.
  Soft Reset preserves it; Hard Reset reopens negotiation. Extended cable
  messages always use chunks.

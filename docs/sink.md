# Sink guide

[← Back to the overview](../README.md)

How to turn a port into a USB PD sink with `pd-sink`: a device that takes power.
The [controller guide](controller.md) describes the driver below it.

## Integration

1. Implement `pd_phy::Phy` and `pd_phy::SinkPhy` and provide an `embassy-time` driver. `receive` must be cancel-safe: if a timer wins, an already acknowledged frame must still be retrievable. Sample Rp promptly in `sink_tx_ok`; return false if it cannot be measured.
2. Describe the port in `pd_sink::Config`. Start `spr` with a fixed 5 V sink PDO. Leave `epr` empty and the extended EPR PDP fields zero for SPR only. For EPR, supply the additional PDOs **without** zero padding, ending in an EPR AVS APDO. Set each enabled mode’s minimum, operational and maximum PDP in watts. Leave `battery_info` zero for no local batteries. Otherwise set the fixed count in the low nibble and the hot-swappable slot count in the high nibble, and implement `Policy::battery`. Fixed batteries must be present at startup. A source may withhold PPS and AVS from a sink that does not claim them in `extended.sink_modes`. PPS in `spr` and AVS in `epr` claim support automatically. To use SPR AVS without EPR, set `sink_modes::AVS` yourself: it no longer has a sink PDO.
3. Implement `pd_sink::Policy`. Choose a safe operating point from `Capabilities::offers()` with `request` or `request_up_to`. Returning `None` falls back to 5 V with Capability Mismatch. The engine checks the latest source offer, wire encoding and mode-specific PDP, including the worst-case variable voltage. It limits PPS-to-PPS current changes to ±500 mA. **The policy still owns the electrical limits of the load**: check supported voltages, current, derating and transients. The advertised sink PDOs are not a hardware interlock.
4. On Type-C attach, run `pd_sink::run(&mut phy, &mut policy, config)` in the sink/UFP role. Race this future with detach. On detach or terminal error, remove the negotiated load and handle Type-C recovery outside the stack. A loss of VBUS is a detach, except after `Event::HardReset`: until VBUS has returned or the next `Contract` has formed, it belongs to the reset, so keep the engine running. `Error::NoResponse` is not a fault: the source has no PD, so stay at Type-C current until detach.

`Policy::event` runs on the protocol path. At `Transition { request, standby }`
(Accept), reduce the load as required. Apply any additional standby limit
within 15 ms: 500 mA in PD 3.x or 2.5 W in PD 2.0. This is a ceiling, never
permission to draw more. Even with no standby, respect current reductions.
Only increase the load at `Contract` (PS_RDY). Return to the default load on
`HardReset`. Before the first PS_RDY, including after Hard Reset, the engine
ignores partner VDMs and extended VDMs without requesting more chunks.

## Policy scheduling

Keep callbacks short. For a separate application task, use a
cancel-safe channel receive in `Policy::command`; never wait on a full event
queue inside a callback. While waiting for responses, retries or permission to
transmit, the engine retains one pending command and revalidates it in Ready.
A local hard reset preempts these waits.

- If SinkTxOK stays blocked for 100 ms or drops before submission
  (`TxError::Deferred`), `Deferred(command)` returns the unsent command to
  policy. This local wait budget is not a PD timer. The command
  consumes no MessageID and is not replayed. A prerequisite cable reset may
  already have completed. A protocol-layer discard instead consumes an ID
  and can report `Interrupted`. Periodic PPS/EPR maintenance stays due.
- A `Wait` with a contract schedules a retry by default. Return false from
  `Policy::retry_after_wait` to choose the next request yourself. After a
  Wait or Reject to a Request, local AMSs wait at least 100 ms, even across
  source-initiated renegotiation. A fresh offer cancels the pending retry.
  To meet the 15 ms response deadline, the engine answers the new source AMS
  immediately rather than waiting out the holdoff.
  This interprets the 100 ms Wait rule (§§7.9.2.2, 7.31.4.1) as applying to
  sink-initiated requests; the text does not explicitly exempt new offers.
- In PD 3.x, the delay alone does not permit repeating a rejected Request.
  Choose a different RDO or use `GetSourceCapabilities`. After two distinct
  rejections without a new contract or offer, the engine requires fresh
  capabilities instead of keeping an unbounded rejection history.
- SOP `SoftReset` preserves the supply and requires fresh negotiation. A
  further protocol error before negotiation finishes escalates to Hard Reset.
  Before initial capabilities, a reset's revision applies only to its Accept.
- With no capabilities, the engine waits 465 ms from VBUS presence on each
  attempt. It sends one Hard Reset and up to two retries before returning
  `Error::NoResponse`. Evaluating a valid new offer clears this counter.
  A plain 5 V charger keeps VBUS up through each reset, which adds 685 ms
  per attempt: expect `NoResponse` about 3.9 s after attach. A source that
  has made an offer must cycle VBUS, or the engine returns `VbusTimeout`.
- The first of these resets is optional. A PD source answers it by cutting
  VBUS, so a device without another supply can return false from
  `Policy::reset_silent_source` to stay at Type-C current and keep
  listening. The engine asks again every 465 ms. After any Hard Reset the
  retries are mandatory and policy is no longer asked.
- A source may also refuse every Request, because it has no power left. After
  the fourth refusal without a contract in between, the engine stays at Type-C
  current and waits for a new offer.

## Power and information requests

Use `Capabilities::request` for an exact fixed, variable, battery, PPS or AVS
demand. `highest_fixed(voltages, current, mismatch)` selects the highest
fixed rail in an inclusive voltage range that supports the full requested
current. Only use it if the load accepts **every** voltage in the range.
For a flexible load, `request_up_to(position, voltage, ceiling, mismatch)`
selects the highest positive current within the source offer, sink PDP and
caller’s ceiling. It rounds current down to a wire step (10 mA fixed, 50 mA
PPS/AVS), never changes the voltage or position, and rejects range supplies.
`Request::voltage()` and `current()` describe the request, not measured output.
A power-limited PPS source may deliver less. Check `valid_step_from(active)`
before changing PPS settings.

Variable and Battery requests accept the entire advertised voltage range.
The engine checks Variable power at maximum voltage and Battery current at
minimum voltage, rejecting a range that includes zero or would require more
than 5 A. This is an absolute ceiling, not cable detection. The source must
limit offers to the cable; policy must enforce lower local limits.

`GetSourceCapabilities` evaluates a new offer in the current mode. In contrast,
`GetEprOffer` in SPR and `GetSprOffer` in EPR return informational PDOs without
calling `select`, sending a Request or replacing the active offer. Inspect them
with `SourcePdo::list`; it skips padding without renumbering positions. Use
`SinkPdo::list` for the results of `GetSinkCapabilities`. Read device flags
with `SinkFixed::first`; only a fixed 5 V supply at position 1 qualifies.

The sink accepts older PPS advertisements with a 3.3 V minimum, but does not
request below 5 V (Tables 6.13–6.14). It does not silently raise the voltage.
`Demand::LegacyPps` takes the range of an older source as it is: below 5 V, or up
to a maximum that PD 3.3 does not know, such as 5.9 V. A new sink should not
depend on that.

In SPR, the engine schedules PPS maintenance 4 s after the Request GoodCRC,
leaving margin before the 10 s maximum. Status queries, delayed PS_RDY and refused changes
do not move the established setting’s deadline. If the active RDO has been
rejected or is no longer valid, maintenance asks for fresh capabilities
instead of replaying it. In EPR, 375 ms of SOP inactivity makes a keep-alive
due. Acknowledged SOP traffic, even a duplicate, restarts the idle interval.
Once the keep-alive is sent, ignored traffic cannot extend the 40 ms wait
for its acknowledgment.

An EPR-capable sink can preview EPR even if the source did not advertise
support. Actual `EnterEpr` requires an explicit SPR contract and mutual EPR
support. After entry acknowledgement, `EnterFailed` reports the reason and
leaves the sink in SPR; the engine does not automatically retry. In EPR even
an SPR object uses EPR_Request. Negotiate position 1–7 before `ExitEpr`.
After entry or exit, the complete offer for the new mode must arrive within
465 ms. Each requested chunk has its own 27 ms timeout, but chunk requests
do not restart the capability wait.

Partner queries return owned results. `QueryTimeout` means no answer;
`NotSupported` means do not repeat the query unless the partner advertises
a relevant change. For capability queries, `Rejected` is valid for
EPR_Get_Source_Cap and for PD 2.0 Get_Sink_Cap. PD 2.0 does not define
Not_Supported. Unexpected replies trigger recovery rather than a negative
query result. An unrelated chunk cannot start a transfer in place of the
expected reply.

- Read revision, manufacturer, source information, extended source
  capabilities and Status. `GetPpsStatus` requires an active PPS contract.
  Older 3.x messages may omit SIDO2, the EPR PDP or one or both Status
  Power fields. Missing fields are not zero. `as_bytes()` on Status and
  extended capabilities returns only the known bytes actually received.
- Use `SourceCapsExtended::batteries()` to enumerate fixed and hot-swappable
  slots. Pass the same `BatteryRef` to `GetBatteryCapabilities`,
  `GetBatteryStatus` or `GetBatteryManufacturerInfo`. Capability capacities
  distinguish absent, unknown and measured values in 0.1 Wh. A present
  battery can have zero remaining charge.
- On `Event::Alert`, policy can use `changed_batteries()`, `wants_status()`
  and the update flags to choose follow-up queries. No scan runs implicitly.
- To report local events, implement `Policy::status` with a valid seven-byte
  `Status::new` snapshot and capture a `SinkAlert` at detection. Battery
  alerts must reference advertised slots.
  Submit it with `SendAlert`. Clear only the flags acknowledged by
  `AlertSent` and `StatusSent`, independently, preserving newer changes.
  `AlertFinished` ends the normal response window, even if the source never
  asked for Status. Missing or invalid local Status declines Get_Status.

## Partner and cable discovery

1. Use `DiscoverIdentity` for the partner (SOP). To answer identity requests,
   supply `Policy::identity` with the correct connector and USB capability.
   Without it the engine returns a structured NAK. For the cable, first
   acquire VCONN with `SwapVconn`. This does not change VBUS or data roles.
   The PHY must opt in with `VCONN_SWAP`, verify switching, support SOP′ and
   remove VCONN on hard reset, detach and error recovery. Taking VCONN at
   the partner's request additionally requires `Policy::accept_vconn_swap`;
   relinquishing it on request is mandatory.
   On a partner identity ACK, inspect `Identity::ufp_vdo()` and `dfp_vdo()`
   separately for USB capabilities, speed, lane count and alternate modes.
   `ufp_power()` decodes the second legacy UFP VDO, not the padding that
   newer dual-role ports place before the DFP VDO.
2. After `VconnSource(true)`, `DiscoverCable` waits for stabilization and
   SinkTxOK, synchronizes SOP′ with Soft_Reset and requests identity. Both
   plugs share a PD revision but have separate MessageIDs and synchronization.
   SOP traffic takes priority. Cable traffic does not refresh the source
   watchdog. A malformed plug reply or unexpected Reject reports
   `Interrupted` and resets that plug only. A failed plug reset reports
   `CableSyncFailed` (no GoodCRC, missing Accept or invalid response)
   before a mandatory Hard Reset.
3. For a modal identity, call `DiscoverSvids` for that target until
   `Svids::more()` is false. Retain only IDs of interest from `iter()`.
   A cable can repeat its last full page: compare pages and bound retries
   in policy. Only a completed list enables `DiscoverModes`. IDs are tied
   to the target and discovery pass; discard them on invalidation, reset,
   VCONN loss or detach. Do not reuse them on another port. Respect NAK
   and wait at least 50 ms before retrying BUSY. ACKs retain raw objects.
4. `CableIdentity` interprets current, voltage, EPR support and controller
   presence according to the PD, SVDM and cable VDO versions. `details()`
   reports the connector, latency and termination codes. `active_cable()`
   exposes temperatures, SBU connections, idle power and USB capabilities
   on supported two-VDO layouts. Unknown layouts retain raw VDOs without
   granting SOP″ access. Ratings are informational,
   not permission to increase the load. Query PD 3.x cable manufacturer data
   on SOP′. Active cables also support queries for revision on SOP′ and
   Status (including thermal shutdown) per plug. Far-plug Status requires
   `Phy::SOP_DOUBLE_PRIME` and a confirmed second controller.

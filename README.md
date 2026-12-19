# usbpd-sink-rs

A USB Power Delivery stack for sinks, sources and dual-role ports, targeting
**USB PD Release 3.3, Version 1.0**, with fallback to PD 2.0. SPR, PPS, AVS and
EPR up to 240 W; power, data, VCONN and fast role swaps; Alternate Modes, USB4
entry and Data Reset; transport for authentication, firmware update and vendor
data. Rust 2024, `no_std`, no allocator. This is an initial implementation,
tested in simulation only. It is not a certified stack or a drop-in replacement
for another USB PD API.

| Crate | Responsibility |
| --- | --- |
| `pd-message` | Parse and encode frames between SOP and CRC. Inspect PDOs, RDOs, VDMs and status blocks without an async runtime. |
| `pd-phy` | Async controller interface, timing contract and optional software GoodCRC and retry helpers. |
| `pd-sink` | Sink policy engine: negotiation, PPS and EPR maintenance, discovery, watchdogs and reset recovery. |
| `pd-source` | Source policy engine: power rules, advertising, supply sequencing, cable discovery, EPR entry, collision avoidance and reset recovery. |
| `pd-drp` | Dual-role port: both engines on one connector, joined by Power Role Swap and Fast Role Swap. |
| `pd-protocol` | SOP, SOP′ and SOP″ protocol layer and the message exchanges both engines share. An implementation detail; use it through the engines. |

Each engine is one future per attachment: start it on Type-C attach, drop it on
detach. `pd-sink` and `pd-source` keep their power role as long as the port is
attached, but can still exchange data roles. A port that can be either has two
choices: let Type-C attachment decide which engine to run, or use `pd-drp` to
change the power role while attached.

## Integrating a sink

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

## Integrating a source

1. Implement `pd_phy::Phy` and `pd_phy::SourcePhy`. `set_rp` presents the Type-C
   Current, SinkTxNG or SinkTxOK. The engine decides when. A cable with an
   e-marker, and so any offer above 3 A or EPR through a detachable cable, also
   needs `VCONN_SWAP` with a working `set_vconn`. Implement
   `transmit_cable_reset` if the controller has it.
2. Implement `pd_source::Supply` for the power stage. The engine calls `vbus_on`,
   `transition` and `vbus_off` in the order and at the times that the
   specification requires, and gives up with a Hard Reset if `transition` takes
   too long. **Over-current, over-voltage and thermal protection stay in your
   hardware and application.** Report a fault with `Command::HardReset`, or drop
   the engine and cut VBUS.
3. Describe the port in `pd_source::Config`: maximum and guaranteed PDP, EPR
   support and how the cable is attached. `CableConnection::Marked` means that
   Type-C detected Ra. The engine then supplies VCONN, asks the plug for its
   rating and stays within 3 A until it answers.
4. Implement `pd_source::Policy`. `offer` returns what the port can supply now.
   `Offer::standard` builds the offer that the power rules of §3.2 require for a
   rating. `Offer::new` checks one of your own.
5. On Type-C attach as a source, call
   `pd_source::run(&mut phy, &mut supply, &mut policy, config)` in the source/DFP
   role. On detach or an error remove VBUS and VCONN and handle Type-C
   recovery. A partner without PD is not an error: `Event::NoPartner` reports
   it, VBUS stays at 5 V and the engine keeps offering at a low rate.

```rust,ignore
impl Policy for Charger {
    fn offer(&mut self) -> Offer {
        let rating = Rating {
            maximum: Milliwatts(65_000),
            guaranteed: Milliwatts(65_000),
            present: Milliwatts(65_000),
            avs: true,
            pps: true,
            epr: false,
        };
        Offer::standard(rating).expect("valid rating")
    }

    fn event(&mut self, event: Event) {
        // Contract(request), Refused(..), HardReset, Alert(..), ...
    }
}
```

What the engine does without being asked:

- It answers a Request that is outside the offer with Reject, or with a Hard
  Reset where the specification demands one. `Policy::evaluate` only sees
  requests that fit, and can still refuse them. Wait is sent only if the sink
  has a contract to fall back on; otherwise the sink gets Reject, and the
  engine waits for `Command::UpdateOffer`.
- The first offer has neither PPS nor AVS. After the first contract the engine
  reads the sink's modes and offers what the sink can use. A sink that does
  not say gets PPS only (§3.2.4).
- It offers again when the cable turns out to carry more, and when a sink
  reports Capability Mismatch and `Policy::offer` now returns something else.
  It does not poll the policy otherwise: send `UpdateOffer` when the available
  power changes. Before reducing it, send
  `SourceAlert::REDUCING_CAPABILITIES`, which needs `Policy::status`, and leave
  the sink two seconds.
- In EPR Mode a port with at least 100 W available offers 5 A at 20 V, even if
  its SPR offer is lower (§3.2.5.3, rule 4). `Supply` must be ready for that.
- It grants EPR Mode only with a cable that reported 50 V, 5 A and EPR
  support, or a captive cable declared as such. If the sink takes VCONN before
  the plug was identified, an EPR port takes it back to ask (§7.31.18.4).
  `Policy::enter_epr` can refuse. `Command::ExitEpr` first moves the sink to an
  SPR supply.
- After 13.5 s of silence in a PPS contract or 875 ms in EPR Mode it sends a Hard
  Reset. After a Hard Reset it waits for up to 5 s for the partner, tries twice
  more, and then returns `Error::NoResponse` if that partner had used PD.
- Faults on SOP′ stay there: Soft_Reset to the plug, then Cable Reset. The
  contract with the sink is not affected.

A command that the sink's own traffic displaces before it is sent stays queued,
also through a Soft Reset. A Hard Reset drops it.
`Command::Query` covers everything a source may ask its partner or cable.
`Event::Reply` carries the answer. The notes below on information requests and
discovery describe the sink, but the responders and queries are shared code and
behave the same in a source.

## Ports that change roles

**Data roles.** A sink attaches as UFP and a source as DFP. To let them
exchange these roles, set `Phy::DATA_ROLE_SWAP`, implement `Phy::set_roles`,
which changes what the PHY puts into its GoodCRC, and set Dual-Role Data in the
first sink PDO or in `pd_source::Config`. `Policy::accept_data_role_swap`
decides about the partner's wish, `Command::SwapDataRole` expresses your own,
and `Event::DataRole` reports every change. USB starts again after a swap. A
Hard Reset restores the roles of the attachment.

**Power roles.** `pd_drp::run` needs a `DualRolePhy`, a `pd_drp::Supply`, and one
type that implements the policies of both crates and `pd_drp::Policy`.
`PowerEvent` tells what happens to VBUS besides the events of the engines. Its
documentation states what the load and detach detection have to do in each
phase. `Command::SwapPowerRole` exists in both roles.
`Policy::accept_power_role_swap` answers the partner and rejects by default.
After a swap the new source offers and a new contract is negotiated, while
VCONN and the data roles stay where they are. A new source that does not source
VCONN cannot ask the cable, so it offers 3 A at most until it has taken VCONN
and identified the plug. An EPR source does that by itself; for another one send
`Command::SwapVconn`. In EPR Mode a power role swap is not allowed.

**Fast Role Swap** keeps VBUS alive when the source loses its power. It depends
on hardware that acts without the engine: the new source's power path must
react to the signal within microseconds. A source that may need rescue
announces the current in its first sink PDO
(`SinkFixed::with_frs_current`) and sends `Command::FastRoleSwap` when its
power fails, unless its hardware signals by itself: then the PHY reports it. A
sink that can help sets `SinkPhy::FAST_ROLE_SWAP` and accepts in
`Policy::accept_fast_role_swap`; `PowerEvent::FastSwapReady` then says when to
hold the power ready.

A swap that stops halfway leaves both ports without a clear source. The engine
then returns `Error::SwapFailed` or `Error::SupplyTimeout`, and the application
performs Type-C Error Recovery, as the specification requires. A Fast Role Swap
is only over with the next contract: until then an unexpected message ends it in
the same way (§10.4.2).

**VCONN.** A port that has handed VCONN over at its partner's request asks for it
again after 100 ms as DFP and 500 ms as UFP at the earliest (§7.31.4). A partner
that answers Not_Supported to VCONN_Swap leaves VCONN to this port (§7.13).
If VCONN does not come up when a source starts, the port keeps the role, offers
3 A at most and tries again every second in a PD 3.x contract. In PD 2.0 and as a
sink it does not: it would hear nothing meanwhile and could not make its partner
wait. There `Command::SwapVconn` helps, or a Hard Reset. If VCONN fails in the middle
of a swap, a Hard Reset follows. After that the engine starts no swap of its own
accord that needs VCONN from this port, and refuses to take it.
`Command::SwapVconn` tries again, at the price of another Hard Reset if it fails.

A plug that does not cooperate costs a Hard Reset as well while this port is UFP
(§9.2.26.2.4). That happens once: from then on, only a DFP asks this plug again.
A cable that seems to have no plug gets no Soft_Reset from a UFP at all.

## Alternate Modes, USB4 and Data Reset

The engines know when a mode may be entered, who may do it and what ends it.
What a mode does with the pins, such as DisplayPort, is up to the application.

- The DFP discovers identity, SVIDs and modes, then sends
  `ModeCommand::Enter(svid.enter(position))` to the partner, or to a cable plug
  by adding the plug. `ModeEvent` reports entry, failure, exit, Attention, the
  answers to SVID-specific commands, and vendor messages.
- A UFP lists its modes in `Policy::modes` and in its identity. It decides in
  `Policy::enter_mode`, which has to make the pins ready before it returns
  `Entered`, and in `Policy::svid_command`.
- Every entered mode is followed by `ModeEvent::Exited` when it ends: by
  command, or because of a Hard Reset or Data Reset. Soft Reset and power
  role swaps do not end modes. No data role swap happens while one is active.
- `Command::EnterUsb` asks the partner or an active cable to enter USB 2.0, USB
  3.2 or USB4. As UFP, `Policy::enter_usb` answers.
- In PD 3.x only the answer may follow a request to a mode, an SVID or an
  identity. Any other message ends in a Soft Reset (Table 7.1), except for a DFP
  that has just sent Enter Mode: it gives up the mode and answers. The answer to
  an earlier vendor message or payload may come meanwhile; the policy gets it
  afterwards. In PD 2.0 either side may interrupt, only the DFP sends
  SVID-specific commands, only the UFP sends Attention, no more than ten in ten
  seconds, and a UFP answers NAK where PD 3.x allows BUSY.
- `Command::ResetData` restarts USB and the cable without touching VBUS. Both
  sides need `Policy::supports_data_reset`, and USB4 ports must have it. It takes
  a PHY with `VCONN_SWAP`, except in a sink that stays the UFP.
  `Event::DataReset` tells a DFP when to disconnect and reconnect the data
  lines. If it cannot finish, the engine returns `Error::DataResetFailed`:
  perform Type-C Error Recovery.

## Authentication, firmware update and vendor data

USB Type-C Authentication, USB PD Firmware Update and extended vendor messages
have their own specifications. PD only carries their data, up to 260 bytes at a
time, and so do the engines, to the partner and to a cable plug:

- Let `Policy::payload` return the data, then send `Command::SendPayload`.
  `Event::PayloadSent` or `Event::PayloadFailed` tells how it went.
- `Policy::payload_received` gets each complete block and decides: reply at once
  with what `Policy::payload` returns, reply later by command, or answer
  Not_Supported, which is the default. Data from the other side is untrusted.
- The engines do not wait for the answer to a request. The protocol inside
  defines how long that may take.

## Timing and scheduling

### Controller timing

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

### Sink policy scheduling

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

## Sink power and information requests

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

The sink accepts older PPS advertisements with a 3.3 V minimum, but never
requests below 5 V (Tables 6.13–6.14). It does not silently raise the voltage.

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

## Scope and verification

The PD 2.0 V1.3 fallback covers Type-C negotiation, legacy timing and
responses, Ping and offers without APDOs. On a PD 2.0 link only the DFP
starts discovery, and the sink never asks for a VCONN swap.
A Rev 3.x header does not identify a specific release: the sink can select an
explicitly offered legacy 12 V rail, but never assumes one is present. The
source never offers 12 V, which R3.3 forbids.

The minimum supported Rust version is 1.94.

Role swaps, modes, USB4 and Data Reset are optional features that a port
declares. A port without them is complete, and answers as the specification
requires if asked for them. Structured discovery uses SOP′ only, never SOP″,
as §8.7.1.2 demands. BIST carrier generation requires PHY support. BIST Test
Data Mode suppresses all messages except GoodCRC until a local or remote Hard
Reset.

Not included: a controller driver, the electrical and pin configuration of an
Alternate Mode or of USB, the Type-C attach state machine, and what the
payloads of authentication, firmware update and vendor messages mean.

The audit used USB PD R3.3 V1.0 (especially §§3.4, 6.4–6.5, 7.30–7.31,
8.5–8.7 and 9.1–9.2), for the source also §§3.2, 4.4–4.6 and 7.9, for role
swaps §§4.3, 7.10–7.13 and chapter 10, and the companion PD 2.0 V1.3
specification. The tests use synthetic frames and a
virtual clock. One sink test, in `pd-sink/tests/captures/`, replays 25 consecutive recorded SOP frames:
five PPS changes and five status queries across both MessageID wraps. The
capture starts mid-session, so the initial offer and contract are synthetic.
The test checks transmitted bytes and policy events using recorded frame
intervals, not measured GoodCRC timing. The full capture is not required.

`pd-drp/tests/loopback.rs` connects the real engines, with fixed or changing
roles, over a simulated wire, cable plug and power stage. A referee checks
every message, voltage, load step and deadline against the specification while
frames, GoodCRCs and Hard Resets get lost, VCONN fails and both applications
send random commands. `LOOPBACK_SEEDS=2800` runs more random sessions;
`LOOPBACK_SEED=44 LOOPBACK_TRACE=1` repeats one with a trace.
`LOOPBACK_PAIRS=1` starts every operation at many moments of every other one, at
best with `--release`; without it, a small share of these cases runs.
Both ends come from this repository, so a shared misreading of the
specification would not show. `pd-drp/tests/swap.rs` therefore checks one port
against scripted frames and the timer values of the specification, as the tests
of the other two crates do.

This is not a compliance suite. Before deployment, verify controller timing
and GoodCRC, charger and cable interoperability, detach/reconnect, power
transitions and memory use on the target.

```sh
cargo fmt --all -- --check
cargo check --workspace --locked
cargo check --workspace --locked --target thumbv6m-none-eabi
cargo clippy --workspace --all-targets --locked -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --locked --no-deps
cargo test --workspace --locked
```

### Host fuzzing

The optional `pd-fuzz` targets use cargo-fuzz and nightly Rust. Neither the
fuzzer nor the mock clock is enabled in normal builds. `frames` checks parsing,
encoding and chunk reassembly. `negotiation` starts with a synthetic PPS
Request and varies SOP frames, timing and hard resets. It checks outbound
MessageIDs and requires a matching, timely Accept and PS_RDY before each
contract. It also checks that an expired Request or transition cannot be
rescued by a late frame or downgraded to a Soft Reset. `source` drives a
source from attach with a partner and cable that follow the protocol, send raw
frames or lose GoodCRCs, and with local commands and delays. It checks that the supply only moves to an operating point that was
advertised, requested and accepted, that PS_RDY follows in time and only once
the supply settled, and that nothing is sent without VBUS. `dual` does the same
for a dual-role port with modes, USB4, Data Reset and payloads. It checks the role bits and
MessageIDs of every message, that Rp and VBUS only separate in a Fast Role Swap,
and that events and commands belong to the present role. See the target headers
for the input formats.

```sh
cargo install cargo-fuzz --locked
cargo clippy --locked -p pd-fuzz --features fuzzing --all-targets -- -D warnings
cargo +nightly fuzz run --features fuzzing frames -- -runs=1000000 -max_len=265
# Seed a successful Accept / PS_RDY sequence before mutating it.
mkdir -p fuzz/corpus/negotiation
printf '\002\243\003\002\246\005' > fuzz/corpus/negotiation/contract
cargo +nightly fuzz run --features fuzzing negotiation -- -runs=1000000 -max_len=256
# Seed a 5 V / 3 A Request from a source on a captive EPR cable.
mkdir -p fuzz/corpus/source
printf '\001\006\202\020\054\261\104\020\140\040' > fuzz/corpus/source/contract
cargo +nightly fuzz run --features fuzzing source -- -runs=1000000 -max_len=400
# Seed a contract as a source with Fast Role Swap and a cable plug.
mkdir -p fuzz/corpus/dual
printf '\007\240\074\000\074\000\140' > fuzz/corpus/dual/contract
cargo +nightly fuzz run --features fuzzing dual -- -runs=1000000 -max_len=400
```

## License

Licensed under either the [Apache License 2.0](LICENSE-APACHE) or the
[MIT license](LICENSE-MIT), at your option.

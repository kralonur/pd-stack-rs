# Ports that change roles

[← Back to the overview](../README.md)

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

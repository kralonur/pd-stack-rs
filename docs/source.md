# Source guide

[← Back to the overview](../README.md)

How to turn a port into a USB PD source with `pd-source`: a charger or a hub that
gives power. The [controller guide](controller.md) describes the driver below it.

## Integration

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

## What the engine does without being asked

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
`Event::Reply` carries the answer. The [sink guide](sink.md) describes information requests and
discovery for the sink, but the responders and queries are shared code and
behave the same in a source.

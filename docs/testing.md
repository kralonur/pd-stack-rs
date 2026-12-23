# Scope and testing

[← Back to the overview](../README.md)

## Scope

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

## Verification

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

The sink also runs on real hardware with an FUSB302B controller. The source and
the dual-role port have only run in simulation.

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

## Host fuzzing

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

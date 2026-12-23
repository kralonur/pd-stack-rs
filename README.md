# pd-stack-rs

[![CI](https://github.com/kralonur/pd-stack-rs/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/kralonur/pd-stack-rs/actions/workflows/ci.yml)
![USB PD R3.3 V1.0](https://img.shields.io/badge/USB_PD-R3.3_V1.0-blue)
![no_std, no allocator](https://img.shields.io/badge/no__std-no_alloc-blue)
![Rust 1.94 or newer](https://img.shields.io/badge/rust-1.94+-orange)
[![MIT or Apache-2.0](https://img.shields.io/badge/license-MIT_or_Apache--2.0-lightgrey)](#license)

USB Power Delivery 3.3 for embedded Rust: sink, source and dual-role ports.

It lets your device talk to USB-C chargers, or be one. It negotiates
voltage and current, keeps the contract alive and recovers when something goes
wrong. You bring a driver for your USB PD controller and decide what your
hardware can take.

## Features

| | |
| --- | --- |
| **Power** | Fixed supplies, PPS and AVS. SPR up to 100 W, EPR up to 240 W. Falls back to PD 2.0. |
| **Roles** | Sink, source or both on one port. Power, data, VCONN and fast role swaps. |
| **Cables** | Reads the e-marker for current, voltage and EPR support, and the status of active cables. |
| **Data** | Alternate Modes, USB4 entry and Data Reset. |
| **Payloads** | Carries authentication, firmware update and vendor data. |
| **Embedded** | `no_std` and no allocator. Runs on any async executor with an `embassy-time` driver. |

## How it fits together

```mermaid
flowchart LR
    app["Your application<br/>what to ask for or offer"]
    engine["pd-sink · pd-source · pd-drp<br/>policy engines"]
    driver["Your controller driver<br/>pd-phy traits"]
    port(["USB-C port"])
    app <--> engine <--> driver <--> port
```

One `run` future serves one attached partner. Start it when Type-C detects a
partner, drop it when the partner is gone.

## Quick start

The crates are not on crates.io yet:

```toml
[dependencies]
pd-message = { git = "https://github.com/kralonur/pd-stack-rs" }
pd-phy = { git = "https://github.com/kralonur/pd-stack-rs" }
pd-sink = { git = "https://github.com/kralonur/pd-stack-rs" }
```

A device that takes the highest fixed voltage up to 20 V that delivers 2 A:

```rust
use core::convert::Infallible;

use pd_message::pdo::{SinkFixed, SinkPdo};
use pd_message::status::SinkCapsExtended;
use pd_message::units::{Milliamps, Millivolts};
use pd_phy::SinkPhy;
use pd_sink::{Capabilities, Config, Error, Event, Policy, Request};

struct Device;

impl Policy for Device {
    /// The charger has made an offer. `None` stays at 5 V.
    fn select(&mut self, charger: &Capabilities) -> Option<Request> {
        charger.highest_fixed(Millivolts(5_000)..=Millivolts(20_000), Milliamps(2_000), false)
    }

    fn event(&mut self, event: Event) {
        match event {
            Event::Transition { .. } => { /* the voltage is about to change: reduce the load */ }
            Event::Contract(_request) => { /* the new supply is ready: use it */ }
            Event::HardReset => { /* back to 5 V: switch the load off */ }
            _ => {}
        }
    }
}

/// Call this when a charger is attached, and drop it on detach.
async fn attached<P: SinkPhy>(controller: &mut P) -> Result<Infallible, Error<P::Error>> {
    let supplies = [
        SinkPdo::Fixed(SinkFixed::new(Millivolts(5_000), Milliamps(2_000))),
        SinkPdo::Fixed(SinkFixed::new(Millivolts(20_000), Milliamps(2_000))),
    ];
    let config = Config {
        spr: &supplies,
        epr: &[],
        extended: SinkCapsExtended {
            // Minimum, normal and maximum power in watts.
            spr_pdp_w: [10, 40, 40],
            ..Default::default()
        },
        no_usb_suspend: false,
    };
    pd_sink::run(controller, &mut Device, config).await
}
```

`controller` is your driver. The [controller guide](docs/controller.md) says what
it has to do, and the [sink guide](docs/sink.md) goes on from here to PPS, EPR and
the questions you can ask a charger. For a charger of your own, start with the
[source guide](docs/source.md).

> [!WARNING]
> The stack negotiates power, it does not protect your hardware. Voltage limits,
> over-current and thermal protection stay in your circuit and your application.

## Crates

| Crate | What it does |
| --- | --- |
| [`pd-sink`](pd-sink) | Takes power: negotiation, PPS and EPR upkeep, discovery and recovery. |
| [`pd-source`](pd-source) | Gives power: the power rules, supply sequencing, cable checks and EPR entry. |
| [`pd-drp`](pd-drp) | Does both on one port, and changes the role while attached. |
| [`pd-phy`](pd-phy) | The traits your controller driver implements, with software GoodCRC and retries if it needs them. |
| [`pd-message`](pd-message) | Parses and builds messages. Works on its own, without async. |
| [`pd-protocol`](pd-protocol) | What the engines share. An implementation detail: use it through them. |

## Guides

| Guide | Read it to |
| --- | --- |
| [Sink](docs/sink.md) | build a device that takes power |
| [Source](docs/source.md) | build a charger |
| [Changing roles](docs/roles.md) | swap power, data or VCONN roles while attached |
| [Modes and payloads](docs/modes.md) | use Alternate Modes, USB4, authentication or firmware update |
| [Controller](docs/controller.md) | write a driver and meet the timing |
| [Deviations](docs/deviations.md) | know where the stack departs from the specification, and why |
| [Scope and testing](docs/testing.md) | see what is covered, how it is tested, and how to run the fuzzers |

## Status

This is a young project, and its API can still change.

- **Sink:** runs on real hardware with an FUSB302B controller.
- **Source and dual-role:** complete, but only tested in simulation so far.
- **Tests:** more than 800, including two simulated ports that talk to each other
  while messages, acknowledgements and resets get lost.
- **Specification:** follows USB PD R3.3 V1.0. The few [known deviations](docs/deviations.md)
  are listed with their reasons.
- **Not included:** a controller driver, Type-C attach detection, and what happens on
  the pins of an Alternate Mode.
- **Not certified:** passing these tests does not replace USB-IF compliance testing.

## Development

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo test --workspace --locked
```

[Scope and testing](docs/testing.md) lists the other checks and the fuzz targets.

## License

Licensed under either the [Apache License 2.0](LICENSE-APACHE) or the
[MIT license](LICENSE-MIT), at your option.

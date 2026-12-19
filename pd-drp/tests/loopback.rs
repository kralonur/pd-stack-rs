//! The real sink engine against the real source engine, or two dual-role ports,
//! connected by a simulated CC line, cable and VBUS on a virtual clock.
use critical_section as _;

#[path = "loopback/bench.rs"]
mod bench;
#[path = "loopback/circles.rs"]
mod circles;
#[path = "loopback/dual.rs"]
mod dual;
#[path = "loopback/faults.rs"]
mod faults;
#[path = "loopback/ledger.rs"]
mod ledger;
#[path = "loopback/modes.rs"]
mod modes;
#[path = "loopback/pairs.rs"]
mod pairs;
#[path = "loopback/payloads.rs"]
mod payloads;
#[path = "loopback/plug.rs"]
mod plug;
#[path = "loopback/power.rs"]
mod power;
#[path = "loopback/referee.rs"]
mod referee;
#[path = "loopback/resets.rs"]
mod resets;
#[path = "loopback/scenarios.rs"]
mod scenarios;
#[path = "loopback/scripted.rs"]
mod scripted;
#[path = "loopback/selftest.rs"]
mod selftest;
#[path = "loopback/setup.rs"]
mod setup;
#[path = "loopback/swaps.rs"]
mod swaps;
#[path = "loopback/wire.rs"]
mod wire;

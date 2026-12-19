//! What is plugged together: ratings, cables and a sink that can take
//! everything. The supplies come from the tables, not from `Offer::standard`.

use embassy_time::Duration;
use pd_message::pdo::{
    EprAvs, FrsCurrent, Pps, SinkFixed, SinkPdo, SourceFixed, SourcePdo, SprAvs,
};
use pd_message::status::sink_modes;
use pd_message::units::{Milliamps as Ma, Millivolts as Mv, Milliwatts as Mw};

use crate::bench::{Bench, Setup, Want};
use crate::plug::Marker;
use crate::power::Pace;

fn fixed(mv: u32, ma: u32) -> SourcePdo {
    // The PDO counts in 10 mA. Round down, like the power rules do.
    SourcePdo::Fixed(SourceFixed::new(Mv(mv), Ma(ma / 10 * 10)))
}

/// What a port can do: the most, the least it always has, and what it has now.
#[derive(Debug, Clone, Copy)]
pub struct Power {
    pub maximum_w: u32,
    pub guaranteed_w: u32,
    pub present_w: u32,
}

impl Power {
    /// A Guaranteed Capability Port (§3.2.2).
    pub const fn guaranteed(watts: u32) -> Self {
        Self {
            maximum_w: watts,
            guaranteed_w: watts,
            present_w: watts,
        }
    }

    /// A Managed Capability Port at full power that may drop to 15 W (§3.2.3).
    pub const fn managed(watts: u32) -> Self {
        Self {
            guaranteed_w: 15,
            ..Self::guaranteed(watts)
        }
    }

    pub const fn at(self, watts: u32) -> Self {
        Self {
            present_w: watts,
            ..self
        }
    }

    /// SPR supplies for a 5 A cable (Tables 3.1, 3.2, 3.4 and 3.5). The
    /// maximum PDP selects the voltages, the present one the currents.
    pub fn spr(self) -> Vec<SourcePdo> {
        let mw = self.present_w.min(100) * 1_000;
        let ma = |mv: u32, most: u32| (mw * 1_000 / mv).min(most) / 10 * 10;
        let mut supplies = vec![fixed(5_000, ma(5_000, 3_000))];
        for (mv, above, most) in [(9_000, 15, 3_000), (15_000, 27, 3_000), (20_000, 45, 5_000)] {
            if self.maximum_w > above {
                supplies.push(fixed(mv, ma(mv, most)));
            }
        }
        if self.maximum_w > 27 {
            let above_15v = if self.maximum_w > 45 {
                ma(20_000, 5_000)
            } else {
                0
            };
            let avs = SprAvs::new(Ma(ma(15_000, 3_000)), Ma(above_15v));
            supplies.push(SourcePdo::SprAvs(avs));
        }
        let managed = self.guaranteed_w < self.maximum_w;
        for (max_mv, prog_mv, above, until, most) in [
            (11_000, 9_000, 15, 45, 3_000),
            (16_000, 15_000, 27, 60, 3_000),
            (21_000, 20_000, 45, u32::MAX, 5_000),
        ] {
            // Table 3.4 also has 9 V Prog for a maximum of exactly 45 W.
            let allowed = self.guaranteed_w < until || !managed && self.maximum_w <= 45;
            // As the third PPS APDO, 15 V Prog would need an eighth slot.
            let slot = prog_mv != 15_000 || self.maximum_w <= 45 || self.guaranteed_w >= 45;
            let ma = ma(prog_mv, most) / 50 * 50;
            if self.maximum_w > above && allowed && slot && ma >= 1_000 {
                let pps = Pps::new(Mv(5_000), Mv(max_mv), Ma(ma));
                supplies.push(SourcePdo::Pps(pps));
            }
        }
        supplies
    }

    /// EPR supplies (Tables 3.6 and 3.7). None up to a maximum of 100 W.
    pub fn epr(self) -> Vec<SourcePdo> {
        let mut supplies = Vec::new();
        for (mv, above) in [(28_000, 100), (36_000, 140), (48_000, 180)] {
            if self.maximum_w > above {
                supplies.push(fixed(mv, (self.present_w * 1_000_000 / mv).min(5_000)));
            }
        }
        if let Some(SourcePdo::Fixed(highest)) = supplies.last() {
            let power = Mw(self.present_w * 1_000);
            let avs = EprAvs::new(Mv(15_000), highest.voltage(), power);
            supplies.push(SourcePdo::EprAvs(avs));
        }
        supplies
    }
}

/// The same supplies behind a cable that carries less.
pub fn limited(supplies: &[SourcePdo], ma: u32) -> Vec<SourcePdo> {
    let cap = |current: Ma| Ma(current.0.min(ma));
    let limit = |pdo: &SourcePdo| match *pdo {
        SourcePdo::Fixed(p) => fixed(p.voltage().0, cap(p.max_current()).0),
        SourcePdo::Pps(p) => SourcePdo::Pps(Pps::new(
            p.min_voltage(),
            p.max_voltage(),
            cap(p.max_current()),
        )),
        SourcePdo::SprAvs(p) => SourcePdo::SprAvs(SprAvs::new(
            cap(p.max_current_15v()),
            cap(p.max_current_20v()),
        )),
        other => other,
    };
    supplies.iter().map(limit).collect()
}

fn sink_fixed(mv: u32, ma: u32) -> SinkPdo {
    SinkPdo::Fixed(SinkFixed::new(Mv(mv), Ma(ma)))
}

impl Setup {
    /// A source of this PDP and a sink that supports all it can get.
    pub fn new(watts: u32, marker: Option<Marker>) -> Self {
        let epr = watts > 100;
        Self {
            power: Power::guaranteed(watts),
            marker,
            sink_spr: vec![
                SinkPdo::Fixed(
                    SinkFixed::new(Mv(5_000), Ma(3_000)).with_usb_communications_capable(true),
                ),
                sink_fixed(9_000, 3_000),
                sink_fixed(15_000, 3_000),
                sink_fixed(20_000, 5_000),
                SinkPdo::Pps(Pps::new(Mv(5_000), Mv(21_000), Ma(5_000))),
            ],
            sink_epr: if epr {
                vec![
                    sink_fixed(28_000, 5_000),
                    sink_fixed(36_000, 5_000),
                    sink_fixed(48_000, 5_000),
                    SinkPdo::EprAvs(EprAvs::new(Mv(15_000), Mv(48_000), Mw(240_000))),
                ]
            } else {
                Vec::new()
            },
            sink_modes: sink_modes::PPS_CHARGING | sink_modes::AVS | sink_modes::VBUS_POWERED,
            want: Want::Most(3_000),
            pace: Pace::Brisk,
            latency: [Duration::from_micros(150); 2],
            sink_boots_after: Duration::from_millis(100),
            recovers: false,
            signals_by_itself: false,
            enters_epr: false,
            seed: 1,
            duplicates_displace: true,
            rev2: false,
            scripted: false,
            dual: [false; 2],
            fast_swap: FrsCurrent::NotSupported,
        }
    }

    pub fn want(self, want: Want) -> Self {
        Self { want, ..self }
    }

    /// Two ports that can both be source and sink.
    pub fn dual(self) -> Self {
        Self {
            dual: [true; 2],
            ..self
        }
    }

    pub fn attached(self) -> Bench {
        let mut bench = Bench::new(self);
        bench.attach();
        bench
    }
}

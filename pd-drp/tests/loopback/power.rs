//! VBUS as a chain of straight ramps, and the sink's load as a step function.

use embassy_time::{Duration, Instant};

/// How fast the supply is, within Tables 4.7 and 4.9.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pace {
    /// 1 V/ms up and 0.5 V/ms down.
    Brisk,
    /// Uses most of the time the specification allows.
    Slow,
}

pub struct Vbus {
    from_mv: u32,
    to_mv: u32,
    start: Instant,
    end: Instant,
    pace: Pace,
    /// Trip point of the over-current protection. `None` while switched off.
    pub limit_ma: Option<u32>,
}

impl Vbus {
    pub fn new(pace: Pace) -> Self {
        Self {
            from_mv: 0,
            to_mv: 0,
            start: Instant::MIN,
            end: Instant::MIN,
            pace,
            limit_ma: None,
        }
    }

    pub fn at(&self, now: Instant) -> u32 {
        if now >= self.end {
            return self.to_mv;
        }
        let done = (now - self.start).as_micros() as i64;
        let all = (self.end - self.start).as_micros() as i64;
        let change = i64::from(self.to_mv) - i64::from(self.from_mv);
        (i64::from(self.from_mv) + change * done / all) as u32
    }

    pub fn moving(&self, now: Instant) -> bool {
        now < self.end
    }

    /// Start towards `mv`, allowed to take `limit_ms`. Returns the end time.
    pub fn go(&mut self, mv: u32, limit_ms: u64, now: Instant) -> Instant {
        self.from_mv = self.at(now);
        self.to_mv = mv;
        self.start = now;
        let slow = match limit_ms {
            // Small steps: tSrcTransition may take 35 ms of these 50 ms.
            50 => 10,
            limit => limit * 4 / 5,
        };
        let step = u64::from(mv.abs_diff(self.from_mv));
        let brisk = 1 + step.div_ceil(if mv >= self.from_mv { 1_000 } else { 500 });
        self.end = now
            + Duration::from_millis(match self.pace {
                Pace::Brisk => brisk.min(slow),
                Pace::Slow => slow,
            });
        self.end
    }
}

/// Load without a contract (USB default, below any USB Type-C Current).
const DEFAULT_MA: u32 = 500;

/// iSnkSwapStdby, 2.5 mA.
pub const SWAP_STANDBY_MA: u32 = 2;

/// The sink application's power path. It follows the engine's events with a
/// realistic delay, draws all it may, and opens when VBUS collapses.
#[derive(Default)]
pub struct Load {
    ma: u32,
    plan: Option<(Instant, u32)>,
    /// Undervoltage lockout of a load that runs on a contract.
    trips_below_mv: u32,
    /// A power role swap is under way, so nothing may be switched on.
    swapping: bool,
}

impl Load {
    pub fn at(&self, vbus_mv: u32) -> u32 {
        if vbus_mv < 4_000 { 0 } else { self.ma }
    }

    pub fn next_due(&self) -> Option<Instant> {
        self.plan.map(|(at, _)| at)
    }

    pub fn track(&mut self, now: Instant, vbus_mv: u32) {
        if vbus_mv < 4_000 && self.trips_below_mv == 0 && !self.swapping {
            // Ready for the default load when VBUS returns.
            self.plan = Some((now, DEFAULT_MA));
        }
        if let Some((_, ma)) = self.plan.take_if(|(at, _)| *at <= now) {
            self.ma = ma;
        }
        if vbus_mv < self.trips_below_mv {
            self.reset(now);
        }
    }

    /// Accept: reduce to `ceiling` within tSnkStdby and tSnkNewPower (15 ms).
    pub fn reduce(&mut self, ceiling_ma: u32, now: Instant) {
        self.plan = Some((now + Duration::from_millis(12), self.ma.min(ceiling_ma)));
        self.trips_below_mv = 0;
    }

    /// PR_Swap was accepted: iSnkSwapStdby within tSnkSwapStdby.
    pub fn stand_by(&mut self, now: Instant) {
        self.reduce(SWAP_STANDBY_MA, now);
        self.swapping = true;
    }

    /// This port is the sink from now on.
    pub fn begin(&mut self, now: Instant) {
        self.plan = Some((now, DEFAULT_MA));
        self.trips_below_mv = 0;
        self.swapping = false;
    }

    /// PS_RDY: the whole contract is available.
    pub fn draw(&mut self, ma: u32, min_mv: u32, now: Instant) {
        self.plan = Some((now + Duration::from_millis(1), ma));
        self.trips_below_mv = min_mv * 8 / 10;
    }

    /// Back to the default load at once. The specification would allow 15 ms
    /// after a Hard Reset (tSnkHardResetPrepare).
    pub fn reset(&mut self, now: Instant) {
        self.plan = Some((now, self.ma.min(DEFAULT_MA)));
        self.trips_below_mv = 0;
        self.swapping = false;
    }
}

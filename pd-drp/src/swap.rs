//! From the Accept of a swap to the PS_RDY of the new source: §9.2.20.3 and
//! §9.2.20.4 for a Power Role Swap, §9.2.20.5, §9.2.20.6 and §10.4 for a Fast
//! Role Swap. Neither knows Soft Reset: what goes wrong needs Type-C error
//! recovery, or a Hard Reset if one arrives.

use core::cell::Cell;
use core::future::{Future, pending};
use core::pin::pin;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_time::{Instant, Timer};
use pd_message::PowerRole;
use pd_message::header::ControlType as C;
use pd_phy::TxMode::Normal;
use pd_phy::{DualRolePhy, Rp};
use pd_protocol::{Fault, Frame, Handover, Link, Packet, Receive, Start};

use crate::{Error, Policy, PowerEvent, Supply, timers};

/// Why a swap stops halfway.
enum Stop<P, S> {
    /// Received, or required by the application or the specification.
    HardReset {
        received: bool,
    },
    Fatal(Error<P, S>),
    Phy,
}

impl<P, S> From<Fault> for Stop<P, S> {
    fn from(fault: Fault) -> Self {
        match fault {
            Fault::HardReceived => Self::HardReset { received: true },
            Fault::Fatal => Self::Phy,
            _ => Self::Fatal(Error::SwapFailed),
        }
    }
}

type Step<T, P, S> = Result<T, Stop<P, S>>;

/// Carry out the swap that one engine has agreed on, and say how the other one
/// starts.
pub(crate) async fn perform<P: DualRolePhy, S: Supply, Dpm: Policy>(
    link: &mut Link<'_, P>,
    supply: &mut S,
    policy: &mut Dpm,
    handover: Handover,
) -> Result<Start, Error<P::Error, S::Error>> {
    let from = link.power_role();
    policy.power_event(match handover {
        Handover::Swap => PowerEvent::Swapping,
        Handover::FastSwap { .. } => PowerEvent::FastSwapping,
        Handover::Failed => return Err(Error::SwapFailed),
    });
    let mut bus = Bus { link, policy, from };
    let result = match (handover, from) {
        (Handover::FastSwap { epr }, PowerRole::Sink) => bus.take_over_fast(supply, epr).await,
        (Handover::FastSwap { .. }, PowerRole::Source) => bus.hand_over_fast(supply).await,
        (_, PowerRole::Sink) => bus.take_over(supply).await.map(|()| None),
        (_, PowerRole::Source) => bus.hand_over(supply).await.map(|()| None),
    };
    match result {
        Ok(fast) => {
            bus.link.end_swap();
            bus.link.fast_swap = fast;
            Ok(Start::Swapped)
        }
        // This port already supplies VBUS without Rp. A Hard Reset cannot sort
        // that out: nobody would be the source.
        Err(Stop::HardReset { .. })
            if from == PowerRole::Sink
                && handover != Handover::Swap
                && bus.link.power_role() == from =>
        {
            Err(Error::SwapFailed)
        }
        Err(Stop::HardReset { received }) => Ok(Start::HardReset { received }),
        Err(Stop::Fatal(error)) => Err(error),
        Err(Stop::Phy) => Err((bus.link.error.take()).map_or(Error::SwapFailed, Error::Phy)),
    }
}

struct Bus<'s, 'c, P: DualRolePhy, Dpm> {
    link: &'s mut Link<'c, P>,
    policy: &'s mut Dpm,
    /// Commands of this role are still served.
    from: PowerRole,
}

impl<P: DualRolePhy, Dpm: Policy> Bus<'_, '_, P, Dpm> {
    /// The next frame, unless `until` or a local Hard Reset comes first.
    async fn frame(&mut self, until: Instant) -> Result<Frame, Fault> {
        let timeout = async {
            if Instant::now() < until {
                Timer::at(until).await;
            }
        };
        let hard_reset = hard_reset(self.policy, self.from);
        match select3(self.link.frame(Receive::Sop), timeout, hard_reset).await {
            Either3::First(frame) => frame,
            Either3::Second(()) => Err(Fault::Timeout),
            Either3::Third(()) => Err(Fault::HardRequested),
        }
    }

    async fn expect<S>(&mut self, kind: C, until: Instant) -> Step<(), P::Error, S> {
        match self.frame(until).await {
            Ok(Frame::Complete(Packet::Control(c))) if c == kind && self.link.last_sop < until => {
                Ok(())
            }
            Ok(_) => Err(Stop::Fatal(Error::SwapFailed)),
            Err(Fault::HardRequested) => Err(Stop::HardReset { received: false }),
            Err(fault) => Err(fault.into()),
        }
    }

    /// Which data role has this port, if that was about to change?
    async fn end_data_swap<S>(&mut self) -> Step<(), P::Error, S> {
        if let Some(role) = self.link.end_data_swap().await? {
            let policy = &mut *self.policy;
            match self.from {
                PowerRole::Sink => {
                    pd_sink::Policy::event(policy, pd_sink::Event::DataRole(role));
                }
                PowerRole::Source => {
                    pd_source::Policy::event(policy, pd_source::Event::DataRole(role));
                }
            }
        }
        Ok(())
    }

    /// Who supplies VCONN, if that was about to change?
    async fn end_vconn_swap<S>(&mut self) -> Step<(), P::Error, S> {
        if self.link.end_vconn_swap().await? {
            let policy = &mut *self.policy;
            match self.from {
                PowerRole::Sink => {
                    pd_sink::Policy::event(policy, pd_sink::Event::VconnSource(false));
                }
                PowerRole::Source => {
                    pd_source::Policy::event(policy, pd_source::Event::VconnSource(false));
                }
            }
        }
        Ok(())
    }

    /// Nothing may arrive now.
    async fn quiet<S>(&mut self, until: Instant) -> Step<(), P::Error, S> {
        match self.frame(until).await {
            Err(Fault::Timeout) => Ok(()),
            Err(Fault::HardRequested) => Err(Stop::HardReset { received: false }),
            Err(fault) => Err(fault.into()),
            Ok(_) => Err(Stop::Fatal(Error::SwapFailed)),
        }
    }

    /// Let the supply work, but not past `until`.
    async fn supply<E>(
        &mut self,
        work: impl Future<Output = Result<(), E>>,
        until: Instant,
    ) -> Step<(), P::Error, E> {
        match select(work, self.quiet(until)).await {
            Either::First(result) => result.map_err(|e| Stop::Fatal(Error::Supply(e))),
            Either::Second(Ok(())) => Err(Stop::Fatal(Error::SupplyTimeout)),
            Either::Second(Err(stop)) => Err(stop),
        }
    }

    async fn say<S>(&mut self, kind: C) -> Step<(), P::Error, S> {
        Ok(self.link.control(kind, Normal).await?)
    }

    /// PE_PRS_SNK_SRC_Transition_to_off and following.
    async fn take_over<S: Supply>(&mut self, supply: &mut S) -> Step<(), P::Error, S::Error> {
        let accepted = self.link.last_sop;
        self.expect(C::PsRdy, accepted + timers::SOURCE_OFF).await?;
        let off = self.link.last_sop;
        self.link.swap_power_role().await?;
        self.supply(supply.vbus_on(), off + timers::NEW_SOURCE)
            .await?;
        self.say(C::PsRdy).await
    }

    /// PE_PRS_SRC_SNK_Transition_to_off and following.
    async fn hand_over<S: Supply>(&mut self, supply: &mut S) -> Step<(), P::Error, S::Error> {
        let start = self.link.last_sop + timers::SRC_TRANSITION;
        self.quiet(start).await?;
        self.supply(supply.vbus_off(), start + timers::SWAP_STANDBY)
            .await?;
        self.wait_for_source().await
    }

    /// PE_PRS_SRC_SNK_Assert_Rd and _Wait_Source_on.
    async fn wait_for_source<S>(&mut self) -> Step<(), P::Error, S> {
        self.change_role().await?;
        self.expect(C::PsRdy, self.link.last_sop + timers::SOURCE_ON)
            .await
    }

    async fn change_role<S>(&mut self) -> Step<(), P::Error, S> {
        self.link.swap_power_role().await?;
        self.say(C::PsRdy).await
    }

    /// PE_FRS_SNK_SRC_Start_AMS and following. The power path has reacted to the
    /// signal already; the messages catch up with it. Returns when VBUS came up.
    async fn take_over_fast<S: Supply>(
        &mut self,
        supply: &mut S,
        epr: bool,
    ) -> Step<Option<Instant>, P::Error, S::Error> {
        self.link.signaled(Instant::now());
        let on = Cell::new(None);
        let mut vbus = pin!(async {
            let result = supply.vbus_on().await;
            on.set(Some(Instant::now()));
            result
        });
        let messages = async {
            // Rp no longer means anything: its owner has lost its power.
            match self.link.control(C::FrSwap, Normal).await {
                // The PHY still has a message from before the signal.
                Err(Fault::Discarded) => {
                    self.quiet(Instant::now() + timers::OLD_MESSAGE).await?;
                    self.end_data_swap().await?;
                    self.say(C::FrSwap).await?;
                }
                result => result?,
            }
            self.expect(C::Accept, self.link.response_deadline())
                .await?;
            let limit = if epr {
                timers::SOURCE_OFF_EPR
            } else {
                timers::SOURCE_OFF
            };
            self.expect(C::PsRdy, self.link.last_sop + limit).await
        };
        with_supply(messages, vbus.as_mut()).await?;
        if on.get().is_none() {
            let until = self.link.last_sop + timers::NEW_SOURCE;
            self.supply(vbus.as_mut(), until).await?;
        }
        self.change_role().await?;
        self.end_vconn_swap().await?;
        Ok(on.get())
    }

    /// Signal, then PE_FRS_SRC_SNK_Evaluate_Swap and following. Returns when the
    /// new source took over VBUS.
    async fn hand_over_fast<S: Supply>(
        &mut self,
        supply: &mut S,
    ) -> Step<Option<Instant>, P::Error, S::Error> {
        let start = Instant::now();
        let released = Cell::new(false);
        let mut vbus = pin!(async {
            let result = supply.release().await;
            released.set(true);
            result
        });
        let messages = async {
            let signaled = self.link.phy.signal_fast_role_swap().await;
            let signaled = self.link.check(signaled)?;
            // The new source may insist on permission to send.
            let set = self.link.phy.set_rp(Rp::SinkTxOk).await;
            self.link.check(set)?;
            self.link.signaled(signaled);
            self.expect(C::FrSwap, signaled + timers::FAST_RESPONSE)
                .await?;
            self.end_data_swap().await?;
            match self.link.control(C::Accept, Normal).await {
                Err(Fault::Unacknowledged) => Err(Stop::HardReset { received: false }),
                result => Ok(result?),
            }
        };
        with_supply(messages, vbus.as_mut()).await?;
        if !released.get() {
            self.supply(vbus.as_mut(), start + timers::SAFE_5V).await?;
        }
        self.change_role().await?;
        // Only now, since this may take longer than PS_RDY can wait (tFRSwap5V).
        self.end_vconn_swap().await?;
        self.expect(C::PsRdy, self.link.last_sop + timers::SOURCE_ON)
            .await?;
        Ok(Some(start))
    }
}

/// The supply starts at once, but the messages do not wait for it.
async fn with_supply<P, S>(
    messages: impl Future<Output = Step<(), P, S>>,
    vbus: impl Future<Output = Result<(), S>>,
) -> Step<(), P, S> {
    let failure = async {
        match vbus.await {
            Err(e) => e,
            Ok(()) => pending().await,
        }
    };
    match select(failure, messages).await {
        Either::First(e) => Err(Stop::Fatal(Error::Supply(e))),
        Either::Second(result) => result,
    }
}

/// Resolves once the application wants a Hard Reset. Nothing else can be done
/// during a swap.
async fn hard_reset<Dpm: Policy>(policy: &mut Dpm, role: PowerRole) {
    loop {
        match role {
            PowerRole::Sink => {
                if pd_sink::Policy::command(policy).await == pd_sink::Command::HardReset {
                    return;
                }
                pd_sink::Policy::event(policy, pd_sink::Event::InvalidCommand);
            }
            PowerRole::Source => {
                if pd_source::Policy::command(policy).await == pd_source::Command::HardReset {
                    return;
                }
                pd_source::Policy::event(policy, pd_source::Event::InvalidCommand);
            }
        }
    }
}

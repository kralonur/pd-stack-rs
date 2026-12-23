# Deviations from the specification

[← Back to the overview](../README.md)

Section and table numbers refer to USB PD Release 3.3, Version 1.0. This list has
what is known. If you find more, please open an issue.

## More tolerant than the specification

These keep a contract alive that the text would end.

| Situation | Specification | This stack |
| --- | --- | --- |
| A Request, a swap request or a mode command gets no GoodCRC, not even after the retries | Soft Reset (§9.2.5) | Listens for the answer for 10 ms first. If it comes, only the GoodCRC was lost, and the exchange goes on. |
| An answer to an earlier payload or vendor message, or an Attention, arrives during another exchange | An unexpected message: Soft Reset (Table 7.1) | Puts it aside and delivers it afterwards, once there is a contract. |
| The source sends a new offer less than 100 ms after its Wait | No new Request within 100 ms of a Wait (§§7.9.2.2, 7.31.4.1) | Answers the offer at once, since an answer is due within 15 ms. The 100 ms still apply to Requests that the sink starts. |
| An older source offers fixed 12 V, or PPS from 3.3 V | R3.3 forbids the first (§3.2.5.1) and calls the second deprecated (Table 6.13) | The sink can use both, but PPS only from 5 V. The source never offers either. |

## Only if you ask for it

- `Demand::LegacyPps` requests PPS below 5 V, or from a range that Table 6.13 does
  not know, such as 5.9 V. Table 6.14 limits a sink to 5 V and up. Plain
  `Demand::Pps` keeps to that.

## Where the specification disagrees with itself

| Question | What it says | This stack |
| --- | --- | --- |
| No offer arrives after a Hard Reset. Must the sink send another? | Yes (§9.2.4.3), or it may stay at Type-C current (§7.31.3.2) | Sends one, unless the source has refused four Requests without a contract in between. Then it has no power to give, and the sink waits for a new offer. |
| Does a UFP without VCONN send PS_RDY in a Data Reset that it asked for? | Yes (§4.6), or no (Table 7.4, Figure 9.22) | Does not send it as UFP, and accepts either as DFP. |

## Stricter than necessary

All of this is allowed, but another stack may do it differently.

- The sink never changes a PPS current by more than 500 mA at once. The
  specification demands that in current limit mode (§4.2.7), but a sink cannot be
  sure which mode the source is in.
- The sink renews a PPS contract every 4 s. The limit is 10 s.
- The sink uses SPR AVS only if its currents equal those of the fixed 15 V and 20 V
  supplies, as Table 6.15 demands from the source.
- After two different Requests were rejected, the sink asks for a fresh offer.
- The source gives the sink 25 ms to reduce its load before every change between
  supplies, also where it could start at once (§4.5.1.3).
- As UFP, a port that had to send a Hard Reset because of a cable plug does not talk
  to that plug again.

## What depends on your driver

- **BIST Carrier Mode** needs `Phy::transmit_bist_carrier`. Without it the port
  ignores the test request, and will not pass the compliance test for it.
- **Cable Reset** needs `Phy::transmit_cable_reset`. Without it, a plug that has
  lost step stays that way until VCONN is switched off and on.
- **VCONN that does not come up:** a source keeps its role, offers 3 A at most and
  tries again. See [Ports that change roles](roles.md).

The deprecated BIST Shared Capacity Test Mode (§6.4.3.2) is ignored.

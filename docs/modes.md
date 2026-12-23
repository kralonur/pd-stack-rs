# Modes, USB4 and payloads

[← Back to the overview](../README.md)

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

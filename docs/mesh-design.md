# Mesh networking: design

Status: **proposal**. Implemented: phase 1 (the simulation, §11) and a
network model of channel assignment (§9.4). Nothing else is. It sets out what a
multi-hop network over this modem needs, what already exists, and an
order of work. Numbers marked *measured* come from this repository's
records; everything else is an estimate or a target, and says so.

## 1. Goal and scope

Several stations, not all in range of each other, exchange messages and
files through intermediate stations. Concretely:

- **Short messages** (chat, telemetry, position; one frame, up to ~27
  bytes of payload) reach every station or a named one within a few hops.
- **Bulk transfers** (files) reach a named station over a path of up to
  ~3 hops.
- Every station **identifies** itself legally (callsign), and the network
  works with stations joining, leaving and moving.
- Later: stations on **more than one frequency**, so relaying does not
  share one channel between every hop.

Non-goals, at least at first:

- High throughput. One hop is ~100 B/s at best (below); a mesh divides
  that, it does not add to it.
- Large networks. The target is tens of stations, not hundreds.
- Encryption. Amateur rules forbid it; the net key is a checksum seed, not
  a cipher, and stays that way.
- Real-time voice across hops. Broadcast speech works on one hop at rung
  11-12; relaying it is a different problem.

## 2. What already exists

Each mesh hop is the existing link, and most of what a router needs is
already exposed over USB.

| Need | What exists | Where |
|---|---|---|
| Reliable delivery over one hop | ARQ, selective-repeat bursts, rate ladder, capability handshake | [link.md](link.md) |
| Naming a neighbor | Station addressing: 8-bit ids, `CMD_SUBMIT_TO`, `EVT_MSG_FROM` | [link.md](link.md#addressing-several-stations-on-one-channel), [modem-protocol.md](modem-protocol.md) §6.8, §7.9 |
| Neighbor table | Peer table (8 entries): last heard, SNR, rung asked for and sent at, frame counts | `EVT_PEERS`, modem-protocol §7.10 |
| Legal identification | Callsign beacon (the article's Beacon packet), heard by every net | [link.md](link.md#identifying-the-station-the-callsign-beacon) |
| Sending to everyone | Broadcast: public, non-ARQ, grouped frames | [phy.md](phy.md#broadcast-non-arq) |
| Separating networks | Net key (header checksum seed) | [phy.md](phy.md#frame-structure) |
| Host programs over the board | `host/ofdm_modem.py`, `kiss_bridge.py` (AX.25), `ip_tun.py` (IP) | [drivers.md](drivers.md) |
| Several stations in simulation | `demoapp/driver.py --stations N` | [drivers.md](drivers.md) |

## 3. Constraints that shape the design

**Air time.** Air time per frame, by rung, from the air-time model
(`ofdm_phy.station.estimate_air_time`):

| Rung | Mode | 8-byte frame | 27-byte frame |
|---|---|---|---|
| 0 | EXTREME BPSK 1/3 | 23.6 s | 43.5 s |
| 1 | ROBUST BPSK 1/3 | 6.0 s | 11.0 s |
| 4 | NORMAL BPSK 1/3 | 1.54 s | 2.86 s |
| 7 | NORMAL QPSK 1/2 | 0.95 s | 1.41 s |
| 12 | NORMAL QAM16 3/4 | 0.77 s | 0.91 s |

A file moves at ~100-115 B/s at rung 12 (*measured*, two-board stand).
Control traffic is the main threat: one rung-0 hello every 10 minutes is
~4 % of the channel per station, so ten stations would spend ~40 % of it
saying hello. **Every protocol message must justify its air time**, and
the low rungs are for discovery and fallback, not routine chatter.

**Half duplex, one channel.** A station cannot hear while it transmits.
On one frequency, every relay at least halves throughput, because the
relay's forward and the next packet in cannot overlap.

**Hidden terminals.** In a chain A - B - C where A and C cannot hear each
other, carrier sense cannot stop A and C colliding at B. Today's link
docs list this as a known limit; in a mesh it is the normal case.

**One conversation at a time.** The station talks to one peer at a time
and switches only when quiet. A frame from another station that arrives
while it is busy is dropped and left to the sender's retries
([link.md](link.md#addressing-several-stations-on-one-channel)). A relay
alternating between two neighbors works, but slowly, and buffering on the
board is tight.

**The firmware is nearly full.** The radio image is 130,240 of
131,072 bytes of flash (*measured*, 832 bytes left); SRAM4 has ~2.5 kB
left after addressing. **The mesh must live on the host.** Firmware
changes are limited to the few listed in §10.

**Receive modes follow the conversation.** A board listens on EXTREME
always, plus the mode of its negotiated rung and of the mode it last
decoded on (`follow_rung`). An idle station therefore hears only EXTREME.
A flood sent at a NORMAL rung is not heard by idle neighbors (§6.1).

**The stand's radios cannot be tuned from a computer.** The UV-5Rs have
no CAT control; multi-frequency work needs CAT-capable radios or an SDR.

## 4. Architecture

A mesh daemon (`meshd`) runs on the host beside each board, on top of
`ofdm_modem.py`, the way `kiss_bridge.py` does. The board stays a
one-hop modem.

```mermaid
flowchart TB
    APP["applications<br/>chat, files, telemetry, KISS/IP gateways"] --> MESHD
    subgraph MESHD["meshd (host)"]
        NB["neighbor table<br/>adverts, beacons, EVT_PEERS"]
        RT["routes<br/>air-time metric"]
        FWD["forwarding<br/>flood / unicast, de-duplication"]
        Q["per-neighbor queues<br/>store and forward"]
        RC["radio control<br/>(phase 5: rigctld / SDR)"]
    end
    MESHD -->|"SUBMIT_TO, BCAST, CONFIG, BEACON"| BOARD["board firmware<br/>one-hop link: ARQ, ladder, broadcast"]
    BOARD -->|"EVT_MESSAGE + MSG_FROM, EVT_BCAST, EVT_PEERS, EVT_BEACON"| MESHD
    BOARD <-->|audio| RADIO["radio"]
```

Why the host:

- The flash budget (§3).
- A routing protocol will change several times before it settles, and the
  host changes freely: no reflash, no stand time.
- Store-and-forward buffering is unbounded on the host and ~kilobytes on
  the board.
- It follows the KISS precedent: the board's own protocol already carries
  what a router needs (rung, SNR, neighbors, capabilities), and those are
  exactly what a TNC-style protocol would hide.

## 5. Network header

Every mesh packet carries a small header inside the link payload, the
same way the `FILE:` envelope rides in a message. Registry: a new envelope
magic byte (the `FILE:` magics use 0x01-0x04; 0x05-0xFF are free,
modem-protocol §15).

| Field | Bits | Meaning |
|---|---|---|
| magic | 8 | 0x05: mesh packet |
| ver / type | 4 / 4 | version; type: data, advert, route request, route reply, ack |
| origin | 16 | originating node id |
| destination | 16 | final node id; 0xFFFF = everyone |
| msg id | 16 | per-origin counter; (origin, msg id) is the de-duplication key |
| hops left | 4 | decremented per relay; dropped at 0 (start at 3) |
| flags | 4 | ack wanted, more fragments, ... |

That is **9 bytes**, a third of a one-frame message. A compact form for
one-frame floods can drop the destination and shorten the ids. That's an
open question (§13), and the air-time budget should decide it.

**Node ids.** The link's 8-bit station ids collide when picked at random:
with 20 stations a collision is more likely than not. Proposal: the
16-bit node id is a hash of the callsign, so it is stable and needs no
assignment. The 8-bit link id is chosen per neighborhood, and collisions
are detected from adverts (two callsigns claiming one link id). The
link id only has to be unique among the stations that can hear each
other, because the link is one hop.

## 6. Neighbors and the link metric

### 6.1 The listening contract

Before anything else, mesh stations must agree on **where they listen**.
Today an idle station hears only EXTREME (§3), and EXTREME costs ~24 s
per small frame. Proposal: a mesh station keeps **one agreed NORMAL rung
mode always active**, for example rung 4 (NORMAL, BPSK 1/3: 1.5 s for an
8-byte frame, and the most robust NORMAL rung). EXTREME stays as the
discovery and fallback channel.

That is two detectors, within the part's measured budget (EXTREME plus
one NORMAL instance; three cost the receiver its real-time margin). It
needs a firmware knob: an always-active mode mask (§10).

### 6.2 Adverts

A station advertises itself periodically and whenever its neighbor set
changes:

- what the callsign beacon carries (callsign, locator), plus its node id
  and link id;
- its neighbors, each with its link cost (§6.3), so a two-hop picture
  builds up without extra exchanges.

Adverts go by **broadcast at the mesh rung** (§6.1), not at rung 0. Rung
0 is used only for a station that has heard nobody for a while
(discovery), and at a long interval.

**Interval.** The interval adapts: short (minutes) while the neighbor set
changes, long (tens of minutes) when stable. Station traffic refreshes a
neighbor's entry for free, because every link frame decoded from a peer
already updates the board's peer table.

The callsign beacon stays as the legal identification
([link.md](link.md#identifying-the-station-the-callsign-beacon)). An
advert is not a substitute, unless it is also built in the Beacon format.

### 6.3 Link metric: air time per delivered byte

Hop count is the wrong metric here: one rung-0 hop costs ~40 times a
rung-12 hop. Proposal:

```
cost(link) = air_time(rung, typical_fragment) / payload_bytes / delivery_ratio
```

- **rung**: the rung the link actually runs at (`tx_rung` from
  `EVT_PEERS`, or the peer's request).
- **delivery_ratio**: from the station's own counters per neighbor
  (frames sent vs acknowledged), smoothed.
- **air_time**: from the air-time model.

The cost of a route is the sum over its hops. This is the ETX idea in
air time, which also folds in the cost of retransmissions.

## 7. Forwarding

### 7.1 Short messages: managed flooding

For one-frame packets to everyone or to a named station (chat,
telemetry), a flood with a hop limit, after Meshtastic's design:

1. On receiving a mesh packet, look up (origin, msg id); if seen, drop it.
2. If addressed to this station: deliver it. If unicast, stop.
3. If hops left > 0: decrement and rebroadcast after a delay. The delay
   is shorter the **weaker** the packet was heard, so the station farthest
   from the sender, which extends coverage most, relays first.
4. If, during the delay, the same packet is heard rebroadcast by enough
   neighbors (or by one whose neighbors cover ours, from the adverts),
   cancel the rebroadcast.

The SNR comes with the received frame (the board knows it per frame;
`EVT_BCAST`'s end record carries it, a per-frame field may be needed,
§10).

**Cost.** Each station transmits each flooded packet at most once. With
N stations that is ≤ N frames per packet; suppression in step 4 cuts it
in dense areas.

### 7.2 Bulk transfers: routed unicast

Floods are wrong for files. A file goes hop by hop, each hop as a normal
reliable link transfer (`CMD_SUBMIT_TO` to the next hop), so each hop
keeps the existing ARQ, bursts and window alignment.

**Route discovery.** On demand (AODV-like): a route request floods
(§7.1) carrying the accumulated cost; the destination answers by unicast
along the reverse path with the cheapest cost seen. Routes expire after
a timeout or when a hop fails (the link's retransmission limit drops the
message and logs it, which is the failure signal).

**Relays.** A relay reassembles each file part, then forwards it,
holding parts in a per-next-hop queue on the host. That is store and
forward per part, not per byte, and costs one part's latency per hop. In
return, every hop reuses the link's window alignment unchanged.

**End-to-end acknowledgment.** Optional, per transfer. Hop-by-hop ARQ
already covers loss on the air, so end-to-end acks cover relay failures
(a relay that reboots holding parts).

## 8. Channel access

The hardest part, and the one with the least existing support.

**Phase 1: CSMA plus jitter.** Use carrier sense as today, plus random
delays on every rebroadcast and relay. Accept the hidden-terminal losses
and let hop-by-hop ARQ recover. Measure the cost in simulation (§11)
before adding machinery.

**Phase 2: reservations.** A relay transfer announces how long it will
hold the channel: a short reservation frame before a burst, or a field in
the mesh header, from which every station that hears it holds off. That
is a NAV in 802.11 terms. A full RTS/CTS exchange at these air times
costs real throughput (two extra frames per window, 1.5 s each at rung
4), so the reservation should cover a whole window or file part, not a
frame.

**Phase 3: frequencies.** Put different hops on different frequencies
(§9). This removes most same-channel contention instead of arbitrating
it.

## 9. Multi-frequency

### 9.1 What the host controls

- **The radio's frequency**: through hamlib / `rigctld` for CAT radios,
  or directly for an SDR (`demoapp/sdr_driver.py` is already an SDR
  channel back end). The stand's UV-5Rs cannot do this (§3).
- **The channel plan**: one **control channel** that every station
  monitors when idle, for adverts, floods, route requests and rendezvous,
  plus **data channels** for bulk hops.

### 9.2 Rendezvous

A station with one radio is deaf on every channel but its current one.
Proposal:

1. Stations sit on the control channel when idle.
2. For a bulk hop, the sender proposes a data channel in a message on the
   control channel; both stations retune; the transfer runs; both return.
3. A time limit returns a station to the control channel if the
   partner never shows up.

Simpler alternative: each station has a fixed **home channel** published
in its advert, and a sender goes to the receiver's home channel. That
needs no negotiation, but a station is then unreachable on the control
channel while away.

### 9.3 What the board must learn

The board does not know the radio retuned. Per frequency, these differ:

- **the rate ladder** with each peer (the channel differs);
- **the AFC frequency trim**;
- **the carrier-sense noise floor** (and the squelch/hiss model on FM);
- **the receive search state** (a retune mid-search is a discontinuity).

Needed: a **retune command** (§10) that rearms every receiver and resets
carrier sense, the same way the board already handles the end of its own
transmission. For the ladder: either the host restores a per-(peer,
frequency) starting rung, or the board's peer table is keyed by (peer,
frequency). The host-side option fits the flash budget.

### 9.4 Measured in the model: what more channels buy

A discrete-event network model (`mesh/`: `linkmodel.py`, `topology.py`,
`assign.py`, `netsim.py`) runs many stations at the granularity of burst
windows, blocks and bitmaps.
- **Inputs from this link:** the ladder, `stream_layout` air times, and
  the station's timing rules (probes after timeouts, the ladder drop and
  fast start, the reply-slack backoff, first-miss and busy forgiveness,
  one conversation at a time).
- **Calibration** (`mesh/test_netsim.py`): exact for one rung-12 link
  (114 B/s) and for two pairs on separate channels (230 vs 235 B/s on
  the C stack). Optimistic by 15-32 % wherever stations contend on one
  channel. Its multi-channel gains are therefore lower bounds.

`experiments/channel_assignment.py` compares, on 24 stations with
random disjoint pairs flat out (`results/channel_assignment.md`):

| Density | One channel vs the every-pair-alone bound | Cells (cellular reuse) | Dynamic, k = 4 / 7 |
|---|---|---|---|
| sparse (degree 3) | 72 % | x1.19, flat from k = 2 | x1.16 / 1.24 |
| medium (degree 6) | 52 % | x1.36, flat from k = 3 | x1.36 / 1.56 |
| dense (degree 12) | 31 % | x1.81, flat from k = 4 | x1.74 / 2.22 |
| one cluster | 17 % | x1.00 (one cell) | x1.99 / 2.94 |

What follows for §9.2 (open question 4):

- **Static cells (home channels)** are the cheap win at 2-3 channels on
  spread-out networks. But they stop at the cell: everything inside a
  cell still shares one channel, and a dense cluster is one cell.
- **Negotiated data channels** cost a little at k = 2 (the control
  channel is overhead) and win from k ≈ 4. They are the only way a dense
  cluster gains, nearly k−1 times at the k tried.
- Second radios at gateways bought nothing for traffic inside cells.
- **A plausible combination**, not yet modelled: cells as each station's
  idle home channel for discovery and short traffic, and a negotiated
  data channel for bulk.

## 10. Firmware and protocol changes

Kept deliberately small (832 bytes of flash left):

| Change | Why | Cost |
|---|---|---|
| Always-active receive mode mask (config key) | the listening contract (§6.1) | a few dozen bytes in `follow_rung` |
| Retune command | multi-frequency (§9.3) | rearm receivers, rebase carrier sense: reuses existing paths |
| Per-frame SNR on broadcast reception | flood relay delay (§7.1) | one field appended to `EVT_BCAST` data events |
| Broadcast payload type for mesh packets | registry (broadcast ptypes 4-14 are free) | none |

Larger features (reservation frames at the link layer, per-frequency
peer state) wait for the measurements of phases 1-2. Some may never be
needed, and some would require widening the flash region past sector 0
first, which changes the flashing procedure.

## 11. Simulation and testing

**Status: phase 1 implemented** (topology, link gains, channels, retune
time in `demoapp/driver.py`; [drivers.md](drivers.md); tests in
`demoapp/test_driver.py`; scenario 1 in `demoapp/hidden_terminal.py`).
The rest of this section is what it was built to.

`driver.py --stations N` used to mix every station into every receiver:
all stations heard each other. A mesh needs a **topology**:

- a per-pair **gain matrix** (who hears whom, how loudly), including
  "not at all", so a chain A - B - C has hidden terminals;
- **several channels**, with a per-station current channel set through
  the control device, for phase 5;
- scripted **topology changes** (a link fading out, a station leaving).

Scenarios, each with delivery ratio, latency and **air time spent on
control traffic** as the outputs:

1. Chain of three (hidden terminals) on one channel. *Measured*
   (`results/hidden_terminal.md`): with s1 and s3 both sending bulk to
   s2, `chain` took 214/224 s against 153/159 s for `full` (two trials
   each), and s2 failed 425 receptions against 206; delivery was
   complete in both. Short messages (~0.8 s frames) showed no difference:
   hidden terminals cost long transmissions.
2. Star around one relay.
3. Two clusters joined by one link; then the link breaks and heals.
4. Ten stations, random positions: flood efficiency (frames per
   delivered packet).

Then on the stand: two boards can test a single hop with mesh framing, a
relay can be emulated by a host program, and real three-board work needs
a third board.

## 12. Operating and regulatory

- **Identification**: the callsign beacon meets the ID requirement
  automatically ([link.md](link.md#identifying-the-station-the-callsign-beacon),
  `beacon_auto 1`).
- **Unattended relays**: automatic and remote control of relaying
  stations is regulated, and differently by country. Check the local
  rules before leaving a relay running unattended.
- **No encryption**, as today; the net key separates networks, it does
  not hide content.

## 13. Open questions

1. **Compact header**: the full header is 9 bytes of a 27-byte frame. A
   flood-only compact form (drop the destination, 8-bit msg id) saves 3-4
   bytes per packet; is the complexity worth it?
2. **Mesh rung**: one fixed rung for the whole mesh (simple), or
   per-neighborhood (efficient, but adverts must carry it and the
   listening contract becomes negotiated)?
3. **Route discovery**: on demand (less control traffic when idle) or
   proactive with long intervals (routes ready when needed)? The
   simulation in §11 should decide it on air time.
4. **Rendezvous**: negotiated data channels or fixed home channels
   (§9.2)?
5. **IP**: carry IP over the mesh (`ip_tun.py` style) for standard
   applications, accepting header overhead, or keep IP at the edges as a
   gateway only?
6. **Third board**: needed for any real multi-hop measurement.

## 14. Order of work

| Phase | Work | Exit criterion |
|---|---|---|
| 1 | Topology matrix (and multiple channels) in `driver.py` | Chain-of-three scenario reproduces hidden-terminal losses -- **done** (`results/hidden_terminal.md`) |
| 2 | `meshd` skeleton: header, de-duplication, managed flooding of short messages; always-active mode mask | Ten simulated stations: every flooded message delivered, control air time measured |
| 3 | Adverts and the air-time metric; neighbor table from adverts, beacons and `EVT_PEERS` | Two-hop picture correct in the cluster scenario; advert air time under a set budget (e.g. 5 %) |
| 4 | Routed unicast for files: route discovery, per-hop queues, optional end-to-end acks | A file across three simulated hops, byte-exact; throughput per hop measured |
| 5a | Channel-assignment model (`mesh/`, `experiments/channel_assignment.py`) | Strategies ranked by throughput vs channels and density, calibrated on the C stack -- **done** (§9.4) |
| 5 | Multi-frequency: rigctld/SDR control, retune command, control and data channels | A bulk hop on a data channel while the control channel stays usable |
| 6 | Reservations, if phase 1-5 measurements show the need | Hidden-terminal loss reduced in the chain scenario |

Each phase ends in a measurement, recorded beside the others in
`results/`, before the next one starts.

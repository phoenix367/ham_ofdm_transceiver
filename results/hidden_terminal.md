# Hidden terminals on the virtual channel (mesh phase 1)

`demoapp/hidden_terminal.py --trials 2` (defaults: 3000-byte bulk items,
2 per sender, s3 staggered 3 protocol seconds after s1, time scale 4),
2026-11-30. Three `ofdm_console` stations over `driver.py --stations 3`;
both links primed to their working rung first; then s1 and s3 send to
s2 at once. Contention phase only, protocol time.

| Topology | Delivered | Time per trial | Sender timeouts (s1+s3) | Failed receptions at s2 |
|---|---|---|---|---|
| full  | 8/8 | 153, 159 s | 8 (2+2, 2+2) | 206 (100, 106) |
| chain | 8/8 | 214, 224 s | 10 (0+5, 0+5) | 425 (211, 214) |

- In `chain`, s1 and s3 cannot hear each other: s3, starting second,
  keys into s1's ~25-s burst windows at s2. Delivery takes ~40 % longer
  and s2 fails twice as many receptions; s3 takes the timeouts.
- In `full`, s3 defers to s1 by carrier sense; its 2 timeouts per trial
  are s2 holding one conversation at a time (busy drops), not collisions.
- Failed receptions include every receiver event that did not decode
  (header or data lost after a preamble was found), on all three of s2's
  mode receivers; the baseline of ~100 in `full` is the cost of three
  stations' traffic on one channel, the doubling is the hidden terminal.
- Short interactive messages (`--bulk 0`, ~0.8 s frames) showed no
  difference between the topologies in one run each: frames that short
  rarely overlap.

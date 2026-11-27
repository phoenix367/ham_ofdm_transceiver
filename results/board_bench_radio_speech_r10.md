# Board integration benchmark (2026-11-28 00:24)

A = 320047000851333438363436, B = 240041000551333438363436; 178 s total

| scenario | result | seconds | summary |
|---|---|---|---|
| attach | ok | 1.5 | A: rung 9 SNR -- (none in 60 s) peer_state 3 die 47.6 C; B: rung 9 SNR -- (none in 60 s) peer_state 3 die 46.2 C |
| warmup | ok | 11.0 | A->B: 3.0 s, handshake 5.1 s, rung 9, SNR -99.0 dB; B->A: 2.4 s, handshake 4.5 s, rung 10, SNR 22.9 dB |
| speech | ok | 164.3 | A->B: warm 1.74 s, first audio out 4.1 s, 11.36 s received, 72.3 % lost, 0 ok / 0 lost; B->A: warm 1.64 s, first audio out 7.66 s, 12.76 s received, 68.9 % lost, 0 ok / 0 lost |

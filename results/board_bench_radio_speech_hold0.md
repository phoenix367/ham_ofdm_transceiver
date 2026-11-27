# Board integration benchmark (2026-11-28 01:10)

A = 320047000851333438363436, B = 240041000551333438363436; 160 s total

| scenario | result | seconds | summary |
|---|---|---|---|
| attach | ok | 1.5 | A: rung 11 SNR -- (none in 60 s) peer_state 3 die 41.4 C; B: rung 11 SNR -- (none in 60 s) peer_state 3 die 43.4 C |
| warmup | ok | 26.2 | A->B: 19.0 s, handshake 21.0 s, rung 11, SNR 22.9 dB; B->A: 1.6 s, handshake 3.7 s, rung 11, SNR 21.5 dB |
| speech | ok | 131.4 | A->B: warm 1.61 s, first audio out 3.84 s, 29.24 s received, 28.9 % lost, 44 ok / 20 lost; B->A: warm 6.59 s, first audio out 3.82 s, 35.36 s received, 13.9 % lost, 88 ok / 47 lost |

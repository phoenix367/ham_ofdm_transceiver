# Board integration benchmark (2026-11-28 00:17)

A = 320047000851333438363436, B = 240041000551333438363436; 224 s total

| scenario | result | seconds | summary |
|---|---|---|---|
| attach | ok | 1.5 | A: rung 11 SNR -- (none in 60 s) peer_state 0 die 41.5 C; B: rung 11 SNR -- (none in 60 s) peer_state 0 die 43.5 C |
| warmup | ok | 65.4 | A->B: 32.0 s, handshake 34.1 s, rung 11, SNR 22.9 dB; B->A: 27.8 s, handshake 29.8 s, rung 11, SNR 22.9 dB |
| speech | ok | 156.1 | A->B: warm 1.8 s, first audio out 3.82 s, 30.56 s received, 25.7 % lost, 0 ok / 0 lost; B->A: warm 1.72 s, first audio out 3.84 s, 30.68 s received, 25.4 % lost, 46 ok / 16 lost |

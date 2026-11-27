# Board integration benchmark (2026-11-28 02:05)

A = 320047000851333438363436, B = 240041000551333438363436; 140 s total

| scenario | result | seconds | summary |
|---|---|---|---|
| attach | ok | 1.5 | A: rung 11 SNR -- (none in 60 s) peer_state 3 die 41.1 C; B: rung 11 SNR -- (none in 60 s) peer_state 3 die 42.9 C |
| warmup | ok | 8.4 | A->B: 1.4 s, handshake 3.4 s, rung 12, SNR 22.9 dB; B->A: 1.4 s, handshake 3.5 s, rung 12, SNR 22.5 dB |
| speech | ok | 128.7 | A->B: warm 1.33 s, first audio out 3.45 s, 41.12 s received, 0.0 % lost, 68 ok / 0 lost; B->A: warm 7.14 s, first audio out 3.39 s, 41.12 s received, 0.0 % lost, 68 ok / 0 lost |

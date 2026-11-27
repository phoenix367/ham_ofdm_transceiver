# Board integration benchmark (2026-11-28 00:33)

A = 320047000851333438363436, B = 240041000551333438363436; 491 s total

| scenario | result | seconds | summary |
|---|---|---|---|
| attach | ok | 1.5 | A: rung 7 SNR -- (none in 60 s) peer_state 3 die 42.1 C; B: rung 7 SNR -- (none in 60 s) peer_state 3 die 40.2 C |
| warmup | ok | 10.2 | A->B: 3.0 s, handshake 5.0 s, rung 7, SNR 22.9 dB; B->A: 1.6 s, handshake 3.7 s, rung 7, SNR 22.9 dB |
| speech | FAIL | 478.5 | RuntimeError: speech failed: ['A->B', 'B->A'] |

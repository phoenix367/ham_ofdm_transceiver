# Board integration benchmark (2026-11-28 01:07)

A = 320047000851333438363436, B = 240041000551333438363436; 238 s total

| scenario | result | seconds | summary |
|---|---|---|---|
| attach | ok | 1.5 | A: rung 12 SNR -- (none in 60 s) peer_state 0 die 41.8 C; B: rung 11 SNR +22.9 dB peer_state 3 die 42.8 C |
| warmup | ok | 84.5 | A->B: 44.8 s, handshake 46.9 s, rung 9, SNR 22.9 dB; B->A: 34.0 s, handshake 36.1 s, rung 11, SNR 22.9 dB |
| speech | ok | 151.4 | A->B: warm 1.57 s, first audio out 3.91 s, 31.68 s received, 22.9 % lost, 52 ok / 20 lost; B->A: warm 6.9 s, first audio out 3.38 s, 22.76 s received, 44.6 % lost, 0 ok / 0 lost |

# Board integration benchmark (2026-11-28 02:37)

A = 320047000851333438363436, B = 240041000551333438363436; 140 s total

| scenario | result | seconds | summary |
|---|---|---|---|
| attach | ok | 1.5 | A: rung 12 SNR +22.5 dB peer_state 3 die 41.6 C; B: rung 11 SNR +22.9 dB peer_state 3 die 43.3 C |
| warmup | ok | 8.4 | A->B: 1.2 s, handshake 3.2 s, rung 12, SNR 22.9 dB; B->A: 1.6 s, handshake 3.7 s, rung 11, SNR 22.5 dB |
| speech | ok | 128.8 | A->B: warm 1.58 s, first audio out 3.41 s, 41.12 s received, 0.0 % lost, 68 ok / 0 lost; B->A: warm 6.83 s, first audio out 3.46 s, 41.12 s received, 0.0 % lost, 68 ok / 0 lost |

# Board integration benchmark (2026-11-29 12:07)

A = 320047000851333438363436, B = 240041000551333438363436; 2527 s total (quick)

| scenario | result | seconds | summary |
|---|---|---|---|
| attach | ok | 1.5 | A: rung -1 SNR -- (none in 60 s) peer_state 0 die 41.8 C; B: rung -1 SNR -- (none in 60 s) peer_state 0 die 43.6 C |
| warmup | ok | 65.9 | A->B: 58.9 s, handshake 60.9 s, rung 12, SNR 16.2 dB; B->A: 1.4 s, handshake 3.5 s, rung 12, SNR 22.5 dB |
| message | ok | 21.4 | A->B: [1.5, 1.5] s; B->A: [1.4, 1.5] s |
| chat | ok | 20.8 | all 14.6 s, arrivals {'A->B': [6.5, 12.9], 'B->A': [11.1, 14.7]} |
| bulk | ok | 10.2 | A->B: [2.8] s; B->A: [2.9] s |
| file | FAIL | 279.4 | RuntimeError: file fBA.bin B->A not complete in 253 s (0/0 parts handed) |
| file_bidir | FAIL | 435.0 | RuntimeError: bidirectional files did not both complete: A got 0, B got 1 |
| file_chat | FAIL | 481.6 | RuntimeError: file B->A with chat not complete |
| bcast | ok | 313.0 | A->B: 6.9 s, 4 ok / 0 lost, exact True; B->A: 5.7 s, 4 ok / 0 lost, exact True |
| bcastfile | ok | 347.2 | A->B: 1024/1024 B in 23.8 s, 44 ok / 0 lost; B->A: 1024/1024 B in 23.0 s, 44 ok / 0 lost |
| bcast_msg | ok | 381.0 | bcast A->B, msg B->A: bcast 23.6 s (0 lost), reply queued at 5.7 s arrived 137.0 s after the end; bcast B->A, msg A->B: bcast 23.0 s (0 lost), reply queued at 5.0 s arrived 137.4 s after the end |
| speech | ok | 136.2 | A->B: warm 5.26 s, first audio out 3.52 s, 13.12 s received, 0.0 % lost, 24 ok / 0 lost; B->A: warm 7.31 s, first audio out 3.37 s, 13.12 s received, 0.0 % lost, 23 ok / 0 lost |
| speech_file | ok | 32.0 | A->B: 28.5 s (70.2 B/s) |

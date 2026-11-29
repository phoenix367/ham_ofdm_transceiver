# Board integration benchmark (2026-11-29 13:25)

A = 320047000851333438363436, B = 240041000551333438363436; 655 s total (quick)

| scenario | result | seconds | summary |
|---|---|---|---|
| attach | ok | 1.5 | A: rung -1 SNR -- (none in 60 s) peer_state 0 die 41.5 C; B: rung -1 SNR -- (none in 60 s) peer_state 0 die 43.5 C |
| warmup | ok | 70.9 | A->B: 63.9 s, handshake 65.9 s, rung 12, SNR 16.2 dB; B->A: 1.4 s, handshake 3.5 s, rung 12, SNR 22.5 dB |
| message | ok | 21.9 | A->B: [1.4, 1.5] s; B->A: [1.5, 1.5] s |
| chat | ok | 49.5 | all 43.2 s, arrivals {'A->B': [38.0, 41.6], 'B->A': [39.8, 43.4]} |
| bulk | ok | 10.5 | A->B: [2.9] s; B->A: [3.1] s |
| file | ok | 49.9 | A->B: 2000 B in 20.8 s (95.9 B/s), exact True, tx 2 to 0 retx 0; B->A: 2000 B in 23.5 s (85.1 B/s), exact True, tx 2 to 0 retx 0 |
| file_bidir | ok | 106.5 | 1000 B each way, both in 102.9 s (19.4 B/s aggregate) |
| file_chat | ok | 58.7 | file A->B, chat B->A: file 14.2 s (70.3 B/s), chat latency [14.2, 13.2]; file B->A, chat A->B: file 14.5 s (69.0 B/s), chat latency [14.4, 13.4] |
| bcast | ok | 20.0 | A->B: 2.2 s, 4 ok / 0 lost, exact True; B->A: 12.1 s, 4 ok / 0 lost, exact True |
| bcastfile | ok | 63.9 | A->B: 1024/1024 B in 27.7 s, 44 ok / 0 lost; B->A: 1024/1024 B in 30.3 s, 44 ok / 0 lost |
| bcast_msg | ok | 91.6 | bcast A->B, msg B->A: bcast 27.7 s (0 lost), reply queued at 9.7 s arrived 21.6 s after the end; bcast B->A, msg A->B: bcast 19.4 s (0 lost), reply queued at 1.4 s arrived 21.4 s after the end |
| speech | ok | 80.7 | A->B: warm 8.04 s, first audio out 3.4 s, 13.12 s received, 0.0 % lost, 24 ok / 0 lost; B->A: warm 6.7 s, first audio out 3.42 s, 13.12 s received, 0.0 % lost, 23 ok / 0 lost |
| speech_file | ok | 28.4 | A->B: 24.9 s (80.4 B/s) |

# The supervisor page, scenario by scenario

The full page (`python -m supervisor.server`, http://127.0.0.1:8800): on the left the simulator's viewer with the
supervisor's overlay, on the right the live Petri net, the job, the arm FSMs, the cell ledger, the scenarios, the audit,
the shield's decisions, the events and the I/O. Hand-written recipes, seed-1 errors. The panels are polled, so the overlay and the
side panel can be about a second apart.

| scenario | running | done |
|---|---|---|
| S1: two arms carry the beam (`s1`) | [both arms in SYNC_CARRY](s1_beam_running.jpg) | [beam on stand pair 2](s1_beam_done.jpg) |
| S2: hand-over through stand pair 2 (`s2`) | [B picks, zone H locked by B](s2_handover_running.jpg) | [bar on table B](s2_handover_done.jpg) |
| S3: sort from a shared belt (`s3`) | [A picks, B waits for its permit](s3_sort_running.jpg) | [8 of 8 sorted](s3_sort_done.jpg) |
| S4: A holds the tray, B seals it (`s4`) | [B dispenses, zone P locked by B](s4_seal_running.jpg) | [tray on the outfeed table](s4_seal_done.jpg) |

S3 was photographed with the page closed while the scenario ran: without a GPU, drawing the 3D view slows the simulator below real time
and belt picks are then missed.

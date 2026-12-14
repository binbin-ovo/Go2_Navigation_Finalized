# Stove evaluation, 2026-12-04

Ten counted, filmed autonomous runs of "Go to the stove and stop." on the real Go2, one click each. Start: about 2.5 m from the stove, facing it. The operator judged each result by eye.

**Result: 3 successes, 2 partial, 5 failures.** "Partial" means the robot walked to the stove but stopped more than about 0.5 m short.

| Run | Trial | Code | Outcome recorded by the robot | Operator | Moves | What happened |
|---|---|---|---|---|---|---|
| 1 | 1Gep0s | 6f8a913 | BLOCKED_OR_NO_USEFUL_ACTION | fail | 1 | one 0.77 m step; the model's path was then shorter than the 0.30 m minimum step, so nothing more was allowed (head ~1.0 m away) |
| 2 | suvY5B | a5d9d4d | MOVE_BUDGET_EXHAUSTED | fail | 10 | two steps; the stove left the view at 0.42 m clear, 2 cm above the arrival rule; 8 search turns away |
| 3 | TNhEBb | dc15377 | MOVE_BUDGET_EXHAUSTED | fail | 10 | the second view could not be matched to the first; 10 left search turns, never re-found |
| 4 | pVtGr0 | a529b68 | MODEL_STOPPED_ARRIVAL_UNVERIFIED | success | 2 | two steps; arrival when the stove filled the view (head ~0.43 m) |
| 5 | FMq5Rs | a529b68 | MODEL_STOPPED_ARRIVAL_UNVERIFIED | success | 4 | search right overshot, turn back left, two steps; model STOP accepted at 0.35 m clear |
| 6 | vYKdMy | a529b68 | MODEL_STOPPED_ARRIVAL_UNVERIFIED | partial | 2 | model STOP accepted too early (head ~0.65 m) |
| 7 | JzSUTa | a529b68 | MODEL_STOPPED_ARRIVAL_UNVERIFIED | fail | 1 | model STOP accepted after one step (head ~1.04 m) |
| 8 | rONIb7 | 8f25c27 | BLOCKED_OR_NO_USEFUL_ACTION | fail | 3 | the stove's mark was never matched across views; 3 search turns away, then blocked by a wall |
| 9 | KChXDw | a60a670 | MODEL_STOPPED_ARRIVAL_UNVERIFIED | success | 3 | two steps; early model STOP sent back for another look; 0.23 m final step (head ~0.39 m) |
| 10 | SFgTxH | a60a670 | SENSOR_OR_CONTROL_FAILURE | partial | 2 | two steps; a 0.05 m final step was refused by the controller (head ~0.69 m) |

For run 10 the ledger counts two steps. The executor's summary records three attempts, including the rejected final request.

The code changed between runs (the commit is in each row). The main changes: the 0.30 m / 20° minimum step and turn were lowered so short corrections are possible, and a model STOP far from the target is no longer accepted on an unconfirmed mark. The dishwasher search runs the next day ([report](DISHWASHER_SEARCH_EVALUATION_20261205.md)) used the remembered-target approach that replaced most of this logic.

# Cancelling a request of the native kernel

## Goal

The user can stop a long request of the native kernel (the debug server, `?kernel=http`) from the UI. The kernel ends the request soon after the click, and the session lives on, unchanged, as if the request had never been sent. The kernel as WebAssembly keeps its way of cancelling: the worker is ended and the client restores the part in a new session.

## Principle

**A stop is an abort the request asks for, raised where the kernel already reports its work, and caught only at the boundary that discards what the request did.**

The kernel already has both halves:

- **Points every long computation passes often.** `Trace::count` is called in the inner loops of the kernel: evaluations of curves and surfaces through their enums, steps of Newton, Gauss-Newton and the root search, steps of a march, projections, pairs of a subdivision, blend sections, fits and classifications. `Trace::span` brackets the phases between them. With no recording, each costs one comparison. A stop is checked in both, so no loop gets a call of its own just for stopping.
- **A boundary that discards a half-done request.** `Session::handle` runs every request on a clone of the session's state and keeps the clone only on success. Shared contents are changed through `Arc::make_mut` on the clone, so the original always keeps its own copy. The caches tolerate an abort: a `OnceLock` that a build left stays empty, and a keyed cache builds outside its lock and takes the lock even after another thread panicked while holding it (a poisoned lock). A bug in any layer, on any thread, already unwinds to this boundary and leaves the session and the other sessions of the process as they were.

A stop is an unwind with its own payload. It takes the path a bug takes, except that no guard below the request treats it as a bug. No layer between the trace and the session knows about stopping.

## Rules

1. **Token.** Every request the server runs has a stop token of its own: a shared flag, set from outside, never cleared. It lives as long as the request.
2. **Raise.** `Trace::count` and the entry of `Trace::span` check the token of the thread. If it is set, they unwind with the payload `Stopped`, through `resume_unwind`, which skips the panic hook, so no stop is logged as a panic. They never raise while the thread is already unwinding: a second panic during an unwind would abort the process.
3. **Fast path.** A process-wide count of the tokens that are set and still alive decides whether the thread's token is read at all. Without a pending stop, a check costs one relaxed read of that count. The read is relaxed because the stop only has to become visible to the thread; it hands over no data.
4. **Threads.** The token passes to the threads of the pool where a phase calls them (`Helpers::call`) and where work is run on the pool (`on_pool`), once per thread, and is installed by a guard. A thread of the pool works for one phase and so for one request, whose token it carries. A parallel phase checks the token before each item, so that once its token is set it starts no further items.
5. **Pass on.** Every guard below the request passes `Stopped` on unchanged. `Bug::guard` resumes it, so a stop never writes a reproduction file and never becomes a failed feature. The pool passes it on at the join, as it does a bug.
6. **Catch.** Exactly one place catches `Stopped`: `Stop::run` in the trace crate. It installs the token *inside* the closure it catches, so that the stop cannot escape it. `Session::handle` takes the token of its request, wraps its `Bug::guard` in `Stop::run`, discards the clone and answers with the error `Stopped`. The session's lock is never poisoned by a stop. A transport that cannot stop a request in place (the WebAssembly kernel) passes a token it never sets.
7. **Coverage.** A computation reaches a check (a counter or a span) at least once per pass over its data. A loop needs a check in every round if its rounds pass over the same data again and again: an iteration until convergence, a factorization, a product of matrices, a march. A loop that reads input from outside the kernel, such as a file, needs one too. A single pass over data the kernel computed needs none: computing that data passed checks, so the pass takes no longer than computing it did. Counters keep their purpose of measuring work. Because the counters are also where stops are checked, removing or merging a counter must keep this rule.
8. **Counters stay a function of the input.** New counters in shared code must not make a feature's counts depend on what ran before it in the process. A process-wide table that depends only on constants (the cap tables, limit weights and degree-raising matrix of subd) is built unrecorded (`Trace::unrecorded`). Its build is work of the process, not of the feature that happens to ask first. It stays stoppable, because the stop check does not depend on the recording.
9. **No lock that panics when poisoned around a check.** If a lock that panics when it finds itself poisoned is held at a check, a stop would make the lock unusable for every later request of the process. Every lock that a check can run under takes the lock even when it is poisoned. Its data must then stay consistent when a holder unwinds.

## Cases

| Where the request is when the stop arrives | What happens | Session afterwards |
|---|---|---|
| In a feature (`Part::run`, inside `Bug::guard`) | `Bug::guard` resumes the stop; `Stop::run` in `Session::handle` answers `Stopped` | Unchanged |
| In a request outside any feature (tessellation, save, measuring) | `Stop::run` in `Session::handle` answers `Stopped` | Unchanged |
| On a thread of the pool | The item ends; the phase starts no further items, passes the stop on at the join, then as above | Unchanged |
| Between two checks (one pass over computed data, a JSON decode of a file by the serialization library) | The stop takes effect at the next check | Unchanged, later |
| Before the first check of a request without any (the handshake, small queries) | The request ends normally; the stop has no effect | The request's result |
| Stopped at a breakpoint under gdb | The stop takes effect when the kernel runs on. A drawing the debugger calls meanwhile ends without a picture; its envelope says that the request was stopped | Unchanged |
| The stop arrives after its exchange ended | The server ignores it for every later exchange: it stops only exchanges up to the number it names | Untouched |
| The stop arrives before its exchange started on the server | The server keeps the number; the exchange starts with its token already set and ends at its first check | Unchanged |
| The running request is the client's own (the handshake, restoring the part, an autosave) | The client does not offer to cancel it; the busy badge shows no button | — |
| Requests wait behind the running one | The `display` requests among them are dropped at the click; the `command`s run after the stopped one | Unchanged by the dropped ones; changed by the commands as the UI expects |
| The kernel as WebAssembly (worker) | No token is ever set and the check compiles to nothing. A panic aborts in WebAssembly, so the worker is ended as before | Lost, then restored from the autosave, without asking for the cancelled request again (see [Restarting the kernel](kernel-restart.md)) |

## Server

- Every exchange of a session carries a number in the header `X-Exchange`, counted up by the transport. The transport sees only bytes and cannot read the request's id without decoding the request, and the server should not decode a request twice. That is why the number comes from the transport.
- Per session the server keeps, apart from the lock of the session, the token of the running exchange with its number, and the highest number a stop has named. An exchange that starts with a number at or below that mark starts with its token set. `POST /api/kernel/stop` with the session's header and `X-Exchange` raises the mark and sets the token of the running exchange if its number is at or below it. A stop for an unknown session is ignored.
- Every HTTP request runs on a thread of its own. The threads only carry requests; the kernel's parallel work runs on the pool. So a stop never waits for a free thread behind running requests. If the system refuses a thread, that one request is dropped (its connection closes, and the UI finds the kernel unreachable), and the server goes on.

## Client

- `HttpTransport` is cancellable. Its `cancel` posts the stop for the pending exchange and lets the exchange resolve with the kernel's reply: `Stopped`, or the normal reply if the request ended first. The contract of `CancellableTransport.cancel` names both ways: the session ends (worker), or the kernel answers (HTTP).
- The client turns a `Stopped` reply into the outcome `cancelled` and reports the event `stopped`. The session lives on.
- **What Cancel ends: what the user waits for.** That is the running request, plus the waiting requests that only compute what is shown. The UI sends its work as several requests: a feature page reads the feature's input and then previews, and a refresh is followed by the preview again. A Cancel that stopped only the running request would let the computation the user meant run right after it. So the client drops the waiting requests whose role is `display`: they resolve `cancelled` without being sent. The waiting `command`s still run, because dropping one would leave the session out of step with the UI (`endPreview`, an edit, opening a part) or the user without what they asked for (an export). Every request has its role in one table, `REQUEST_ROLES` of the client; a new kind of request does not compile until it has one:
  - `display`: preview, featureInput, refresh, previewSketch, previewSubd, and the queries that change nothing: inspect, measure, massProperties, curvatureAt, curvatureMap, normalMap, comb, continuity, interference, interferenceRegion, direction, evaluate, evaluateVariables, dimensionCandidates, tangentChain, smoothNeighbours, planeWays, snapPoints, unwrapStage, subdFrame, selectSubd, checkSubd.
  - `command`: every other request. That includes the drags of a sketch, which move the open sketch that `endDrag` commits, and `assembly` as a whole, whose kind does not tell its changing requests from its queries. The client's own requests (the handshake, the fonts, restoring the part, the autosave) are all commands.
  
  Whoever sent a dropped request handles `cancelled` as it handles a stopped one: it keeps showing what it showed. When the session is lost (worker), the remaining commands are dropped as well, because they belonged to it.
- The client cancels only requests of the user, both ways, because a stopped handshake, restore or autosave would leave the client without a part or with a stale autosave.
- The store tells the user "Cancelled." on the event `stopped`. For a lost session it keeps its notice that the part was restored from the autosave.
- A stopped preview returns the page to the last preview shown, with the parameters of that preview where the input was decided, as a refused preview does. A stopped refresh takes back the quality it announced, so that the next refresh asks again.

## Costs

- `Trace::count` and `Trace::span` get one relaxed read of a process-wide count and one comparison. The count is a cache line that is written only when a stop is asked for and when a stopped token dies. Measured below: 0.12 % more instructions.
- Per request: one token (one allocation). Per participant of a parallel phase and per `on_pool`: one clone of the token and two writes of a thread local.
- The new counters cost one comparison each at `Off`. Each sits in a loop whose rounds do at least O(n) work, or that reads a file:
  - `ConjugateGradientRounds`: each round of conjugate gradients applies the operator.
  - `MatrixRounds`: a row or column of a dense factorization (Cholesky, QR, the dependent rows), a row of a Jacobi sweep, a row of a product, a vector of a null-space basis.
  - `FlatteningSteps`: each step of the least-strain solve of a flattening, including the chord steps that reuse a factor.
  - `StepInstances`: each instance read from a STEP file.

## Coverage applied

The coverage rule was applied where the review of this design found loops without a check:

- the subd limit solve and the embedding, through conjugate gradients;
- the flattening's strain solve;
- every dense solve: a Gauss-Newton step of a large sketch, the fits and caps of subd, the null spaces of constraints;
- reading STEP, which also runs on every regeneration of an Import feature.

A sweep of the whole kernel against the rule is still open. A loop found without a check gets the counter that names its work, or one of its own.

## Limits

- The latency of a stop is the work between two checks. A single pass over computed data and the decoding of a part file by the serialization library contain no check.
- An endless loop without a check is not stopped; the server has to be restarted.
- A `Drop` that panics during an unwind aborts the process. This is not new; a stop only makes unwinds more frequent. None of the kernel's `Drop` implementations reaches a check.

## Rejected

- **Stopping only the running request** (the first version of this design). It reproduced in the UI as "Cancel does not work": on a feature page, the click stopped the reading of the feature's input, and the preview queued behind it, the operation the user meant, ran for seconds afterwards.
- **Marking the requests to drop by a flag the store sets when it sends them**, instead of the table by kind. The protocol knows what each kind of request does; one table keeps the decision in one place.

- **One process per session, killed on cancel.** The debug bridge runs `pm-server` under gdb as one program. Breakpoints would not hit in the children, and the session would be lost, so restoring would regenerate the part, which may be the very computation that was cancelled.
- **Checks only at spans.** Too coarse: a whole march, a whole sketch solve or a whole STEP import lies between two spans.
- **Abandoning the session from the client after a second click.** It would leave a server thread computing for a session nobody uses. The coverage rule is the answer to a slow stop instead.

## Measurement

2026-12-13, Ryzen 7 5800X, WSL2, release builds of `pm-testing` at the base commit `645f3e0e7` and with this change.

| | Base | With stops | Change |
|---|---|---|---|
| Instructions, `RAYON_NUM_THREADS=1 perf stat -e instructions:u -- pm-testing build --jobs 1` (every part) | 413.81 G | 414.32 G | +0.12 % |
| Checksums of the replies of `pm-testing open --runs 1` (964 parts) | | | all equal |

A stop over HTTP against the debug server (dev profile), measured from the POST of the stop to the reply `stopped` of the open it stops: 30 ms in `perf/large-cage-of-25-boxes` (an open of 2.0 s, stopped at 0.5 s) and 70 ms in `perf/boss-on-a-plate-with-900-holes` (0.6 s, stopped at 0.15 s), both including the HTTP round trip. Both sessions answered the next request normally.

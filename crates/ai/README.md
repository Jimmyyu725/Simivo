# `simivo-ai` — Generic Deterministic AI Framework (API v1)

Pure-standard-library, zero-`unsafe`, host-driven AI modules for Simivo.
No wall-clock access, no nondeterministic hash iteration, and no game-specific
types (no units, economies, factions, resources, or maps).

## Contract (`API_VERSION = 1`)

- **Crate**: `simivo-ai` (`crates/ai`, edition 2024, `rust-version = "1.101"`, `[lints] workspace = true`)
- **Clock & Epoch Semantics**:
  - Host supplies monotonic `(epoch: Epoch, tick: SimTick)` on every update.
  - **Stale epoch** (`epoch < active_epoch`): rejected with `Err(AiError::StaleEpoch)` (or `ClockAction::StaleEpoch`) without mutating state.
  - **Epoch advance** (`epoch > active_epoch`) or **tick rewind** (`tick < last_tick`): resets transient state completely (memory, blackboard, event queue, FSM state/history, BT active nodes and cooldowns).
  - **`ScopedHandle<T>`**: binds any live target ID to its `epoch`; `resolve(current_epoch)` rejects handles from older generations.
- **Modules**:
  1. `perception`: `SenseChannel`, `Stimulus<P, T>`, `SensorFilter`, `GridVisibility`, `PerceptionSnapshot<P, T>` (visibility-filtered, order-invariant canonical collection).
  2. `memory`: `MemoryStore<P, T>` (bounded, internal `RedactedId` never leaked in `MemoryFact` or `Debug`, disproof + overflow-safe elapsed-tick TTL runs before refresh), `Blackboard<K, V>`.
  3. `events`: `EventBus<E>`, `AiEvent<E>`, `EventCursor` (bounded priority/chronological mailbox, auto-resets cursors across epochs).
  4. `fsm`: `StateMachine<S>`, `StateHandler`, `Transition`, `TransitionRecord`, `FsmStepReport`, `StuckMonitor` (interrupt guard, legality check, self/same-tick re-entry rejection, strict `on_exit`/`on_enter` pairing, bounded transitions per tick).
  5. `bt`: `BehaviorTree<C, A>`, `BtBuilder`, `BtNode`, `BtState`, `BtHandler`, `BtStatus`, `AbortReason`, `CooldownPolicy`, `BtTraceEvent` (validated strict tree, reactive preemption in `ReactiveSelector`/`ReactiveSequence`/`Parallel`/`Guard`/`Timeout`, innermost-first `abort_action` cleanup with full subtree reset).
  6. `decision`: `DecisionClock`, `ClockAction`, `DecisionRng` (SplitMix64), `ScoredOption`, `WeightedOption`, `rank_options`, `select_best`, `select_with_hysteresis`, `select_weighted`.

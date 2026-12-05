// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! Event scheduler (weft-design docs/23); see [`Scheduler`].

// Initiator ids index `State::inits`; they are created by `spawn` and never removed.
#![allow(clippy::indexing_slicing)]

use std::any::Any;
use std::collections::BTreeMap;
use std::panic::{self, AssertUnwindSafe};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::Duration;

use super::external::{self, ExternalError};
use super::{BoardSim, Clock, Drive, Edge, Message, Nack, NetState, SimTime};
use crate::board::{Board, Rails};
use crate::library::Library;

/// Default quantum: initiators synchronise at every transaction.
const DEFAULT_QUANTUM: Duration = Duration::from_nanos(0);

/// Scheduling decisions in one [`Scheduler::run_until`] before it reports a runaway.
const MAX_STEPS: usize = 10_000_000;

/// The time of whatever runs now: an initiator's local time, or a model event's time. Unlike
/// [`VirtualClock`](super::VirtualClock) it can be set back (the scheduler sets it to each
/// event), and a transfer does not move it.
#[derive(Debug, Clone, Default)]
struct ContextClock(Arc<AtomicU64>);

impl ContextClock {
    fn set(&self, t: SimTime) {
        self.0.store(t.as_nanos(), Ordering::SeqCst);
    }
}

impl Clock for ContextClock {
    fn now(&self) -> SimTime {
        SimTime::from_nanos(self.0.load(Ordering::SeqCst))
    }
}

/// Which change of a net an initiator waits for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeDir {
    /// The net becomes high.
    Rising,
    /// The net becomes low.
    Falling,
    /// Any change, including to floating or contention.
    Any,
}

impl EdgeDir {
    fn matches(self, state: NetState) -> bool {
        match self {
            Self::Rising => state == NetState::High,
            Self::Falling => state == NetState::Low,
            Self::Any => true,
        }
    }
}

/// One scheduling decision or net change, for checking determinism and for debugging.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TraceEntry {
    /// When (global time; an initiator's local time for what it does).
    pub at: SimTime,
    /// What happened.
    pub what: String,
}

/// Why a run stopped early.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RunError {
    /// An initiator panicked. The run cannot continue; the initiator is done.
    Panicked {
        /// The initiator's name.
        initiator: String,
        /// The panic message.
        message: String,
    },
    /// An external initiator broke the protocol, failed or disconnected (docs/23 §9).
    External {
        /// The initiator's name.
        initiator: String,
        /// What went wrong.
        message: String,
    },
    /// More than ten million scheduling decisions without reaching the end time.
    Runaway {
        /// Global time when the run gave up.
        at: SimTime,
    },
}

impl std::fmt::Display for RunError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Panicked { initiator, message } => {
                write!(f, "initiator {initiator} panicked: {message}")
            }
            Self::External { initiator, message } => {
                write!(f, "external initiator {initiator}: {message}")
            }
            Self::Runaway { at } => write!(f, "no progress past {at} (too many events)"),
        }
    }
}

impl std::error::Error for RunError {}

/// A net name the board does not have.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnknownNet(pub String);

impl std::fmt::Display for UnknownNet {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "no net {}", self.0)
    }
}

impl std::error::Error for UnknownNet {}

/// Unwinds an initiator thread when the scheduler is dropped while the initiator waits.
struct Shutdown;

/// Ends an external initiator's thread with its error (reported as [`RunError::External`]).
struct ExternalFailure(ExternalError);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Turn {
    Scheduler,
    Initiator(usize),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Status {
    Queued,
    Waiting,
    Running,
    Done,
}

#[derive(Debug)]
struct Init {
    name: String,
    local: SimTime,
    status: Status,
    /// Net (full name) and direction while waiting for an edge.
    waiter: Option<(String, EdgeDir)>,
    /// The queue entry that resumes this initiator.
    entry: Option<(SimTime, u64)>,
    /// Set when an edge, not the timeout, ended the wait.
    woken_by: Option<SimTime>,
}

struct State {
    board: BoardSim,
    clock: ContextClock,
    global: SimTime,
    quantum: Duration,
    queue: BTreeMap<(SimTime, u64), usize>,
    seq: u64,
    inits: Vec<Init>,
    turn: Turn,
    edges_seen: usize,
    trace: Vec<TraceEntry>,
    panicked: Option<RunError>,
    shutdown: bool,
}

impl State {
    fn log(&mut self, at: SimTime, what: String) {
        self.trace.push(TraceEntry { at, what });
    }

    /// Queues initiator `id` to resume at `at`, replacing an earlier entry.
    fn enqueue(&mut self, id: usize, at: SimTime) {
        self.dequeue(id);
        self.seq += 1;
        let key = (at, self.seq);
        self.queue.insert(key, id);
        self.inits[id].entry = Some(key);
        self.inits[id].status = Status::Queued;
    }

    fn dequeue(&mut self, id: usize) {
        if let Some(key) = self.inits[id].entry.take() {
            self.queue.remove(&key);
        }
    }

    /// Settles the nets at `at` and wakes initiators waiting for the new edges.
    fn settle_at(&mut self, at: SimTime) {
        self.clock.set(at);
        self.board.settle();
        let new: Vec<_> = self
            .board
            .edges()
            .get(self.edges_seen..)
            .unwrap_or_default()
            .to_vec();
        self.edges_seen = self.board.edges().len();
        for edge in new {
            self.log(edge.at, format!("{} -> {:?}", edge.net, edge.state));
            for id in 0..self.inits.len() {
                let wakes = matches!(&self.inits[id].waiter,
                    Some((net, dir)) if *net == edge.net && dir.matches(edge.state));
                if wakes {
                    self.inits[id].waiter = None;
                    self.inits[id].woken_by = Some(edge.at);
                    let at = edge.at.max(self.global);
                    self.enqueue(id, at);
                    let what = format!("{} wakes on {}", self.inits[id].name, edge.net);
                    self.log(at, what);
                }
            }
        }
    }
}

struct Shared {
    state: Mutex<State>,
    turn_changed: Condvar,
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, State> {
        // A panicking initiator poisons the lock; the state stays consistent because every
        // change is made before user code runs, so the poison is ignored.
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn wait<'a>(&self, guard: MutexGuard<'a, State>) -> MutexGuard<'a, State> {
        self.turn_changed
            .wait(guard)
            .unwrap_or_else(PoisonError::into_inner)
    }
}

/// Event scheduler: runs several initiators and the chip models of a board in one deterministic,
/// loosely timed simulation (weft-design docs/23).
///
/// - **Targets** are the chip models of a [`BoardSim`]: they answer transactions and say when they
///   change state on their own ([`I2cTarget::next_event`](super::I2cTarget::next_event)).
/// - **Initiators** are blocking closures ([`Scheduler::spawn`]): a test bench, an embedded-hal
///   driver, firmware logic. Each runs on its own thread, but only one thread runs at a time: the
///   scheduler hands a baton to whoever is due next and waits until it comes back. So blocking
///   drivers run unchanged ([`Cx`] implements `DelayNs`, [`Cx::i2c`] implements `I2c`), and the
///   operating system never decides the order.
///
/// # Order
///
/// Events run by time. At equal times model events come first (the state a chip reaches at `t`
/// is visible to everyone acting at `t`), then initiators in the order they were queued. The
/// [`trace`](Scheduler::trace) records every decision; the same inputs give the same trace.
///
/// # Quantum
///
/// An initiator has its own local time, never behind the scheduler's global time. With quantum 0
/// (the default) it synchronises before every transaction and net access, so everything happens
/// in global order. With a quantum `q > 0` delays only move its local time until it is more than
/// `q` ahead (temporal decoupling, as in TLM-2.0 loosely timed models): fewer handovers, but an
/// event another party causes inside the window may be seen up to `q` late.
///
/// # Limits
///
/// A transfer is atomic: it runs at its start time and edges it causes appear at its end
/// (as in [`BoardSim`]).
pub struct Scheduler {
    shared: Arc<Shared>,
    threads: Vec<JoinHandle<()>>,
}

impl std::fmt::Debug for Scheduler {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let st = self.shared.lock();
        f.debug_struct("Scheduler")
            .field("global", &st.global)
            .field("initiators", &st.inits)
            .finish_non_exhaustive()
    }
}

impl Scheduler {
    /// A scheduler at time zero over the models of `board` (see [`BoardSim::new`]).
    ///
    /// # Errors
    /// When the board simulation cannot be built.
    /// @relation(PRT-013, scope=function)
    pub fn new(board: &Board, library: &Library, rails: &Rails) -> Result<Self, String> {
        let clock = ContextClock::default();
        let board = BoardSim::new(board, library, rails, clock.clone())?;
        let edges_seen = board.edges().len();
        let state = State {
            board,
            clock,
            global: SimTime::ZERO,
            quantum: DEFAULT_QUANTUM,
            queue: BTreeMap::new(),
            seq: 0,
            inits: Vec::new(),
            turn: Turn::Scheduler,
            edges_seen,
            trace: Vec::new(),
            panicked: None,
            shutdown: false,
        };
        Ok(Self {
            shared: Arc::new(Shared {
                state: Mutex::new(state),
                turn_changed: Condvar::new(),
            }),
            threads: Vec::new(),
        })
    }

    /// How far an initiator may run ahead of global time (default zero: always synchronised).
    /// @relation(PRT-015, scope=function)
    pub fn set_quantum(&mut self, quantum: Duration) {
        self.shared.lock().quantum = quantum;
    }

    /// Global time: everything before it has happened.
    pub fn now(&self) -> SimTime {
        self.shared.lock().global
    }

    /// Adds an initiator that starts at the current global time, after initiators added
    /// earlier. It runs only inside [`run_until`](Self::run_until).
    ///
    /// # Errors
    /// When the operating system cannot start a thread.
    /// @relation(PRT-014, scope=function)
    pub fn spawn<F>(&mut self, name: &str, f: F) -> std::io::Result<()>
    where
        F: FnOnce(Cx) + Send + 'static,
    {
        let id = {
            let mut st = self.shared.lock();
            let id = st.inits.len();
            let local = st.global;
            st.inits.push(Init {
                name: name.to_owned(),
                local,
                status: Status::Queued,
                waiter: None,
                entry: None,
                woken_by: None,
            });
            st.enqueue(id, local);
            id
        };
        let cx = Cx {
            shared: Arc::clone(&self.shared),
            id,
        };
        let name = name.to_owned();
        let handle = std::thread::Builder::new()
            .name(format!("sim-{name}"))
            .spawn(move || run_initiator(cx, &name, f))?;
        self.threads.push(handle);
        Ok(())
    }

    /// Adds an external simulator as an initiator, connected through `stream` (a TCP or Unix
    /// socket, a child's stdin/stdout); see the protocol in docs/23 §9. It starts like
    /// [`spawn`](Self::spawn); a protocol error, a failure or a disconnect before `bye` stops the
    /// run with [`RunError::External`].
    ///
    /// # Errors
    /// When the operating system cannot start a thread.
    /// @relation(PRT-017, scope=function)
    pub fn spawn_external<S>(&mut self, name: &str, stream: S) -> std::io::Result<()>
    where
        S: std::io::Read + std::io::Write + Send + 'static,
    {
        self.spawn(name, move |cx| {
            if let Err(error) = external::serve(&cx, stream) {
                panic::resume_unwind(Box::new(ExternalFailure(error)));
            }
        })
    }

    /// Runs every event up to and including time `t`, then moves global time to `t`.
    ///
    /// Initiators still waiting for an edge at the end stay waiting (see
    /// [`waiting`](Self::waiting)); a later call can resume them.
    ///
    /// # Errors
    /// When an initiator panicked, or after too many events without reaching `t`.
    /// @relation(PRT-013, scope=function)
    pub fn run_until(&mut self, t: SimTime) -> Result<(), RunError> {
        let shared = Arc::clone(&self.shared);
        let mut st = shared.lock();
        for _ in 0..MAX_STEPS {
            if let Some(error) = st.panicked.take() {
                return Err(error);
            }
            let model = st.board.next_event();
            let init = st.queue.first_key_value().map(|(key, id)| (*key, *id));
            // Model events first at equal times.
            let next = match (model, init) {
                (Some(m), Some(((i, _), _))) if m <= i => Some((m, None)),
                (_, Some((key, id))) => Some((key.0, Some((key, id)))),
                (Some(m), None) => Some((m, None)),
                (None, None) => None,
            };
            match next {
                Some((at, None)) if at <= t => {
                    let at = at.max(st.global);
                    st.global = at;
                    st.log(at, "models".to_owned());
                    st.settle_at(at);
                }
                Some((at, Some((key, id)))) if at <= t => {
                    st.queue.remove(&key);
                    let at = at.max(st.global);
                    st.global = at;
                    let init = &mut st.inits[id];
                    init.entry = None;
                    init.waiter = None;
                    init.local = at;
                    init.status = Status::Running;
                    let what = format!("run {}", init.name);
                    st.log(at, what);
                    st.turn = Turn::Initiator(id);
                    shared.turn_changed.notify_all();
                    while st.turn != Turn::Scheduler {
                        st = shared.wait(st);
                    }
                }
                _ => {
                    st.global = st.global.max(t);
                    let at = st.global;
                    st.settle_at(at);
                    return st.panicked.take().map_or(Ok(()), Err);
                }
            }
        }
        Err(RunError::Runaway { at: st.global })
    }

    /// Initiators waiting for an edge that has not come, as "name waits for net".
    /// @relation(PRT-016, scope=function)
    pub fn waiting(&self) -> Vec<String> {
        self.shared
            .lock()
            .inits
            .iter()
            .filter_map(|i| {
                let (net, dir) = i.waiter.as_ref()?;
                Some(format!("{} waits for {dir:?} on {net}", i.name))
            })
            .collect()
    }

    /// Whether every initiator has finished.
    pub fn all_done(&self) -> bool {
        self.shared
            .lock()
            .inits
            .iter()
            .all(|i| i.status == Status::Done)
    }

    /// Every scheduling decision and net change so far.
    pub fn trace(&self) -> Vec<TraceEntry> {
        self.shared.lock().trace.clone()
    }

    /// Runs `f` on the board at global time (to set an ADC input, read a model), then settles
    /// the nets. For use between runs; initiators use [`Cx::with_board`].
    pub fn with_board<R>(&mut self, f: impl FnOnce(&mut BoardSim) -> R) -> R {
        let mut st = self.shared.lock();
        let at = st.global;
        st.clock.set(at);
        let result = f(&mut st.board);
        st.settle_at(at);
        result
    }
}

impl Drop for Scheduler {
    fn drop(&mut self) {
        self.shared.lock().shutdown = true;
        self.shared.turn_changed.notify_all();
        for handle in self.threads.drain(..) {
            let _ = handle.join();
        }
    }
}

fn panic_message(payload: &(dyn Any + Send)) -> String {
    payload
        .downcast_ref::<&str>()
        .map(|s| (*s).to_owned())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "(no message)".to_owned())
}

fn run_initiator<F: FnOnce(Cx)>(cx: Cx, name: &str, f: F) {
    let shared = Arc::clone(&cx.shared);
    let id = cx.id;
    {
        let mut st = shared.lock();
        while st.turn != Turn::Initiator(id) && !st.shutdown {
            st = shared.wait(st);
        }
        if st.shutdown {
            return;
        }
    }
    let result = panic::catch_unwind(AssertUnwindSafe(|| f(cx)));
    let mut st = shared.lock();
    if let Err(payload) = result {
        if let Some(ExternalFailure(error)) = payload.downcast_ref::<ExternalFailure>() {
            st.panicked = Some(RunError::External {
                initiator: name.to_owned(),
                message: error.to_string(),
            });
        } else if !payload.is::<Shutdown>() {
            st.panicked = Some(RunError::Panicked {
                initiator: name.to_owned(),
                message: panic_message(payload.as_ref()),
            });
        }
    }
    st.dequeue(id);
    st.inits[id].waiter = None;
    st.inits[id].status = Status::Done;
    let at = st.inits[id].local;
    st.log(at, format!("{name} done"));
    st.turn = Turn::Scheduler;
    shared.turn_changed.notify_all();
}

/// An initiator's handle: its local time, delays, transfers, nets and edge waits. Implements
/// embedded-hal `DelayNs`; [`Cx::i2c`] gives an embedded-hal `I2c`. Clones share the initiator.
#[derive(Clone)]
pub struct Cx {
    shared: Arc<Shared>,
    id: usize,
}

impl std::fmt::Debug for Cx {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Cx")
            .field("id", &self.id)
            .finish_non_exhaustive()
    }
}

impl Cx {
    /// Gives the baton back and blocks until the scheduler resumes this initiator.
    fn yield_now<'a>(&self, mut st: MutexGuard<'a, State>) -> MutexGuard<'a, State> {
        st.turn = Turn::Scheduler;
        self.shared.turn_changed.notify_all();
        while st.turn != Turn::Initiator(self.id) && !st.shutdown {
            st = self.shared.wait(st);
        }
        if st.shutdown {
            drop(st);
            panic::resume_unwind(Box::new(Shutdown));
        }
        st
    }

    /// Yields until global time reaches the local time, if the initiator is more than one
    /// quantum ahead (with quantum zero: ahead at all).
    /// @relation(PRT-015, scope=function)
    fn sync<'a>(&self, mut st: MutexGuard<'a, State>) -> MutexGuard<'a, State> {
        let local = st.inits[self.id].local;
        if local.saturating_duration_since(st.global) > st.quantum {
            st.enqueue(self.id, local);
            st = self.yield_now(st);
        }
        st
    }

    /// Synchronises fully: global time catches up with the local time.
    fn sync_exact<'a>(&self, mut st: MutexGuard<'a, State>) -> MutexGuard<'a, State> {
        let local = st.inits[self.id].local;
        if local > st.global {
            st.enqueue(self.id, local);
            st = self.yield_now(st);
        }
        st
    }

    /// This initiator's local time.
    pub fn now(&self) -> SimTime {
        self.shared.lock().inits[self.id].local
    }

    /// Lets `d` of simulated time pass for this initiator.
    /// @relation(PRT-014, scope=function)
    pub fn delay(&self, d: Duration) {
        let mut st = self.shared.lock();
        st.inits[self.id].local += d;
        drop(self.sync(st));
    }

    /// Runs an I2C transfer (Linux `i2c_msg` semantics) on the bus on SDA net `bus` at this
    /// initiator's local time, which then moves to the transfer's end.
    ///
    /// # Errors
    /// [`Nack`] when the bus is unknown or the transfer is not acknowledged.
    /// @relation(PRT-014, scope=function)
    pub fn transfer(
        &self,
        bus: &str,
        address: u16,
        messages: &mut [Message<'_>],
    ) -> Result<(), Nack> {
        self.on_bus(bus, |b| b.transfer(address, messages))
            .unwrap_or(Err(Nack))
    }

    /// Part of an I2C transfer for an external initiator (see
    /// [`I2cBus::transfer_part`](super::I2cBus::transfer_part)).
    pub(crate) fn transfer_part(
        &self,
        bus: &str,
        address: u16,
        messages: &mut [Message<'_>],
        continue_first: bool,
        keep_open: bool,
    ) -> Result<(), Option<Nack>> {
        self.on_bus(bus, |b| {
            b.transfer_part(address, messages, continue_first, keep_open)
        })
        .unwrap_or(Err(Some(Nack)))
    }

    /// Runs `f` on the bus `bus` at the local time, moves the local time to the end of the
    /// bus's last transfer and settles the nets there. `None` for an unknown bus.
    fn on_bus<R>(&self, bus: &str, f: impl FnOnce(&mut super::I2cBus) -> R) -> Option<R> {
        let mut st = self.sync(self.shared.lock());
        let local = st.inits[self.id].local;
        st.clock.set(local);
        let bus_ref = st.board.bus_mut(bus)?;
        let result = f(bus_ref);
        let end = bus_ref.busy_until().max(local);
        st.inits[self.id].local = end;
        let what = format!("{} uses {bus}", st.inits[self.id].name);
        st.log(local, what);
        st.settle_at(end);
        Some(result)
    }

    /// Drives net `label` (a host GPIO, a test probe) at the local time. False for a net the
    /// board does not have.
    pub fn drive(&self, label: &str, drive: Drive) -> bool {
        let mut st = self.sync(self.shared.lock());
        let local = st.inits[self.id].local;
        st.clock.set(local);
        let known = st.board.drive(label, drive);
        st.settle_at(local);
        known
    }

    /// The level of net `label` at the local time, if it is simulated.
    pub fn net(&self, label: &str) -> Option<NetState> {
        let st = self.sync(self.shared.lock());
        st.board.net(label)
    }

    /// Runs `f` on the board at the local time (set an ADC input, read a model's state), then
    /// settles the nets.
    pub fn with_board<R>(&self, f: impl FnOnce(&mut BoardSim) -> R) -> R {
        let mut st = self.sync(self.shared.lock());
        let local = st.inits[self.id].local;
        st.clock.set(local);
        let result = f(&mut st.board);
        st.settle_at(local);
        result
    }

    /// Waits until net `label` changes as `dir` says, or until `timeout` has passed. Returns the
    /// edge's time, or `None` on timeout; either way the local time is then that time. Only
    /// changes after the call count, not the net's current level. Without a timeout the
    /// initiator may wait forever ([`Scheduler::waiting`] lists it).
    ///
    /// # Errors
    /// When the board has no net `label`.
    /// @relation(PRT-016, scope=function)
    pub fn wait_edge(
        &self,
        label: &str,
        dir: EdgeDir,
        timeout: Option<Duration>,
    ) -> Result<Option<SimTime>, UnknownNet> {
        let mut st = self.sync_exact(self.shared.lock());
        let net = st
            .board
            .net_name(label)
            .ok_or_else(|| UnknownNet(label.to_owned()))?
            .to_owned();
        let local = st.inits[self.id].local;
        let init = &mut st.inits[self.id];
        init.woken_by = None;
        init.waiter = Some((net.clone(), dir));
        init.status = Status::Waiting;
        let what = format!("{} waits for {dir:?} on {net}", init.name);
        st.log(local, what);
        if let Some(timeout) = timeout {
            st.enqueue(self.id, local + timeout);
            st.inits[self.id].status = Status::Waiting;
        }
        let mut st = self.yield_now(st);
        Ok(st.inits[self.id].woken_by.take())
    }

    /// Net changes after the first `seen` (all of them for 0) and the new count, without
    /// synchronising.
    pub(crate) fn edges_since(&self, seen: usize) -> (Vec<Edge>, usize) {
        let st = self.shared.lock();
        let edges = st.board.edges();
        (edges.get(seen..).unwrap_or_default().to_vec(), edges.len())
    }

    /// The earliest time anything else can change the board: a model changing state on its own,
    /// or another initiator resuming (after a delay, or at a wait's timeout). Initiators waiting
    /// for an edge without a timeout resume only after such a change. Without synchronising.
    pub(crate) fn next_change(&self) -> Option<SimTime> {
        let st = self.shared.lock();
        let model = st.board.next_event();
        let other = st
            .queue
            .iter()
            .find(|&(_, &id)| id != self.id)
            .map(|((at, _), _)| *at);
        model.into_iter().chain(other).min()
    }

    /// With quantum zero: lets the initiators and model events due at this initiator's local time
    /// run first, so their changes at this very time are on the board. No handover when none is
    /// due.
    pub(crate) fn yield_at_now(&self) {
        let mut st = self.shared.lock();
        let local = st.inits[self.id].local;
        let due = st.queue.keys().next().is_some_and(|&(at, _)| at <= local)
            || st.board.next_event().is_some_and(|at| at <= local);
        if st.quantum.is_zero() && due {
            st.enqueue(self.id, local);
            drop(self.yield_now(st));
        }
    }

    /// The full name of net `label`, without synchronising.
    pub(crate) fn net_full_name(&self, label: &str) -> Option<String> {
        self.shared.lock().board.net_name(label).map(str::to_owned)
    }

    /// Whether SDA net `bus` has a bus, without synchronising.
    pub(crate) fn has_bus(&self, bus: &str) -> bool {
        self.shared.lock().board.bus(bus).is_some()
    }

    /// The scheduler's quantum.
    pub(crate) fn quantum(&self) -> Duration {
        self.shared.lock().quantum
    }

    /// An embedded-hal `I2c` on the bus on SDA net `bus`, for drivers written for MCUs.
    #[cfg(feature = "embedded-hal")]
    pub fn i2c(&self, bus: &str) -> CxI2c {
        CxI2c {
            cx: self.clone(),
            bus: bus.to_owned(),
        }
    }

    /// Runs an SPI transaction at this initiator's local time on the bus on SCK net `bus`, with
    /// the chip selected by net `cs`; the local time then moves to its end.
    ///
    /// # Errors
    /// When the bus or the chip-select net is unknown.
    /// @relation(PRT-018, scope=function)
    pub fn spi_transfer(
        &self,
        bus: &str,
        cs: &str,
        ops: &mut [super::SpiOp<'_>],
    ) -> Result<(), super::NoTarget> {
        self.spi_part(bus, cs, ops, false)
    }

    /// An SPI transaction that may leave its chip selected (see
    /// [`SpiBus::transfer_part`](super::SpiBus::transfer_part)).
    pub(crate) fn spi_part(
        &self,
        bus: &str,
        cs: &str,
        ops: &mut [super::SpiOp<'_>],
        keep_selected: bool,
    ) -> Result<(), super::NoTarget> {
        let mut st = self.sync(self.shared.lock());
        let local = st.inits[self.id].local;
        st.clock.set(local);
        let cs_net = st.board.net_name(cs).unwrap_or(cs).to_owned();
        let Some(bus_ref) = st.board.spi_bus_mut(bus) else {
            return Err(super::NoTarget(cs_net));
        };
        let result = bus_ref.transfer_part(&cs_net, ops, keep_selected);
        let end = bus_ref.busy_until().max(local);
        st.inits[self.id].local = end;
        let what = format!("{} uses {bus}", st.inits[self.id].name);
        st.log(local, what);
        st.settle_at(end);
        result
    }

    /// Whether SCK net `bus` has an SPI bus, without synchronising.
    pub(crate) fn has_spi_bus(&self, bus: &str) -> bool {
        self.shared.lock().board.spi_bus(bus).is_some()
    }

    /// An embedded-hal `SpiDevice`: the bus on SCK net `bus` with the chip selected by net `cs`.
    #[cfg(feature = "embedded-hal")]
    pub fn spi(&self, bus: &str, cs: &str) -> CxSpi {
        CxSpi {
            cx: self.clone(),
            bus: bus.to_owned(),
            cs: cs.to_owned(),
        }
    }
}

/// embedded-hal `SpiDevice` for an initiator ([`Cx::spi`]): each transaction selects the chip,
/// runs at the initiator's local time and releases it.
#[cfg(feature = "embedded-hal")]
#[derive(Debug, Clone)]
pub struct CxSpi {
    cx: Cx,
    bus: String,
    cs: String,
}

/// embedded-hal `I2c` for an initiator ([`Cx::i2c`]): transfers run at the initiator's local
/// time, with embedded-hal's merging of adjacent operations.
#[cfg(feature = "embedded-hal")]
#[derive(Debug, Clone)]
pub struct CxI2c {
    cx: Cx,
    bus: String,
}

#[cfg(feature = "embedded-hal")]
mod hal_impls {
    use embedded_hal::delay::DelayNs;
    use embedded_hal::i2c::{ErrorType, I2c, Operation, SevenBitAddress};

    use embedded_hal::spi::{self, SpiDevice};

    use super::{Cx, CxI2c, CxSpi};
    use crate::sim::{HalNack, Nacked, NoTarget, SpiOp};

    impl DelayNs for Cx {
        /// @relation(PRT-014, scope=function)
        fn delay_ns(&mut self, ns: u32) {
            self.delay(std::time::Duration::from_nanos(u64::from(ns)));
        }
    }

    impl ErrorType for CxI2c {
        type Error = HalNack;
    }

    impl I2c<SevenBitAddress> for CxI2c {
        /// @relation(PRT-014, scope=function)
        fn transaction(
            &mut self,
            address: SevenBitAddress,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            self.cx
                .on_bus(&self.bus, |bus| bus.transaction(address, operations))
                .unwrap_or(Err(HalNack(Nacked::Address)))
        }
    }

    impl spi::Error for NoTarget {
        fn kind(&self) -> spi::ErrorKind {
            spi::ErrorKind::ChipSelectFault
        }
    }

    impl spi::ErrorType for CxSpi {
        type Error = NoTarget;
    }

    impl SpiDevice for CxSpi {
        /// @relation(PRT-018, scope=function)
        fn transaction(
            &mut self,
            operations: &mut [spi::Operation<'_, u8>],
        ) -> Result<(), NoTarget> {
            let mut ops: Vec<SpiOp<'_>> = operations
                .iter_mut()
                .map(|op| match op {
                    spi::Operation::Read(buffer) => SpiOp::Read(buffer),
                    spi::Operation::Write(bytes) => SpiOp::Write(bytes),
                    spi::Operation::Transfer(read, write) => SpiOp::Transfer(read, write),
                    spi::Operation::TransferInPlace(buffer) => SpiOp::TransferInPlace(buffer),
                    spi::Operation::DelayNs(ns) => {
                        SpiOp::Delay(std::time::Duration::from_nanos(u64::from(*ns)))
                    }
                })
                .collect();
            self.cx.spi_transfer(&self.bus, &self.cs, &mut ops)
        }
    }
}

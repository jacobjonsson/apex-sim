//! Every car's body state after each step, shared by the threads that step
//! them (APE-28): the contacts of step k come from the states after step
//! k - 1, so each thread steps its own cars and works out the same forces
//! as the others, whatever their timing (`apex_vehicle::contact`).
//!
//! Car 0 is the car in focus (yours, stepped on the physics thread), cars
//! 1.. the field's robots in order. A thread about to take its cars to
//! step k waits until every car has published step k - 1, reads those
//! states, applies the contacts and steps, then publishes step k. Two
//! slots by the step's parity suffice: nobody can publish step k + 1
//! before everyone has published k, so the k - 1 slot is never
//! overwritten while someone still reads it.
//!
//! The physics thread rarely waits: the field is told to step as soon as
//! the car in focus has, and its step takes ~250 us, so it has published
//! long before the physics thread's next step (1 ms on); it waits only
//! when it catches up several steps at once. [`Board::waits`] counts.

use crate::autopilot::Traffic;
use crate::race::Director;
use apex_track::Track;
use apex_vehicle::Car;
use apex_core::math::Vec3;
use apex_vehicle::contact::{self, BodyState, Contact, ContactParams, ContactShape, WallMap, pair_forces};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

/// The contact steering kick's cap at the rim [N m] (APE-30).
pub const MAX_KICK: f64 = 8.0;

/// A wait longer than this gives up (no contact that step; counted): a
/// field thread that died must not hang the physics thread.
const GIVE_UP: Duration = Duration::from_millis(100);

#[derive(Debug)]
struct Slots {
    /// [parity][car].
    states: [Vec<BodyState>; 2],
    /// The last step each car published.
    published: Vec<u64>,
}

#[derive(Debug)]
pub struct Board {
    slots: Mutex<Slots>,
    moved: Condvar,
    /// Reads that had to wait, their total wait [ns], reads given up.
    waited: AtomicU64,
    wait_ns: AtomicU64,
    gave_up: AtomicU64,
    /// [`GIVE_UP`], or longer in a test on a busy machine.
    give_up: Duration,
}

impl Board {
    /// A board for cars starting from `initial` (step 0).
    pub fn new(initial: Vec<BodyState>) -> Self {
        let n = initial.len();
        Self {
            slots: Mutex::new(Slots { states: [initial.clone(), initial], published: vec![0; n] }),
            moved: Condvar::new(),
            waited: AtomicU64::new(0),
            wait_ns: AtomicU64::new(0),
            gave_up: AtomicU64::new(0),
            give_up: GIVE_UP,
        }
    }

    /// Cars `first..` are at step `step` in `states`.
    pub fn publish(&self, first: usize, step: u64, states: &[BodyState]) {
        if let Ok(mut s) = self.slots.lock() {
            let parity = (step % 2) as usize;
            s.states[parity][first..first + states.len()].copy_from_slice(states);
            for p in &mut s.published[first..first + states.len()] {
                *p = step;
            }
        }
        self.moved.notify_all();
    }

    /// Every car's state after step `step`, into `out`, waiting for any car
    /// not there yet. False if that took longer than [`GIVE_UP`].
    pub fn read(&self, step: u64, out: &mut Vec<BodyState>) -> bool {
        let Ok(mut s) = self.slots.lock() else { return false };
        let ready = |s: &Slots| s.published.iter().all(|&p| p >= step);
        if !ready(&s) {
            let start = Instant::now();
            while !ready(&s) {
                let left = self.give_up.saturating_sub(start.elapsed());
                if left.is_zero() {
                    self.gave_up.fetch_add(1, Ordering::Relaxed);
                    return false;
                }
                s = match self.moved.wait_timeout(s, left) {
                    Ok((s, _)) => s,
                    Err(_) => return false,
                };
            }
            self.waited.fetch_add(1, Ordering::Relaxed);
            self.wait_ns.fetch_add(start.elapsed().as_nanos() as u64, Ordering::Relaxed);
        }
        out.clear();
        out.extend_from_slice(&s.states[(step % 2) as usize]);
        true
    }

    /// (reads that waited, their mean wait [us], reads given up).
    pub fn waits(&self) -> (u64, f64, u64) {
        let n = self.waited.load(Ordering::Relaxed);
        let ns = self.wait_ns.load(Ordering::Relaxed);
        (n, ns as f64 / n.max(1) as f64 / 1e3, self.gave_up.load(Ordering::Relaxed))
    }
}

/// How cars touch: one shape (every car is the same model), the contact
/// constants, and the barriers (APE-29).
#[derive(Debug, Clone)]
pub struct Touch {
    pub shape: Arc<ContactShape>,
    pub params: ContactParams,
    pub walls: Option<Arc<WallMap>>,
}

impl Touch {
    /// The barriers' contacts on a car at `state`, appended to `out`
    /// (`ids`: scratch).
    pub fn walls(&self, state: &BodyState, ids: &mut Vec<u32>, out: &mut Vec<Contact>) {
        if let Some(w) = &self.walls {
            w.forces(&self.shape, state, &self.params, ids, out);
        }
    }

    /// The contacts on car `me` from every other car, all in `states`,
    /// appended to `out`. Traced (`trace.rs`) by the car of the pair with
    /// the lower index, so each pair once.
    pub fn on(&self, me: usize, states: &[BodyState], out: &mut Vec<Contact>) {
        let s = &*self.shape;
        let tracing = crate::trace::on();
        for (j, other) in states.iter().enumerate() {
            if j != me {
                let from = out.len();
                pair_forces(s, &states[me], s, other, &self.params, out);
                if tracing && j > me {
                    crate::trace::pair(me, j, &out[from..]);
                }
            }
        }
    }

    /// Car `me` (at `state`) against the barriers: `contacts`, the ones
    /// [`Self::walls`] appended, for the trace.
    pub fn trace_walls(&self, me: usize, state: &BodyState, contacts: &[Contact]) {
        if let Some(w) = &self.walls
            && crate::trace::on()
        {
            crate::trace::walls(me, contacts, w, state.velocity.length());
        }
    }

    /// Apply `contacts` (on `car`) for its next step (1 ms): their force,
    /// and bent toe if the car has damage on (APE-31).
    pub fn apply(&self, car: &mut Car, contacts: &[Contact]) {
        contact::apply(car, &self.shape, contacts, 1e-3);
    }
}

/// The car in focus's contacts: the barriers, and the other cars through
/// the board (car 0 on it) when there are any.
#[derive(Debug)]
pub struct FocusContact {
    pub board: Option<Arc<Board>>,
    touch: Touch,
    track: Arc<Track>,
    states: Vec<BodyState>,
    /// The contacts on it for the step just taken.
    pub contacts: Vec<Contact>,
    /// Every car where it was after the last step (a robot in focus
    /// drives among them; it is car 0).
    pub traffic: Vec<Traffic>,
    hints: Vec<Option<usize>>,
    ids: Vec<u32>,
    /// Steps it has published.
    step: u64,
    /// The race (APE-37) as the car in focus sees it: it is car 0.
    pub race: Option<Director>,
}

impl FocusContact {
    pub fn new(board: Option<Arc<Board>>, touch: Touch, track: Arc<Track>) -> Self {
        Self { board, touch, track, states: Vec::new(), contacts: Vec::new(), traffic: Vec::new(), hints: Vec::new(), ids: Vec::new(), step: 0, race: None }
    }

    /// In the race `race` (None: free running).
    pub fn racing(mut self, race: Option<Director>) -> Self {
        self.race = race;
        self
    }

    /// Before its next step: the barriers' and the other cars' contacts on
    /// it, from the states after this step (waiting for the field if it is
    /// behind), and where every car is.
    pub fn before_step(&mut self, car: &mut Car) {
        self.contacts.clear();
        self.traffic.clear();
        if let Some(board) = &self.board
            && board.read(self.step, &mut self.states)
        {
            self.touch.on(0, &self.states, &mut self.contacts);
            Traffic::locate_all(&self.track, &self.states, &mut self.hints, &mut self.traffic);
            car.set_drag_share(crate::autopilot::drag_share(&self.traffic, 0, self.track.length()));
            crate::autopilot::trace_tow(&self.traffic, 0, self.track.length());
        }
        if let Some(race) = &mut self.race {
            // Racing alone: the car itself is the traffic.
            if self.board.is_none() {
                self.states.clear();
                self.states.push(BodyState::of(car));
                Traffic::locate_all(&self.track, &self.states, &mut self.hints, &mut self.traffic);
            }
            race.step(&self.traffic);
        }
        let state = BodyState::of(car);
        let cars = self.contacts.len();
        self.touch.walls(&state, &mut self.ids, &mut self.contacts);
        self.touch.trace_walls(0, &state, &self.contacts[cars..]);
        self.touch.apply(car, &self.contacts);
        // Their kick on the steering, in the step with the tires' (APE-277).
        car.set_kingpin_kick(self.kingpin_kick(car), MAX_KICK);
    }

    /// After its step: its state for the others.
    pub fn after_step(&mut self, car: &Car) {
        self.step += 1;
        if let Some(board) = &self.board {
            board.publish(0, self.step, &[BodyState::of(car)]);
        }
    }

    /// The moments the contacts put about the front uprights [N m, FL and
    /// FR, ISO: positive turns the wheel left] (APE-30): each force on a
    /// front wheel about the body's vertical through the wheel's centre.
    /// Taken in the pose the contacts were found in (APE-277), before the
    /// step; [`Car::set_kingpin_kick`] takes them through the steering,
    /// its rim torque capped at [`MAX_KICK`].
    pub fn kingpin_kick(&self, car: &Car) -> [f64; 2] {
        let up = car.orientation.rotate(Vec3::Z);
        let mut moments = [0.0; 2];
        for c in &self.contacts {
            let contact::Part::Wheel(i @ (0 | 1)) = c.part_a else { continue };
            let Some(cap) = self.touch.shape.capsules.iter().find(|k| k.part == c.part_a) else { continue };
            let centre = car.position + car.orientation.rotate((cap.a + cap.b) * 0.5);
            moments[i] += (c.point - centre).cross(c.force_on_a).dot(up);
        }
        moments
    }

    /// The impulse of the last contacts [N s] (normal force times the
    /// step) and their friction power [W], for the sound.
    pub fn impulse_and_scrape(&self, car: &Car, dt: f64) -> (f64, f64) {
        let speed = car.velocity.length();
        self.contacts.iter().fold((0.0, 0.0), |(i, p), c| {
            let n = c.force_on_a.dot(c.normal).max(0.0);
            let t = (c.force_on_a - c.normal * n).length();
            (i + n * dt, p + t * speed)
        })
    }

    /// The board's waits, if there is one.
    pub fn waits(&self) -> Option<(u64, f64, u64)> {
        self.board.as_ref().map(|b| b.waits())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::math::Vec3;

    fn at(x: f64) -> BodyState {
        BodyState { position: Vec3::new(x, 0.0, 0.0), ..BodyState::default() }
    }

    #[test]
    fn reads_wait_for_every_car_and_keep_two_steps() {
        let board = Arc::new(Board { give_up: Duration::from_secs(30), ..Board::new(vec![at(0.0), at(10.0), at(20.0)]) });
        let mut out = Vec::new();
        assert!(board.read(0, &mut out));
        assert_eq!(out[1].position.x, 10.0);
        // Car 0 at step 1; the field publishes it from another thread a
        // little later: the read waits for it.
        board.publish(0, 1, &[at(1.0)]);
        let b = Arc::clone(&board);
        let t = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(5));
            b.publish(1, 1, &[at(11.0), at(21.0)]);
        });
        assert!(board.read(1, &mut out));
        t.join().unwrap();
        assert_eq!(out.iter().map(|s| s.position.x).collect::<Vec<_>>(), vec![1.0, 11.0, 21.0]);
        assert_eq!(board.waits().0, 1);
        // Step 0's slot is step 2's: step 1 still reads after step 2 lands
        // for some cars.
        board.publish(0, 2, &[at(2.0)]);
        assert!(board.read(1, &mut out));
        assert_eq!(out[0].position.x, 1.0);
    }
}
